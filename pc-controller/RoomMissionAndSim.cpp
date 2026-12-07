#include "RoomMissionAndSim.h"

#include "ObstacleAvoidance.h" // lib/Safety, include path set in CMakeLists.txt

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <queue>

namespace rc
{

const char* stageDisplayName(MissionStage st)
{
    switch (st)
    {
        case MissionStage::IDLE:
            return "Idle (Stopped)";
        case MissionStage::MANUAL_WASD:
            return "Manual Drive (WASD)";
        case MissionStage::CLICK_GOAL:
            return "Driving to Selected Point";
        case MissionStage::SEARCHING_ROOM:
            return "Sweeping Room (Searching for Paper)";
        case MissionStage::APPROACHING_PAPER:
            return "Approaching Paper Target";
        case MissionStage::WAITING_ARM_PICKUP:
            return "Picking Up Paper (Robotic Arm)";
        case MissionStage::RETURNING_TO_BASE:
            return "Returning Paper to Home Base";
        case MissionStage::WAITING_ARM_UNLOAD:
            return "Unloading Paper at Base";
        case MissionStage::MISSION_COMPLETE:
            return "Room 100% Inspected & Cleaned!";
        case MissionStage::VISUAL_PICK_TEST:
            return "Visual Align & Pick (Camera Servo)";
        case MissionStage::VERIFYING_PICK:
            return "Checking Grasp (Camera)";
        case MissionStage::WAITING_ARM_RELEASE:
            return "Grasp Failed: Opening & Parking Arm";
    }
    return "Unknown";
}

const char* stageCodeStr(MissionStage st)
{
    switch (st)
    {
        case MissionStage::IDLE:
            return "IDLE";
        case MissionStage::MANUAL_WASD:
            return "MANUAL_WASD";
        case MissionStage::CLICK_GOAL:
            return "CLICK_GOAL";
        case MissionStage::SEARCHING_ROOM:
            return "SEARCHING_ROOM";
        case MissionStage::APPROACHING_PAPER:
            return "APPROACHING_PAPER";
        case MissionStage::WAITING_ARM_PICKUP:
            return "WAITING_ARM_PICKUP";
        case MissionStage::RETURNING_TO_BASE:
            return "RETURNING_TO_BASE";
        case MissionStage::WAITING_ARM_UNLOAD:
            return "WAITING_ARM_UNLOAD";
        case MissionStage::MISSION_COMPLETE:
            return "MISSION_COMPLETE";
        case MissionStage::VISUAL_PICK_TEST:
            return "VISUAL_PICK_TEST";
        case MissionStage::VERIFYING_PICK:
            return "VERIFYING_PICK";
        case MissionStage::WAITING_ARM_RELEASE:
            return "WAITING_ARM_RELEASE";
    }
    return "UNKNOWN";
}

RoomCoverageMission::RoomCoverageMission() : inspected_(FastSlam2D::TOTAL_CELLS, 0) {}

void RoomCoverageMission::resetAll(Vec2 homeBase)
{
    stage_    = MissionStage::IDLE;
    homeBase_ = homeBase;
    std::fill(inspected_.begin(), inspected_.end(), 0);
    coveragePct_ = 0.0;
    papers_.clear();
    nextPaperId_    = 1;
    activePaperIdx_ = -1;
    collectedCount_ = 0;
    currentSearchTarget_.reset();
    activeArmTask_        = {};
    standaloneVisualPick_ = false;
    resetVisualAlign();
    lookAroundActive_ = false;
    graspRetryUsed_   = false;
    liveCam_ = {};
    liveDetections_.clear();
    visualPickStatus_     = "Idle";
}

void RoomCoverageMission::startCleanRoomMission()
{
    stage_                = MissionStage::SEARCHING_ROOM;
    standaloneVisualPick_ = false;
    resetVisualAlign();
    lookAroundActive_ = false;
    graspRetryUsed_   = false;
    currentSearchTarget_.reset();
    activeArmTask_    = {};
    visualPickStatus_ = "SLAM Room Sweep";
}

void RoomCoverageMission::startVisualPickTest()
{
    stage_                = MissionStage::VISUAL_PICK_TEST;
    standaloneVisualPick_ = true;
    resetVisualAlign();
    lookAroundActive_ = false;
    graspRetryUsed_   = false;
    currentSearchTarget_.reset();
    activeArmTask_    = {};
    visualPickStatus_ = "Waiting for paper in camera...";
}

void RoomCoverageMission::stopImmediate()
{
    stage_                = MissionStage::IDLE;
    manualCmd_            = {};
    activeArmTask_        = {};
    standaloneVisualPick_ = false;
    resetVisualAlign();
    lookAroundActive_ = false;
    graspRetryUsed_   = false;
    currentSearchTarget_.reset();
    visualPickStatus_ = "Stopped";
}

void RoomCoverageMission::commandGoToPoint(Vec2 targetWorldMm)
{
    clickGoal_            = targetWorldMm;
    stage_                = MissionStage::CLICK_GOAL;
    standaloneVisualPick_ = false;
    activeArmTask_        = {};
}

void RoomCoverageMission::commandReturnToBase()
{
    activePaperIdx_       = -1;
    standaloneVisualPick_ = false;
    activeArmTask_        = {};
    stage_                = MissionStage::RETURNING_TO_BASE;
}

void RoomCoverageMission::setManualDrive(DriveCmd cmd)
{
    manualCmd_            = cmd;
    stage_                = MissionStage::MANUAL_WASD;
    standaloneVisualPick_ = false;
    activeArmTask_        = {};
}

bool RoomCoverageMission::isCellInspected(GridCell c) const
{
    if (!FastSlam2D::inBounds(c)) return false;
    return inspected_[FastSlam2D::cellIndex(c)] != 0;
}

int RoomCoverageMission::reportPaperRelative(Pose2D robotPose, double forwardMm, double leftMm, double confidence)
{
    const double c = std::cos(robotPose.yaw);
    const double s = std::sin(robotPose.yaw);
    const Vec2   world{robotPose.x + c * forwardMm - s * leftMm, robotPose.y + s * forwardMm + c * leftMm};
    return reportPaperWorld(world, confidence);
}

int RoomCoverageMission::reportPaperWorld(Vec2 worldMm, double confidence)
{
    // Ignore papers already resting inside the Home Base drop-off zone
    if (std::hypot(worldMm.x - homeBase_.x, worldMm.y - homeBase_.y) <= baseDropRadiusMm_)
    {
        return -1;
    }

    // Merge with an existing nearby paper detection
    for (auto& p : papers_)
    {
        if (p.state == PaperState::COLLECTED) continue;
        if (std::hypot(p.pos.x - worldMm.x, p.pos.y - worldMm.y) <= PAPER_MERGE_RADIUS_MM)
        {
            p.pos.x      = 0.7 * p.pos.x + 0.3 * worldMm.x;
            p.pos.y      = 0.7 * p.pos.y + 0.3 * worldMm.y;
            p.confidence = std::max(p.confidence, confidence);
            ++p.sightings;
            return p.id;
        }
    }

    PaperItem item{};
    item.id         = nextPaperId_++;
    item.pos        = worldMm;
    item.confidence = confidence;
    item.sightings  = 1;
    item.state      = PaperState::PENDING;
    papers_.push_back(item);
    return item.id;
}

void RoomCoverageMission::reportLiveCameraPaper(double xCm, double yCm, double confidence, double nowSec,
                                                double captureSec)
{
    if (!std::isfinite(xCm) || !std::isfinite(yCm)) return;
    if (xCm < 2.0 || xCm > 150.0 || std::abs(yCm) > 100.0) return;

    liveCam_.valid        = true;
    liveCam_.xCm          = xCm;
    liveCam_.yCm          = yCm;
    liveCam_.confidence   = confidence;
    liveCam_.updatedAtSec = nowSec;

    // Raw detections for stop-and-look; no smoothing on receive time.
    constexpr double   KEEP_SEC = 5.0;
    constexpr size_t   KEEP_MAX = 64;
    const double       capture  = (captureSec >= 0.0) ? captureSec : nowSec;
    liveDetections_.push_back({capture, xCm, yCm});
    while (!liveDetections_.empty() &&
           (liveDetections_.size() > KEEP_MAX || liveDetections_.front().captureSec < nowSec - KEEP_SEC))
    {
        liveDetections_.pop_front();
    }
}

LiveCameraPaper RoomCoverageMission::liveCameraPaper(double nowSec) const
{
    LiveCameraPaper out = liveCam_;
    if (!out.valid || (nowSec - out.updatedAtSec > 0.7))
    {
        out.valid = false;
    }
    return out;
}

void RoomCoverageMission::failActivePaper(const char* status)
{
    if (activePaperIdx_ >= 0 && activePaperIdx_ < static_cast<int>(papers_.size()))
    {
        auto& paper = papers_[activePaperIdx_];
        ++paper.failCount;
        paper.state = (paper.failCount >= MAX_PICK_ATTEMPTS) ? PaperState::SKIPPED : PaperState::PENDING;
    }
    activePaperIdx_   = -1;
    lookAroundActive_ = false;
    visualPickStatus_ = status;
    stage_            = MissionStage::SEARCHING_ROOM;
}

void RoomCoverageMission::reportRearClearanceMm(double clearanceMm, double nowSec)
{
    rearClearanceMm_    = clearanceMm;
    rearClearanceAtSec_ = nowSec;
}

// T-P16 + K3: back straight up GRASP_BACKOFF_CM (unless the rear is blocked or unknown),
// stop, settle, then wait for fresh detections. If their median is still within
// GRASP_VERIFY_RADIUS_CM of the locked pick position (shifted forward by the distance
// actually backed up), the paper was not taken. The Brain's rear safety stays active
// while reversing.
DriveCmd RoomCoverageMission::verifyGrasp(Pose2D pose, const MotionTuning& tuning, double nowSec)
{
    if (graspCheckPhase_ == GraspCheckPhase::START)
    {
        const bool   rearKnown = nowSec - rearClearanceAtSec_ <= REAR_CLEARANCE_MAX_AGE_SEC;
        const double neededMm  = RobotConstants::SAFETY_BACK_STOP_MM + GRASP_BACKOFF_CM * 10.0;
        if (!rearKnown || rearClearanceMm_ <= neededMm)
        {
            char buf[160];
            if (rearKnown)
            {
                std::snprintf(buf, sizeof(buf), "Rear obstacle at %.0f mm (need > %.0f): grasp check without backing up",
                              rearClearanceMm_, neededMm);
            }
            else
            {
                std::snprintf(buf, sizeof(buf), "Rear clearance unknown: grasp check without backing up");
            }
            std::clog << "[PICK] " << buf << "\n";
            visualPickStatus_    = buf;
            graspCheckPhase_     = GraspCheckPhase::CHECKING;
            graspVerifyStartSec_ = nowSec;
            return {};
        }
        graspBackoffStartPose_ = pose;
        // Reverse until odometry shows GRASP_BACKOFF_CM; the time limit only guards against
        // a robot that does not move (e.g. the Brain's rear safety stopped it).
        graspPhaseEndSec_ = nowSec + GRASP_BACKOFF_TIMEOUT_FACTOR * GRASP_BACKOFF_CM * alignCfg_.driveSecPerCm;
        graspCheckPhase_       = GraspCheckPhase::BACKING;
        visualPickStatus_      = "Arm HOLDING, backing up before the grasp check...";
    }

    // Distance backed up along the start heading, from the SLAM/odometry pose.
    const auto backedUpCm = [&]() {
        const double dx = pose.x - graspBackoffStartPose_.x;
        const double dy = pose.y - graspBackoffStartPose_.y;
        return -(dx * std::cos(graspBackoffStartPose_.yaw) + dy * std::sin(graspBackoffStartPose_.yaw)) / 10.0;
    };

    if (graspCheckPhase_ == GraspCheckPhase::BACKING)
    {
        if (nowSec < graspPhaseEndSec_ && backedUpCm() < GRASP_BACKOFF_CM)
        {
            DriveCmd back{};
            back.vx = -std::min(alignCfg_.minDrivePwm, tuning.cruiseSpeedPwm);
            return back;
        }
        graspCheckPhase_  = GraspCheckPhase::SETTLING;
        graspPhaseEndSec_ = nowSec + alignCfg_.settleAfterStopSec;
        return {};
    }

    if (graspCheckPhase_ == GraspCheckPhase::SETTLING)
    {
        if (nowSec < graspPhaseEndSec_) return {};
        // Measured, not commanded: the Brain may have slowed or stopped the reverse.
        graspBackoffDoneCm_ = std::max(0.0, backedUpCm());
        graspCheckPhase_     = GraspCheckPhase::CHECKING;
        graspVerifyStartSec_ = nowSec;
        visualPickStatus_    = "Arm HOLDING, checking grasp with camera...";
        return {};
    }

    double xCm   = 0.0;
    double yCm   = 0.0;
    int    count = 0;
    if (medianDetectionSince(graspVerifyStartSec_, xCm, yCm, count))
    {
        if (std::hypot(xCm - (lockedPickXCm_ + graspBackoffDoneCm_), yCm - lockedPickYCm_) <= GRASP_VERIFY_RADIUS_CM)
        {
            startArmRelease(nowSec);
        }
        else
        {
            acceptGrasp();
        }
        return {};
    }
    if (nowSec - graspVerifyStartSec_ >= GRASP_VERIFY_TIMEOUT_SEC)
    {
        acceptGrasp(); // nothing seen near the pick position
    }
    return {};
}

void RoomCoverageMission::acceptGrasp()
{
    if (standaloneVisualPick_)
    {
        standaloneVisualPick_ = false;
        ++collectedCount_;
        visualPickStatus_ = "Picked OK! Arm HOLDING.";
        stage_            = MissionStage::IDLE;
        return;
    }
    if (activePaperIdx_ >= 0 && activePaperIdx_ < static_cast<int>(papers_.size()))
    {
        papers_[activePaperIdx_].state = PaperState::ACTIVE;
        visualPickStatus_              = "Picked OK -> Returning to Base";
        stage_                         = MissionStage::RETURNING_TO_BASE;
        return;
    }
    stage_ = MissionStage::SEARCHING_ROOM;
}

void RoomCoverageMission::startArmRelease(double nowSec)
{
    activeArmTask_.taskId  = nextArmTaskId_++;
    activeArmTask_.action  = ArmActionType::RELEASE;
    activeArmTask_.paperId = (activePaperIdx_ >= 0) ? papers_[activePaperIdx_].id : -1;
    armActionStartedSec_   = nowSec;
    visualPickStatus_      = "Paper still on the floor after the grasp -> opening and parking arm";
    stage_                 = MissionStage::WAITING_ARM_RELEASE;
}

// After the arm is open and parked: one more alignment for this paper, then give up.
void RoomCoverageMission::finishArmRelease(bool success)
{
    if (!success)
    {
        // The arm is in an unknown pose; the robot must not drive on.
        standaloneVisualPick_ = false;
        visualPickStatus_     = "Arm release after a failed grasp failed -> stopped";
        stage_                = MissionStage::IDLE;
        return;
    }
    if (!graspRetryUsed_)
    {
        graspRetryUsed_   = true;
        visualPickStatus_ = "Grasp failed -> re-aligning once more";
        stage_            = standaloneVisualPick_ ? MissionStage::VISUAL_PICK_TEST : MissionStage::APPROACHING_PAPER;
        return;
    }
    if (standaloneVisualPick_)
    {
        standaloneVisualPick_ = false;
        visualPickStatus_     = "Grasp failed twice -> giving up";
        stage_                = MissionStage::IDLE;
        return;
    }
    if (activePaperIdx_ >= 0 && activePaperIdx_ < static_cast<int>(papers_.size()))
    {
        papers_[activePaperIdx_].state = PaperState::SKIPPED;
    }
    activePaperIdx_   = -1;
    lookAroundActive_ = false;
    visualPickStatus_ = "Grasp failed twice -> skipping this paper";
    stage_            = MissionStage::SEARCHING_ROOM;
}

void RoomCoverageMission::startLookAround(double yawRad)
{
    lookAroundActive_  = true;
    lookAroundIndex_   = 0;
    lookAroundBaseYaw_ = yawRad;
    lookAroundStopSec_ = -1.0;
}

// Map-based arrival without a camera sighting: turn to each heading in
// LOOK_AROUND_OFFSETS_DEG, stop and wait for the camera. planStep switches to visual
// alignment when a fresh detection arrives; after the last heading the attempt fails.
DriveCmd RoomCoverageMission::computeLookAroundStep(Pose2D pose, double nowSec)
{
    DriveCmd cmd{};
    cmd.closeApproach = true;
    if (lookAroundIndex_ >= LOOK_AROUND_HEADINGS)
    {
        failActivePaper("Paper not seen by camera after look-around -> searching");
        return {};
    }

    const double targetYaw = wrapAngle(lookAroundBaseYaw_ + LOOK_AROUND_OFFSETS_DEG[lookAroundIndex_] * PI / 180.0);
    const double errDeg    = wrapAngle(targetYaw - pose.yaw) * 180.0 / PI;
    if (lookAroundStopSec_ < 0.0)
    {
        if (std::abs(errDeg) > LOOK_AROUND_YAW_TOL_DEG)
        {
            cmd.omega = (errDeg > 0.0) ? LOOK_AROUND_TURN_PWM : -LOOK_AROUND_TURN_PWM; // omega > 0: CCW
            char buf[96];
            std::snprintf(buf, sizeof(buf), "Looking for paper: turning to %+.1f deg",
                          LOOK_AROUND_OFFSETS_DEG[lookAroundIndex_]);
            visualPickStatus_ = buf;
            return cmd;
        }
        lookAroundStopSec_ = nowSec;
    }

    if (nowSec - lookAroundStopSec_ >= LOOK_AROUND_WAIT_SEC)
    {
        ++lookAroundIndex_;
        lookAroundStopSec_ = -1.0;
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "Looking for paper at %+.1f deg (%d/%d)",
                  LOOK_AROUND_OFFSETS_DEG[std::min(lookAroundIndex_, LOOK_AROUND_HEADINGS - 1)],
                  std::min(lookAroundIndex_ + 1, LOOK_AROUND_HEADINGS), LOOK_AROUND_HEADINGS);
    visualPickStatus_ = buf;
    return cmd;
}

void RoomCoverageMission::resetVisualAlign()
{
    alignPhase_      = AlignPhase::LOOK;
    alignStopSec_    = -1.0;
    alignMoveEndSec_ = 0.0;
    alignMoveCmd_    = {};
    alignStepCount_  = 0;
    lastStepAxis_    = AlignAxis::NONE;
    lastStepErrCm_   = 0.0;
    yGainScale_      = 1.0;
    xGainScale_      = 1.0;
}

bool RoomCoverageMission::medianDetectionSince(double sinceSec, double& outXCm, double& outYCm, int& outCount) const
{
    std::vector<double> xs;
    std::vector<double> ys;
    for (auto it = liveDetections_.rbegin(); it != liveDetections_.rend(); ++it)
    {
        if (it->captureSec < sinceSec) continue;
        xs.push_back(it->xCm);
        ys.push_back(it->yCm);
        if (static_cast<int>(xs.size()) >= alignCfg_.medianWindow) break;
    }
    outCount = static_cast<int>(xs.size());
    if (outCount < alignCfg_.minDetections) return false;

    auto median = [](std::vector<double>& v)
    {
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return (n % 2 == 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    };
    outXCm = median(xs);
    outYCm = median(ys);
    return true;
}

// Stop-and-look alignment (K1): (a) stop; (b) wait for minDetections frames captured
// after the stop has settled; (c) take their median; (d) inside tolerance -> lock and
// pick, otherwise one short step proportional to the error, then back to (a). Every
// measurement is taken with the robot still, so camera latency cannot cause overshoot.
DriveCmd RoomCoverageMission::computeVisualAlignStep(const MotionTuning& tuning, double nowSec, bool& outReadyToPick,
                                                     double& outLockedDistCm)
{
    outReadyToPick  = false;
    outLockedDistCm = visualPickDistCm_;
    DriveCmd stopCmd{};
    stopCmd.closeApproach = true;

    if (alignPhase_ == AlignPhase::MOVE)
    {
        if (nowSec < alignMoveEndSec_)
        {
            return alignMoveCmd_;
        }
        alignPhase_   = AlignPhase::LOOK;
        alignStopSec_ = nowSec;
    }
    if (alignStopSec_ < 0.0)
    {
        alignStopSec_ = nowSec; // first call: the stop starts now
    }

    double xCm   = 0.0;
    double yCm   = 0.0;
    int    count = 0;
    if (!medianDetectionSince(alignStopSec_ + alignCfg_.settleAfterStopSec, xCm, yCm, count))
    {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "Stopped, looking (%d/%d detections)", count, alignCfg_.minDetections);
        visualPickStatus_ = buf;
        return stopCmd;
    }

    const double xErr = xCm - visualPickDistCm_;
    const double yErr = yCm - alignCfg_.yTargetCm;

    // Overshoot on the axis just moved: reduce that axis's gain.
    auto reduceOnOvershoot = [&](double err, double tol, double& scale)
    {
        if (std::abs(err) > tol && (err > 0.0) != (lastStepErrCm_ > 0.0))
        {
            scale = std::max(alignCfg_.minGainScale, scale * alignCfg_.overshootGainFactor);
        }
    };
    if (lastStepAxis_ == AlignAxis::Y) reduceOnOvershoot(yErr, alignCfg_.yTolCm, yGainScale_);
    if (lastStepAxis_ == AlignAxis::X) reduceOnOvershoot(xErr, alignCfg_.xTolCm, xGainScale_);
    lastStepAxis_ = AlignAxis::NONE;

    if (std::abs(xErr) <= alignCfg_.xTolCm && std::abs(yErr) <= alignCfg_.yTolCm)
    {
        // Out-of-range distances are rejected, not clamped: look again instead of picking.
        if (!RobotConstants::isPickDistanceInRange(static_cast<float>(xCm)))
        {
            alignStopSec_ = nowSec;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "x=%.1fcm outside pick range, re-aligning", xCm);
            visualPickStatus_ = buf;
            return stopCmd;
        }
        outReadyToPick  = true;
        outLockedDistCm = xCm;
        char buf[96];
        std::snprintf(buf, sizeof(buf), "Aligned after %d steps, sending arm PICK (%.1fcm)", alignStepCount_, xCm);
        visualPickStatus_ = buf;
        return {};
    }

    // One step, sized from the error: rotation (or strafe) for y first, then x.
    DriveCmd    move     = stopCmd;
    double      stepSec  = 0.0;
    const char* stepName = "";
    if (std::abs(yErr) > alignCfg_.yTolCm)
    {
        if (alignCfg_.useStrafe)
        {
            const int pwm = alignCfg_.minStrafePwm;
            move.vy       = (yErr > 0.0) ? -pwm : pwm; // y > 0 is robot RIGHT; vy > 0 is LEFT
            stepSec       = std::abs(yErr) * alignCfg_.strafeSecPerCm * yGainScale_;
            stepName      = "strafe";
        }
        else
        {
            // The robot turns about its centre, US_OFFSET_FROM_CENTER_CM behind the sensor;
            // turn by the bearing difference between the paper and the target point.
            const double rangeCm  = xCm + RobotConstants::US_OFFSET_FROM_CENTER_CM;
            const double angleDeg = (std::atan2(yCm, rangeCm) - std::atan2(alignCfg_.yTargetCm, rangeCm)) * (180.0 / PI);
            const int pwm = std::min(alignCfg_.minTurnPwm, tuning.maxTurnPwm);
            move.omega    = (yErr > 0.0) ? -pwm : pwm; // y > 0 (RIGHT) -> clockwise -> omega < 0
            stepSec       = std::abs(angleDeg) * alignCfg_.turnSecPerDeg * yGainScale_;
            stepName      = "turn";
        }
        lastStepAxis_  = AlignAxis::Y;
        lastStepErrCm_ = yErr;
    }
    else
    {
        const int pwm = std::min(alignCfg_.minDrivePwm, tuning.cruiseSpeedPwm);
        move.vx       = (xErr > 0.0) ? pwm : -pwm;
        stepSec       = std::abs(xErr) * alignCfg_.driveSecPerCm * xGainScale_;
        stepName      = "drive";
        lastStepAxis_  = AlignAxis::X;
        lastStepErrCm_ = xErr;
    }
    stepSec = std::clamp(stepSec, alignCfg_.minStepSec, alignCfg_.maxStepSec);

    alignPhase_      = AlignPhase::MOVE;
    alignMoveCmd_    = move;
    alignMoveEndSec_ = nowSec + stepSec;
    ++alignStepCount_;

    char buf[112];
    std::snprintf(buf, sizeof(buf), "Step %d: %s %.2fs (x=%.1fcm, y=%+.1fcm)", alignStepCount_, stepName, stepSec, xCm,
                  yCm);
    visualPickStatus_ = buf;
    return move;
}

bool RoomCoverageMission::rejectArmTask(uint32_t taskId, const std::string& reason)
{
    if (stage_ != MissionStage::WAITING_ARM_PICKUP || activeArmTask_.action != ArmActionType::PICK_UP) return false;
    if (taskId != 0 && taskId != activeArmTask_.taskId) return false;

    activeArmTask_ = {};
    resetVisualAlign();
    lookAroundActive_ = false;
    visualPickStatus_ = reason;
    stage_ = standaloneVisualPick_ ? MissionStage::VISUAL_PICK_TEST : MissionStage::APPROACHING_PAPER;
    return true;
}

bool RoomCoverageMission::completeArmTask(uint32_t taskId, bool success)
{
    if (activeArmTask_.action == ArmActionType::NONE) return false;
    if (taskId != 0 && taskId != activeArmTask_.taskId) return false;

    if (stage_ == MissionStage::WAITING_ARM_PICKUP)
    {
        lockedPickXCm_ = activeArmTask_.targetDistFromUsCm;
        lockedPickYCm_ = alignCfg_.yTargetCm;
        activeArmTask_ = {};
        resetVisualAlign();

        if (success)
        {
            // HOLDING is not proof of a grasp: check with the camera first (K3).
            graspVerifyStartSec_ = -1.0;
            graspCheckPhase_     = GraspCheckPhase::START;
            graspBackoffDoneCm_  = 0.0;
            visualPickStatus_    = "Arm HOLDING, checking grasp with camera...";
            stage_               = MissionStage::VERIFYING_PICK;
            return true;
        }

        if (standaloneVisualPick_)
        {
            standaloneVisualPick_ = false;
            visualPickStatus_     = "Arm PICK failed (check distance/IK).";
            stage_                = MissionStage::IDLE;
            return true;
        }
        failActivePaper("Arm PICK failed -> Retrying sweep");
        return true;
    }

    if (stage_ == MissionStage::WAITING_ARM_RELEASE)
    {
        activeArmTask_ = {};
        finishArmRelease(success);
        return true;
    }

    if (stage_ == MissionStage::WAITING_ARM_UNLOAD)
    {
        activeArmTask_ = {};
        if (activePaperIdx_ >= 0 && activePaperIdx_ < static_cast<int>(papers_.size()))
        {
            papers_[activePaperIdx_].state = PaperState::COLLECTED;
        }
        activePaperIdx_ = -1;
        if (success) ++collectedCount_;
        currentSearchTarget_.reset();
        stage_ = MissionStage::SEARCHING_ROOM;
        return true;
    }

    return false;
}

void RoomCoverageMission::markCameraFrustumInspected(const FastSlam2D& slam, Pose2D pose)
{
    // Also mark Home Base drop zone as inspected so robot doesn't try to sweep over dropped papers
    const GridCell baseCell = FastSlam2D::worldToCell(homeBase_);
    for (int dy = -5; dy <= 5; ++dy)
    {
        for (int dx = -5; dx <= 5; ++dx)
        {
            const GridCell bc{baseCell.col + dx, baseCell.row + dy};
            if (FastSlam2D::inBounds(bc))
            {
                const Vec2 w = FastSlam2D::cellToWorld(bc);
                if (std::hypot(w.x - homeBase_.x, w.y - homeBase_.y) <= baseDropRadiusMm_)
                {
                    inspected_[FastSlam2D::cellIndex(bc)] = 1;
                }
            }
        }
    }

    // Raycast top-mounted camera trapezoid [minDistMm .. maxDistMm] across [-fov/2 .. +fov/2].
    // Rays stop immediately on '#' obstacles so occluded pockets behind furniture stay UNINSPECTED
    const double  halfFovRad = 0.5 * camCfg_.fovDeg * (PI / 180.0);
    constexpr int NUM_RAYS   = 65;
    for (int i = 0; i <= NUM_RAYS; ++i)
    {
        const double relAng   = -halfFovRad + (2.0 * halfFovRad * i) / NUM_RAYS;
        const double worldAng = pose.yaw + relAng;
        const double ca       = std::cos(worldAng);
        const double sa       = std::sin(worldAng);

        for (double r = 100.0; r <= camCfg_.maxDistMm; r += 35.0)
        {
            const Vec2     pt{pose.x + ca * r, pose.y + sa * r};
            const GridCell cell = FastSlam2D::worldToCell(pt);
            if (!FastSlam2D::inBounds(cell)) break;
            const char st = slam.cellState(cell);
            if (st == '#')
            {
                break; // Camera line-of-sight blocked by wall/furniture
            }
            if (r >= camCfg_.minDistMm && st == '.')
            {
                inspected_[FastSlam2D::cellIndex(cell)] = 1;
            }
        }
    }
}

std::optional<Pose2D> RoomCoverageMission::computePaperApproachPose(const FastSlam2D&         slam,
                                                                    const HolonomicNavigator& nav, Pose2D robotPose,
                                                                    Vec2 paperPos, float safetyRadiusMm) const
{
    // Prefer approaching directly along the vector from robot -> paper, then probe 16 angles around paper
    const double baseAng = std::atan2(robotPose.y - paperPos.y, robotPose.x - paperPos.x);
    for (int k = 0; k < 16; ++k)
    {
        const int    sign   = (k % 2 == 0) ? 1 : -1;
        const double offset = (k == 0) ? 0.0 : (sign * ((k + 1) / 2) * (PI / 8.0));
        const double ang    = baseAng + offset;
        const Vec2   standPos{paperPos.x + armStandOffMm_ * std::cos(ang), paperPos.y + armStandOffMm_ * std::sin(ang)};
        const GridCell standCell = FastSlam2D::worldToCell(standPos);
        if (!FastSlam2D::inBounds(standCell)) continue;
        if (slam.cellState(standCell) == '#') continue;
        if (slam.obstacleClearanceMm(standCell) < 135.0f) continue;
        // The arrival controller may stop up to 32 mm from this point. Pick a
        // stand-off where the final alignment remains possible throughout that area.
        const double facePaperYaw = std::atan2(paperPos.y - standPos.y, paperPos.x - standPos.x);
        if (std::abs(wrapAngle(facePaperYaw - robotPose.yaw)) > 4.5 * PI / 180.0 &&
            slam.sonarBlocksTurn({standPos.x, standPos.y, facePaperYaw}, 32.0))
            continue;

        const auto path =
            nav.findSmoothPath(slam, {robotPose.x, robotPose.y}, standPos, std::min(safetyRadiusMm, 175.0f), true);
        if (path.size() >= 2)
        {
            return Pose2D{standPos.x, standPos.y, facePaperYaw};
        }
    }
    return std::nullopt;
}

std::optional<Pose2D> RoomCoverageMission::chooseBestSearchGoal(const FastSlam2D& slam, const HolonomicNavigator& nav,
                                                                Pose2D pose, float safetyRadiusMm)
{
    constexpr int N     = FastSlam2D::GRID_SIZE;
    constexpr int TOTAL = FastSlam2D::TOTAL_CELLS;

    // 1. Flood-fill all reachable navigable cells from robot's current pose
    thread_local std::vector<uint8_t> reachable(TOTAL, 0);
    std::fill(reachable.begin(), reachable.end(), 0);

    const GridCell start = FastSlam2D::worldToCell({pose.x, pose.y});
    if (!FastSlam2D::inBounds(start)) return std::nullopt;

    std::queue<GridCell> q;
    q.push(start);
    reachable[FastSlam2D::cellIndex(start)] = 1;

    std::vector<GridCell> navCells;
    std::vector<GridCell> frontierCells;
    int                   inspectableFreeCount = 0;
    int                   inspectedFreeCount   = 0;

    constexpr int d4[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    constexpr int d8[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

    while (!q.empty())
    {
        const GridCell u = q.front();
        q.pop();
        const float uClear = slam.obstacleClearanceMm(u);

        if (uClear >= safetyRadiusMm)
        {
            navCells.push_back(u);
        }

        // Check if this free cell borders unknown '?' space (Exploration Frontier)
        bool bordersUnknown = false;
        for (const auto& d : d4)
        {
            const GridCell nb{u.col + d[0], u.row + d[1]};
            if (FastSlam2D::inBounds(nb) && slam.cellState(nb) == '?')
            {
                bordersUnknown = true;
            }
        }
        if (bordersUnknown && uClear >= safetyRadiusMm)
        {
            frontierCells.push_back(u);
        }

        for (const auto& d : d8)
        {
            const GridCell v{u.col + d[0], u.row + d[1]};
            if (!FastSlam2D::inBounds(v)) continue;
            const int vIdx = FastSlam2D::cellIndex(v);
            if (reachable[vIdx]) continue;
            if (slam.cellState(v) != '.') continue;

            const float vClear = slam.obstacleClearanceMm(v);
            // Include floor cells up to 100mm from walls for camera coverage counting,
            // and expand navigation flood-fill where clearance >= safetyRadiusMm (or escaping wall)
            if (vClear >= 100.0f || vClear > uClear)
            {
                reachable[vIdx] = 1;
                if (vClear >= 110.0f)
                {
                    ++inspectableFreeCount;
                    if (inspected_[vIdx]) ++inspectedFreeCount;
                }
                if (vClear >= safetyRadiusMm - 25.0f || vClear > uClear)
                {
                    q.push(v);
                }
            }
        }
    }

    if (inspectableFreeCount > 0)
    {
        coveragePct_ = 100.0 * static_cast<double>(inspectedFreeCount) / static_cast<double>(inspectableFreeCount);
    }

    // Collect uninspected reachable floor cells that belong to a paper-sized patch (>= 2 neighbors),
    // ignoring 1-pixel (5cm) wall-discretization artifacts wedged in sharp 90-deg corners
    std::vector<GridCell> uninspected;
    int                   minCol = N, maxCol = 0, minRow = N, maxRow = 0;
    for (int r = 1; r < N - 1; ++r)
    {
        for (int c = 1; c < N - 1; ++c)
        {
            const int idx = r * N + c;
            if (!reachable[idx] || inspected_[idx] || slam.obstacleClearanceMm({c, r}) < 120.0f)
            {
                continue;
            }
            int uninspNeighbors = 0;
            for (const auto& d : d8)
            {
                const int nIdx = (r + d[1]) * N + (c + d[0]);
                if (reachable[nIdx] && !inspected_[nIdx]) ++uninspNeighbors;
            }
            if (uninspNeighbors >= 2)
            {
                uninspected.push_back({c, r});
                minCol = std::min(minCol, c);
                maxCol = std::max(maxCol, c);
                minRow = std::min(minRow, r);
                maxRow = std::max(maxRow, r);
            }
        }
    }

    // 2. Boustrophedon Sweep + Camera Vantage-Point Selection over uninspected floor
    // Critically: verify unobstructed camera line-of-sight (no '#' wall between stand and target)
    // so the robot never tries to "look through" a thin divider wall or box
    auto cameraCanSee = [&](GridCell from, GridCell to) -> bool
    {
        int       x0 = from.col, y0 = from.row;
        const int x1 = to.col, y1 = to.row;
        const int dx  = std::abs(x1 - x0);
        const int dy  = -std::abs(y1 - y0);
        const int sx  = x0 < x1 ? 1 : -1;
        const int sy  = y0 < y1 ? 1 : -1;
        int       err = dx + dy;
        while (true)
        {
            if (slam.cellState({x0, y0}) == '#') return false;
            if (x0 == x1 && y0 == y1) break;
            const int e2 = 2 * err;
            if (e2 >= dy)
            {
                err += dy;
                x0 += sx;
            }
            if (e2 <= dx)
            {
                err += dx;
                y0 += sy;
            }
        }
        return true;
    };

    if (inspectableFreeCount >= 40 && coveragePct_ >= 98.5 && frontierCells.empty())
    {
        coveragePct_ = 100.0;
        return std::nullopt;
    }

    if (!uninspected.empty())
    {
        constexpr int LANE_WIDTH_CELLS = 11; // 550mm per Boustrophedon lane
        Pose2D        bestVantage{};
        double        bestScore      = -1e12;
        bool          foundCandidate = false;

        // Sample candidate navigable poses across the room
        const size_t stride = std::max<size_t>(1, navCells.size() / 110);
        for (size_t i = 0; i < navCells.size(); i += stride)
        {
            const GridCell stand         = navCells[i];
            const Vec2     standWorld    = FastSlam2D::cellToWorld(stand);
            const double   distFromRobot = std::hypot(standWorld.x - pose.x, standWorld.y - pose.y);

            // Find centroid of nearby visible uninspected floor within camera range
            double sumX = 0.0, sumY = 0.0;
            int    gainCount         = 0;
            int    earliestLaneBonus = 0;

            const size_t uStride = std::max<size_t>(1, uninspected.size() / 160);
            for (size_t j = 0; j < uninspected.size(); j += uStride)
            {
                const Vec2   uw = FastSlam2D::cellToWorld(uninspected[j]);
                const double d  = std::hypot(uw.x - standWorld.x, uw.y - standWorld.y);
                if (d >= camCfg_.minDistMm && d <= camCfg_.maxDistMm * 0.90 && cameraCanSee(stand, uninspected[j]))
                {
                    sumX += uw.x;
                    sumY += uw.y;
                    ++gainCount;
                    const int laneIdx = (uninspected[j].col - minCol) / LANE_WIDTH_CELLS;
                    if (laneIdx == 0) earliestLaneBonus += 3;
                }
            }

            if (gainCount == 0) continue;

            const double targetYaw     = std::atan2(sumY / gainCount - standWorld.y, sumX / gainCount - standWorld.x);
            const double headingChange = std::abs(wrapAngle(targetYaw - pose.yaw));

            const double score =
                (gainCount * 45.0) + (earliestLaneBonus * 18.0) - (0.45 * distFromRobot) - (85.0 * headingChange);

            if (score > bestScore)
            {
                const auto path = nav.findSmoothPath(slam, {pose.x, pose.y}, standWorld, safetyRadiusMm, false);
                if (path.size() >= 2 || distFromRobot < 80.0)
                {
                    bestScore      = score;
                    bestVantage    = {standWorld.x, standWorld.y, targetYaw};
                    foundCandidate = true;
                }
            }
        }

        if (foundCandidate)
        {
            return bestVantage;
        }
    }

    // 3. If all currently mapped floor is inspected, advance to nearest LiDAR Exploration Frontier
    if (!frontierCells.empty())
    {
        GridCell bestFront = frontierCells.front();
        double   bestDist  = 1e12;
        for (const auto& fc : frontierCells)
        {
            // Require cluster of at least 2 frontier neighbors to ignore single-cell noise
            int fNeighbors = 0;
            for (const auto& d : d8)
            {
                const GridCell nb{fc.col + d[0], fc.row + d[1]};
                if (FastSlam2D::inBounds(nb) && slam.cellState(nb) == '?') ++fNeighbors;
            }
            if (fNeighbors < 2) continue;

            const Vec2   fw = FastSlam2D::cellToWorld(fc);
            const double d  = std::hypot(fw.x - pose.x, fw.y - pose.y);
            if (d > 120.0 && d < bestDist)
            {
                bestDist  = d;
                bestFront = fc;
            }
        }
        if (bestDist < 1e11)
        {
            const Vec2 fw = FastSlam2D::cellToWorld(bestFront);
            return Pose2D{fw.x, fw.y, std::atan2(fw.y - pose.y, fw.x - pose.x)};
        }
    }

    // Entire reachable room has been mapped and 100% swept by the camera FoV
    if (inspectableFreeCount < 20)
    {
        // Map just started initializing; spin slightly in place to gather full surroundings
        return Pose2D{pose.x, pose.y, wrapAngle(pose.yaw + PI * 0.5)};
    }
    coveragePct_ = 100.0;
    return std::nullopt;
}

RoomCoverageMission::MissionStep RoomCoverageMission::update(const FastSlam2D& slam, HolonomicNavigator& nav,
                                                             Pose2D pose, const MotionTuning& tuning, double nowSec)
{
    auto step = planStep(slam, nav, pose, tuning, nowSec);
    // Inform UI if close to mapped ultrasonic obstacle, without locking up manual/escape turns
    step.mappedTurnBlocked =
        (step.drive.vx == 0 && step.drive.vy == 0 && step.drive.omega != 0) && slam.sonarBlocksTurn(pose);
    return step;
}

RoomCoverageMission::MissionStep RoomCoverageMission::planStep(const FastSlam2D& slam, HolonomicNavigator& nav,
                                                               Pose2D pose, const MotionTuning& tuning, double nowSec)
{
    MissionStep step{};

    // Standalone Visual Align & Pick Test works even before LiDAR/SLAM is initialized
    if (stage_ == MissionStage::VISUAL_PICK_TEST)
    {
        bool   readyToPick  = false;
        double lockedDistCm = visualPickDistCm_;
        step.drive          = computeVisualAlignStep(tuning, nowSec, readyToPick, lockedDistCm);
        if (readyToPick)
        {
            activeArmTask_.taskId             = nextArmTaskId_++;
            activeArmTask_.action             = ArmActionType::PICK_UP;
            activeArmTask_.paperId            = -1;
            activeArmTask_.targetForwardMm    = (lockedDistCm + RobotConstants::US_OFFSET_FROM_CENTER_CM) * 10.0;
            activeArmTask_.targetLeftMm       = 0.0;
            activeArmTask_.targetDistFromUsCm = lockedDistCm;
            armActionStartedSec_              = nowSec;
            stage_                            = MissionStage::WAITING_ARM_PICKUP;
            step.drive                        = {};
        }
        step.stage           = stage_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    if (stage_ == MissionStage::WAITING_ARM_PICKUP && standaloneVisualPick_)
    {
        step.drive = {};
        if (autoSimArm_ && (nowSec - armActionStartedSec_ >= 1.4))
        {
            completeArmTask(activeArmTask_.taskId, true);
        }
        step.stage           = stage_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    // Grasp check and arm release keep the robot still and work without SLAM, so the
    // standalone visual pick test uses them too.
    if (stage_ == MissionStage::VERIFYING_PICK || stage_ == MissionStage::WAITING_ARM_RELEASE)
    {
        step.drive = {};
        if (stage_ == MissionStage::VERIFYING_PICK)
        {
            step.drive = verifyGrasp(pose, tuning, nowSec);
        }
        else if (autoSimArm_ && (nowSec - armActionStartedSec_ >= 1.1))
        {
            completeArmTask(activeArmTask_.taskId, true);
        }
        step.stage           = stage_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    if (!slam.isInitialized())
    {
        step.stage           = stage_;
        step.coveragePercent = 0.0;
        if (stage_ == MissionStage::MANUAL_WASD)
        {
            step.drive = manualCmd_;
        }
        return step;
    }

    markCameraFrustumInspected(slam, pose);

    if (stage_ == MissionStage::IDLE || stage_ == MissionStage::MISSION_COMPLETE)
    {
        step.stage           = stage_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    if (stage_ == MissionStage::MANUAL_WASD)
    {
        step.stage           = stage_;
        step.drive           = manualCmd_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    if (stage_ == MissionStage::CLICK_GOAL)
    {
        auto navRes      = nav.computeControl(slam, pose, clickGoal_, std::nullopt, tuning, true, false);
        step.plannedPath = std::move(navRes.worldPath);
        step.activeGoal  = clickGoal_;
        if (navRes.arrived)
        {
            stage_     = MissionStage::IDLE;
            step.drive = {};
        }
        else
        {
            step.drive = navRes.cmd;
        }
        step.stage           = stage_;
        step.coveragePercent = coveragePct_;
        return step;
    }

    // Autonomous Room Clean State Machine:
    // Priority 1: While searching, immediately interrupt if a PENDING paper is spotted
    if (stage_ == MissionStage::SEARCHING_ROOM)
    {
        int    bestIdx  = -1;
        double bestDist = 1e12;
        for (int i = 0; i < static_cast<int>(papers_.size()); ++i)
        {
            if (papers_[i].state != PaperState::PENDING) continue;
            const double d = std::hypot(papers_[i].pos.x - pose.x, papers_[i].pos.y - pose.y);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx  = i;
            }
        }

        if (bestIdx >= 0)
        {
            activePaperIdx_        = bestIdx;
            papers_[bestIdx].state = PaperState::ACTIVE;
            lookAroundActive_      = false;
            graspRetryUsed_        = false;
            currentSearchTarget_.reset();
            stage_ = MissionStage::APPROACHING_PAPER;
        }
    }

    if (stage_ == MissionStage::APPROACHING_PAPER)
    {
        if (activePaperIdx_ < 0 || activePaperIdx_ >= static_cast<int>(papers_.size()))
        {
            stage_ = MissionStage::SEARCHING_ROOM;
        }
        else
        {
            // When real calibrated camera sees a paper within close visual-servoing range (<= 45 cm),
            // use closed-loop camera alignment (rotate y->0, then drive x->target) to align for pickup
            // A step that is under way is always finished before falling back to navigation.
            const bool useLiveVisualServo =
                (alignPhase_ == AlignPhase::MOVE) || (liveCam_.valid && (nowSec - liveCam_.updatedAtSec <= 0.50) &&
                                                      (liveCam_.xCm <= 45.0) && (std::abs(liveCam_.yCm) <= 28.0));

            if (useLiveVisualServo)
            {
                lookAroundActive_   = false;
                bool   readyToPick  = false;
                double lockedDistCm = visualPickDistCm_;
                step.drive          = computeVisualAlignStep(tuning, nowSec, readyToPick, lockedDistCm);
                step.activeGoal     = papers_[activePaperIdx_].pos;
                if (readyToPick)
                {
                    activeArmTask_.taskId             = nextArmTaskId_++;
                    activeArmTask_.action             = ArmActionType::PICK_UP;
                    activeArmTask_.paperId            = papers_[activePaperIdx_].id;
                    activeArmTask_.targetForwardMm    = (lockedDistCm + RobotConstants::US_OFFSET_FROM_CENTER_CM) * 10.0;
                    activeArmTask_.targetLeftMm       = 0.0;
                    activeArmTask_.targetDistFromUsCm = lockedDistCm;
                    armActionStartedSec_              = nowSec;
                    stage_                            = MissionStage::WAITING_ARM_PICKUP;
                    step.drive                        = {};
                }
            }
            else if (lookAroundActive_)
            {
                resetVisualAlign();
                step.drive      = computeLookAroundStep(pose, nowSec);
                step.activeGoal = papers_[activePaperIdx_].pos;
            }
            else
            {
                resetVisualAlign(); // the next alignment starts with a fresh stop
                const Vec2 paperPos = papers_[activePaperIdx_].pos;
                const auto approach = computePaperApproachPose(slam, nav, pose, paperPos, tuning.safetyRadiusMm);
                if (!approach.has_value())
                {
                    papers_[activePaperIdx_].state = PaperState::SKIPPED;
                    activePaperIdx_                = -1;
                    stage_                         = MissionStage::SEARCHING_ROOM;
                }
                else
                {
                    MotionTuning dockTuning     = tuning;
                    dockTuning.arrivalPosTolMm  = 32.0f;
                    dockTuning.arrivalYawTolDeg = 4.5f;
                    const bool closeZone        = std::hypot(approach->x - pose.x, approach->y - pose.y) < 350.0;
                    auto navRes = nav.computeControl(slam, pose, {approach->x, approach->y}, approach->yaw, dockTuning,
                                                     true, closeZone);

                    step.plannedPath = std::move(navRes.worldPath);
                    step.activeGoal  = Vec2{approach->x, approach->y};

                    if (navRes.arrived)
                    {
                        // Never pick from map coordinates (K2): the camera must confirm the
                        // paper first. Look around in place; visual alignment takes over
                        // as soon as the camera sees it.
                        startLookAround(pose.yaw);
                        step.drive = {};
                    }
                    else
                    {
                        step.drive = navRes.cmd;
                    }
                }
            }
        }
    }

    if (stage_ == MissionStage::WAITING_ARM_PICKUP)
    {
        step.drive = {};
        if (autoSimArm_ && (nowSec - armActionStartedSec_ >= 1.4))
        {
            completeArmTask(activeArmTask_.taskId, true);
        }
    }

    if (stage_ == MissionStage::RETURNING_TO_BASE)
    {
        MotionTuning baseTuning     = tuning;
        baseTuning.arrivalPosTolMm  = 45.0f;
        baseTuning.arrivalYawTolDeg = 8.0f;
        auto navRes                 = nav.computeControl(slam, pose, homeBase_, 0.0, baseTuning, true, false);
        step.plannedPath            = std::move(navRes.worldPath);
        step.activeGoal             = homeBase_;

        if (!navRes.arrived && (!navRes.hasPath || slam.sonarBlocksTurn({homeBase_.x, homeBase_.y, 0})))
        {
            // The marked base is a drop zone. If the origin cannot be used, park inside
            // it with room to turn and point the gripper toward its centre.
            bool foundDock = false;
            for (double radius : {150.0, 225.0})
            {
                for (int i = 0; i < 8; ++i)
                {
                    const double a = i * PI / 4.0;
                    const Vec2   dock{homeBase_.x + radius * std::cos(a), homeBase_.y + radius * std::sin(a)};
                    if (slam.obstacleClearanceMm(FastSlam2D::worldToCell(dock)) <
                        tuning.safetyRadiusMm + baseTuning.arrivalPosTolMm)
                        continue;
                    auto candidate = nav.computeControl(slam, pose, dock, wrapAngle(a + PI), baseTuning, false);
                    if (!candidate.hasPath) continue;
                    navRes    = std::move(candidate);
                    foundDock = true;
                    break;
                }
                if (foundDock) break;
            }
        }

        if (navRes.arrived)
        {
            if (activePaperIdx_ >= 0)
            {
                activeArmTask_.taskId             = nextArmTaskId_++;
                activeArmTask_.action             = ArmActionType::UNLOAD;
                activeArmTask_.paperId            = papers_[activePaperIdx_].id;
                activeArmTask_.targetForwardMm    = 285.0;
                activeArmTask_.targetLeftMm       = 0.0;
                activeArmTask_.targetDistFromUsCm = 16.0;
                armActionStartedSec_              = nowSec;
                stage_                            = MissionStage::WAITING_ARM_UNLOAD;
            }
            else
            {
                stage_ = MissionStage::MISSION_COMPLETE;
            }
            step.drive = {};
        }
        else
        {
            step.drive = navRes.cmd;
        }
    }

    if (stage_ == MissionStage::WAITING_ARM_UNLOAD)
    {
        step.drive = {};
        if (autoSimArm_ && (nowSec - armActionStartedSec_ >= 1.1))
        {
            completeArmTask(activeArmTask_.taskId, true);
        }
    }

    if (stage_ == MissionStage::SEARCHING_ROOM)
    {
        bool needNewTarget = !currentSearchTarget_.has_value() || (nowSec - searchTargetPickedAtSec_ >= 3.5);
        if (currentSearchTarget_.has_value())
        {
            const GridCell tc = FastSlam2D::worldToCell({currentSearchTarget_->x, currentSearchTarget_->y});
            if (slam.cellState(tc) == '#') needNewTarget = true;
        }

        if (!needNewTarget && currentSearchTarget_.has_value())
        {
            auto navRes = nav.computeControl(slam, pose, {currentSearchTarget_->x, currentSearchTarget_->y},
                                             currentSearchTarget_->yaw, tuning, true, false);
            if (navRes.arrived || !navRes.hasPath)
            {
                needNewTarget = true;
            }
            else
            {
                step.plannedPath = std::move(navRes.worldPath);
                step.activeGoal  = Vec2{currentSearchTarget_->x, currentSearchTarget_->y};
                step.drive       = navRes.cmd;
            }
        }

        if (needNewTarget)
        {
            currentSearchTarget_     = chooseBestSearchGoal(slam, nav, pose, tuning.safetyRadiusMm);
            searchTargetPickedAtSec_ = nowSec;
            if (!currentSearchTarget_.has_value())
            {
                // Room is 100% swept. Drive home to Base (0,0) to finish cleanly
                activePaperIdx_ = -1;
                stage_          = MissionStage::RETURNING_TO_BASE;
            }
            else
            {
                auto navRes      = nav.computeControl(slam, pose, {currentSearchTarget_->x, currentSearchTarget_->y},
                                                      currentSearchTarget_->yaw, tuning, true, false);
                step.plannedPath = std::move(navRes.worldPath);
                step.activeGoal  = Vec2{currentSearchTarget_->x, currentSearchTarget_->y};
                step.drive       = navRes.cmd;
            }
        }
    }

    step.stage           = stage_;
    step.coveragePercent = coveragePct_;
    return step;
}

// =============================================================================
// 2. VIRTUAL FURNISHED ROOM SIMULATOR IMPLEMENTATION
// =============================================================================
VirtualRoomSimulator::VirtualRoomSimulator()
{
    resetScenario();
}

void VirtualRoomSimulator::resetScenario()
{
    // Robot starts at (0, 0) WITH A WALL JUST 9 CM BEHIND ITS REAR BUMPER (x = -220mm)
    // This immediately demonstrates that rear obstacles never block forward motion
    pose_  = {0.0, 0.0, 0.0};
    vxMmS_ = vyMmS_ = omegaRadS_ = 0.0;
    scanTimerSec_                = 0.2; // Trigger immediate initial scan

    boxes_.clear();
    // Outer room walls (3.6m x 3.0m room: x in [-220 .. 3380], y in [-1500 .. 1500])
    boxes_.push_back({-280.0, -1560.0, -220.0, 1560.0});  // Rear wall right behind Home Base
    boxes_.push_back({3380.0, -1560.0, 3440.0, 1560.0});  // Far front wall
    boxes_.push_back({-280.0, 1500.0, 3440.0, 1560.0});   // Left wall
    boxes_.push_back({-280.0, -1560.0, 3440.0, -1500.0}); // Right wall

    // Interior furniture / obstacles (creating blind spots behind them)
    boxes_.push_back({1150.0, 150.0, 1650.0, 650.0});   // Center-left box/table
    boxes_.push_back({2150.0, -900.0, 2550.0, -350.0}); // Far-right cabinet
    boxes_.push_back({850.0, -1500.0, 1020.0, -820.0}); // Short divider wall

    // Low floor obstacle (e.g., 8cm book/shoebox): invisible to top-mounted LiDAR,
    // detected only by HC-SR04 ultrasonics and fused into the 2D SLAM map
    lowBoxes_.clear();
    lowBoxes_.push_back({1720.0, -240.0, 1980.0, 40.0});

    pendingLiveDetections_.clear();
    nextCameraCaptureSec_ = 0.0;

    // Scatter 4 crumpled paper balls across the room (including behind obstacles)
    simFloorPapers_.clear();
    simFloorPapers_.push_back({950.0, -320.0});
    simFloorPapers_.push_back({2050.0, 780.0});
    simFloorPapers_.push_back({2880.0, -980.0});
    simFloorPapers_.push_back({2950.0, 920.0});
}

void VirtualRoomSimulator::addVirtualPaper(Vec2 pos)
{
    simFloorPapers_.push_back(pos);
}

double VirtualRoomSimulator::castRayListMm(const std::vector<BoxObstacle>& list, Vec2 origin, double worldAngleRad,
                                           double maxRangeMm)
{
    const double dx    = std::cos(worldAngleRad);
    const double dy    = std::sin(worldAngleRad);
    double       bestT = maxRangeMm;

    for (const auto& b : list)
    {
        double tmin = 0.0;
        double tmax = bestT;

        if (std::abs(dx) < 1e-9)
        {
            if (origin.x < b.minX || origin.x > b.maxX) continue;
        }
        else
        {
            double t1 = (b.minX - origin.x) / dx;
            double t2 = (b.maxX - origin.x) / dx;
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) continue;
        }

        if (std::abs(dy) < 1e-9)
        {
            if (origin.y < b.minY || origin.y > b.maxY) continue;
        }
        else
        {
            double t1 = (b.minY - origin.y) / dy;
            double t2 = (b.maxY - origin.y) / dy;
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) continue;
        }

        if (tmin > 1.0 && tmin < bestT)
        {
            bestT = tmin;
        }
    }
    return bestT;
}

double VirtualRoomSimulator::rearClearanceMm() const
{
    // Three rays straight back from the rear edge: both corners and the middle.
    const double c     = std::cos(pose_.yaw);
    const double s     = std::sin(pose_.yaw);
    const double rearX = -RobotConstants::CHASSIS_LENGTH_MM / 2.0;
    double       best  = 3000.0;
    for (const double side : {-RobotConstants::CHASSIS_WIDTH_MM / 2.0, 0.0, RobotConstants::CHASSIS_WIDTH_MM / 2.0})
    {
        const Vec2 origin{pose_.x + c * rearX - s * side, pose_.y + s * rearX + c * side};
        best = std::min(best, castLidarRayMm(origin, pose_.yaw + PI, 3000.0));
    }
    return best;
}

double VirtualRoomSimulator::castLidarRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const
{
    return castRayListMm(boxes_, origin, worldAngleRad, maxRangeMm);
}

double VirtualRoomSimulator::castUltrasonicRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const
{
    const double tall = castRayListMm(boxes_, origin, worldAngleRad, maxRangeMm);
    return castRayListMm(lowBoxes_, origin, worldAngleRad, tall);
}

bool VirtualRoomSimulator::step(DriveCmd cmd, double dtSec, int16_t outWheelRpm[4], uint16_t outUsMm[3],
                                std::vector<RawLidarSample>& outScanIfReady)
{
    // Full-scale speed at 255 PWM = 120 RPM = 364.4 mm/s
    constexpr double pwmToMmS  = 364.4 / 255.0;
    constexpr double pwmToRadS = pwmToMmS / 160.0;

    // Cast each cone from its transducer face; report gap beyond the chassis edge.
    auto sampleSonar = [&](double direction, double edge, double inset)
    {
        const double angle = pose_.yaw + direction;
        const Vec2   face{pose_.x + (edge - inset) * std::cos(angle), pose_.y + (edge - inset) * std::sin(angle)};
        double       closest = 2000.0;
        for (int ray = -1; ray <= 1; ++ray)
        {
            const double range = castUltrasonicRayMm(face, angle + ray * 7.0 * PI / 180.0, 2150.0);
            closest            = std::min(closest, std::max(0.0, range - inset));
        }
        return closest;
    };
    const double curUsF = sampleSonar(0, 125, 5);
    const double curUsL = sampleSonar(PI / 2, 100, 8);
    const double curUsR = sampleSonar(-PI / 2, 100, 8);

    DirectionalClearances turnClearance;
    turnClearance.spinMm = sonarSpinGap(curUsF, curUsL, curUsR, 250, 200);
    if (evaluateDirectionalSafety(cmd.vx, cmd.vy, cmd.omega, turnClearance, cmd.closeApproach) & SAFETY_BLOCK_SPIN)
    {
        cmd.omega  = 0;
        omegaRadS_ = 0;
    }
    const double frontStop = cmd.closeApproach ? 105.0 : 220.0;
    const double sideStop  = cmd.closeApproach ? 115.0 : 190.0;
    if (cmd.vx > 0 && curUsF <= frontStop)
    {
        cmd.vx = 0;
        vxMmS_ = 0.0;
    }
    else if (cmd.vx > 0 && !cmd.closeApproach && curUsF < 580.0)
    {
        const int cap = static_cast<int>(50.0 + 125.0 * (curUsF - 220.0) / 360.0);
        if (cmd.vx > cap) cmd.vx = cap;
    }
    if (cmd.vy > 0 && curUsL <= sideStop)
    {
        cmd.vy = 0;
        vyMmS_ = 0.0;
    }
    if (cmd.vy < 0 && curUsR <= sideStop)
    {
        cmd.vy = 0;
        vyMmS_ = 0.0;
    }

    const double targetVx = cmd.vx * pwmToMmS;
    const double targetVy = cmd.vy * pwmToMmS * 0.90;
    const double targetOm = cmd.omega * pwmToRadS;

    // First-order actuator dynamics
    const double alpha = std::clamp(dtSec * 12.0, 0.0, 1.0);
    vxMmS_ += alpha * (targetVx - vxMmS_);
    vyMmS_ += alpha * (targetVy - vyMmS_);
    omegaRadS_ += alpha * (targetOm - omegaRadS_);

    const double c = std::cos(pose_.yaw);
    const double s = std::sin(pose_.yaw);
    const Vec2   nextPos{pose_.x + (c * vxMmS_ - s * vyMmS_) * dtSec, pose_.y + (s * vxMmS_ + c * vyMmS_) * dtSec};

    // Physical wall & low-obstacle collision stop (chassis radius ~125mm)
    bool collides     = false;
    auto checkBoxList = [&](const std::vector<BoxObstacle>& list)
    {
        for (const auto& b : list)
        {
            const double cx = std::clamp(nextPos.x, b.minX, b.maxX);
            const double cy = std::clamp(nextPos.y, b.minY, b.maxY);
            if (std::hypot(nextPos.x - cx, nextPos.y - cy) < 125.0)
            {
                collides = true;
                return;
            }
        }
    };
    checkBoxList(boxes_);
    if (!collides) checkBoxList(lowBoxes_);
    if (!collides)
    {
        pose_.x = nextPos.x;
        pose_.y = nextPos.y;
    }
    else
    {
        vxMmS_ = 0.0;
        vyMmS_ = 0.0;
    }
    pose_.yaw = wrapAngle(pose_.yaw + omegaRadS_ * dtSec);

    // Wheel RPM feedback for SLAM odometry integration
    constexpr double mmSToRpm = 60.0 / (PI * 58.0);
    const double     omLin    = omegaRadS_ * 160.0;
    outWheelRpm[0]            = static_cast<int16_t>(std::lround((vxMmS_ - vyMmS_ - omLin) * mmSToRpm));
    outWheelRpm[1]            = static_cast<int16_t>(std::lround((vxMmS_ + vyMmS_ + omLin) * mmSToRpm));
    outWheelRpm[2]            = static_cast<int16_t>(std::lround((vxMmS_ + vyMmS_ - omLin) * mmSToRpm));
    outWheelRpm[3]            = static_cast<int16_t>(std::lround((vxMmS_ - vyMmS_ + omLin) * mmSToRpm));

    outUsMm[0] = static_cast<uint16_t>(sampleSonar(0, 125, 5));
    outUsMm[1] = static_cast<uint16_t>(sampleSonar(PI / 2, 100, 8));
    outUsMm[2] = static_cast<uint16_t>(sampleSonar(-PI / 2, 100, 8));

    // 10 Hz 360-point synthetic RPLIDAR C1 scan (only sees tall walls/furniture, shoots over lowBoxes_)
    scanTimerSec_ += dtSec;
    if (scanTimerSec_ >= 0.10)
    {
        scanTimerSec_ = 0.0;
        outScanIfReady.clear();
        outScanIfReady.reserve(360);
        for (int deg = 0; deg < 360; ++deg)
        {
            // C1 reports clockwise degrees from robot +X
            const double worldAng = pose_.yaw - deg * (PI / 180.0);
            const double dist     = castLidarRayMm({pose_.x, pose_.y}, worldAng, 11800.0);
            if (dist < 11750.0)
            {
                outScanIfReady.push_back({static_cast<double>(deg), dist});
            }
        }
        return true;
    }
    return false;
}

std::vector<VirtualRoomSimulator::SimCameraSighting>
VirtualRoomSimulator::detectVisiblePapers(const CameraFovConfig& fov) const
{
    std::vector<SimCameraSighting> res;
    const double                   halfFovRad = 0.5 * fov.fovDeg * (PI / 180.0);
    const double                   c          = std::cos(pose_.yaw);
    const double                   s          = std::sin(pose_.yaw);

    for (const Vec2& p : simFloorPapers_)
    {
        const double dx   = p.x - pose_.x;
        const double dy   = p.y - pose_.y;
        const double dist = std::hypot(dx, dy);
        if (dist < fov.minDistMm || dist > fov.maxDistMm) continue;

        const double worldAng = std::atan2(dy, dx);
        const double relAng   = wrapAngle(worldAng - pose_.yaw);
        if (std::abs(relAng) > halfFovRad) continue;

        // Check if any wall/furniture or low box occludes camera line-of-sight to this paper
        const double wallDist = castUltrasonicRayMm({pose_.x, pose_.y}, worldAng, dist + 50.0);
        if (wallDist + 15.0 < dist) continue;

        const double fwd  = c * dx + s * dy;
        const double left = -s * dx + c * dy;
        res.push_back({fwd, left});
    }
    return res;
}

std::vector<VirtualRoomSimulator::SimLiveDetection> VirtualRoomSimulator::pollLiveCamera(double                 nowSec,
                                                                                         const CameraFovConfig& fov)
{
    if (nowSec >= nextCameraCaptureSec_)
    {
        nextCameraCaptureSec_ = nowSec + 1.0 / kCameraFps;
        const auto visible    = detectVisiblePapers(fov);
        const SimCameraSighting* nearest = nullptr;
        for (const auto& v : visible)
        {
            if (nearest == nullptr || std::hypot(v.forwardMm, v.leftMm) < std::hypot(nearest->forwardMm, nearest->leftMm))
            {
                nearest = &v;
            }
        }
        if (nearest != nullptr)
        {
            pendingLiveDetections_.push_back({nowSec, (nearest->forwardMm - RobotConstants::CENTER_TO_FRONT_US_MM) * 0.1,
                                              -nearest->leftMm * 0.1});
        }
    }

    std::vector<SimLiveDetection> due;
    auto                          it = pendingLiveDetections_.begin();
    while (it != pendingLiveDetections_.end() && it->captureSec + cameraLatencySec_ <= nowSec)
    {
        due.push_back(*it);
        ++it;
    }
    pendingLiveDetections_.erase(pendingLiveDetections_.begin(), it);
    return due;
}

void VirtualRoomSimulator::notifyPickupAt(Vec2 grabWorldPos)
{
    for (auto it = simFloorPapers_.begin(); it != simFloorPapers_.end(); ++it)
    {
        if (std::hypot(it->x - grabWorldPos.x, it->y - grabWorldPos.y) <= 220.0)
        {
            simFloorPapers_.erase(it);
            return;
        }
    }
}

} // namespace rc
