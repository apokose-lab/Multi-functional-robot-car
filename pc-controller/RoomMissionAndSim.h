#pragma once

#include "CoreSlamNav.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace rc
{

struct CameraFovConfig
{
    double minDistMm = 180.0;  // Blind spot directly under front bumper
    double maxDistMm = 1150.0; // Effective paper-ball recognition distance ahead
    double fovDeg    = 64.0;   // Horizontal camera field of view (deg)
};

enum class PaperState : uint8_t
{
    PENDING   = 0,
    ACTIVE    = 1,
    COLLECTED = 2,
    SKIPPED   = 3
};

struct PaperItem
{
    int        id = 0;
    Vec2       pos{}; // World map coordinates (mm)
    double     confidence = 1.0;
    int        sightings  = 1;
    int        failCount  = 0;
    PaperState state      = PaperState::PENDING;
};

enum class ArmActionType : uint8_t
{
    NONE    = 0,
    PICK_UP = 1,
    UNLOAD  = 2,
    RELEASE = 3 // open the gripper and park after a failed grasp (sent as NetArmAction::Park)
};

struct ArmTaskInfo
{
    uint32_t      taskId  = 0;
    ArmActionType action  = ArmActionType::NONE;
    int           paperId = -1;
    // Residual position of the paper in the robot body frame (mm) when stopped for pickup,
    // passed to the 4-DOF arm inverse kinematics
    double targetForwardMm = RobotConstants::PICK_STAND_OFF_MM;
    double targetLeftMm    = 0.0;
    // Exact distance from front ultrasonic sensor face (cm) for ServoArm::cmdPick/cmdDrop
    double targetDistFromUsCm = RobotConstants::PICK_TARGET_CM;
};

// One camera detection kept for stop-and-look alignment.
struct LiveCameraDetection
{
    double captureSec; // camera capture time on the mission clock
    double xCm;        // forward from the front US sensor
    double yCm;        // lateral, +RIGHT
};

// Visual alignment (stop-and-look) tuning. Step gains are seconds of motion per unit of
// error at the minimum PWM; they set how far one step moves, and each step is followed
// by a fresh measurement, so a wrong gain costs extra steps rather than accuracy.
// A detection within this distance of a known paper updates that paper instead of adding
// a new one. Two papers closer than this are mapped as one (K5; was 185 mm).
constexpr double PAPER_MERGE_RADIUS_MM = 100.0;

// |omega| command above which the robot counts as spinning fast: SLAM skips its scan
// match, and camera detections do not update the paper map (pose and capture time drift
// apart too much while turning).
constexpr int SPINNING_FAST_OMEGA = 75;

// A paper is skipped after this many failed pick attempts.
constexpr int MAX_PICK_ATTEMPTS = 2;

// Grasp verification (K3): after HOLDING, wait at most this long for fresh detections;
// a paper still seen within this radius of the locked pick position means the grasp failed.
constexpr double GRASP_VERIFY_TIMEOUT_SEC = 1.5;
constexpr double GRASP_VERIFY_RADIUS_CM   = 3.0;
// Before the grasp check the robot backs straight up this far (T-P16), so a paper left on
// the floor is not hidden under the gripper and is seen clearly in front of the robot.
constexpr double GRASP_BACKOFF_CM = 9.0;
// Reversing gives up after this multiple of the nominal time (driveSecPerCm x distance).
constexpr double GRASP_BACKOFF_TIMEOUT_FACTOR = 3.0;
// A rear clearance (from the chassis edge, Brain LiDAR back sector) older than this is
// unknown, and an unknown rear means no backing up.
constexpr double REAR_CLEARANCE_MAX_AGE_SEC = 1.0;

// Look-around after a map-based arrival without a camera sighting (K2): headings
// relative to the arrival yaw, visited in this order with a stop at each.
constexpr double LOOK_AROUND_OFFSETS_DEG[] = {0.0, 12.5, 25.0, -12.5, -25.0};
constexpr int    LOOK_AROUND_HEADINGS     = static_cast<int>(sizeof(LOOK_AROUND_OFFSETS_DEG) / sizeof(double));
constexpr double LOOK_AROUND_YAW_TOL_DEG  = 3.0;
constexpr int    LOOK_AROUND_TURN_PWM     = 65;
// Long enough for settling plus three frames at 16 fps after a ~0.3 s pipeline delay.
constexpr double LOOK_AROUND_WAIT_SEC = 1.0;

// Fix the lateral error by mecanum strafe instead of rotation.
constexpr bool ALIGN_USE_STRAFE = false;

struct VisualAlignConfig
{
    bool   useStrafe          = ALIGN_USE_STRAFE;
    // Camera y the paper must end at so it lies under the gripper. The arm reaches
    // straight ahead from its base, so a base offset to the right (+) needs the paper
    // the same distance to the right; camera y and the offset are both +right.
    double yTargetCm = RobotConstants::ARM_LATERAL_OFFSET_CM;
    int    minDetections      = 3;     // detections captured after the stop before measuring
    int    medianWindow       = 5;     // newest detections used for the median
    double settleAfterStopSec = 0.25;  // ignore frames captured while the chassis is still coasting
    double xTolCm             = 1.5;
    double yTolCm             = 1.5;
    int    minTurnPwm         = 58; // smallest PWM that still turns / drives the robot
    int    minDrivePwm        = 55;
    int    minStrafePwm       = 65;
    double turnSecPerDeg      = 0.020;
    double driveSecPerCm      = 0.075;
    double strafeSecPerCm     = 0.085;
    double minStepSec         = 0.06;
    double maxStepSec         = 0.60;
    // When a step overshoots (the error changes sign), that axis's gain is multiplied by
    // this, down to minGainScale. Keeps the loop from oscillating if the real robot moves
    // further per second than the gains assume.
    double overshootGainFactor = 0.5;
    double minGainScale        = 0.125;
};

struct LiveCameraPaper
{
    bool   valid        = false;
    double xCm          = 0.0; // Forward distance from front ultrasonic sensor (cm)
    double yCm          = 0.0; // Lateral offset from robot centerline (cm, +RIGHT, -LEFT)
    double confidence   = 0.0;
    double updatedAtSec = -100.0;
};

enum class MissionStage : uint8_t
{
    IDLE               = 0,
    MANUAL_WASD        = 1,
    CLICK_GOAL         = 2,
    SEARCHING_ROOM     = 3,
    APPROACHING_PAPER  = 4,
    WAITING_ARM_PICKUP = 5,
    RETURNING_TO_BASE  = 6,
    WAITING_ARM_UNLOAD = 7,
    MISSION_COMPLETE    = 8,
    VISUAL_PICK_TEST    = 9,
    VERIFYING_PICK      = 10, // arm reports HOLDING; checking with the camera that the paper is gone
    WAITING_ARM_RELEASE = 11  // grasp failed; arm opens and parks before re-aligning
};

const char* stageDisplayName(MissionStage st);
const char* stageCodeStr(MissionStage st);

// =============================================================================
// 1. SMART ROOM COVERAGE + ONE-BY-ONE PAPER COLLECTION MISSION CONTROLLER
// =============================================================================
class RoomCoverageMission
{
public:
    RoomCoverageMission();

    void resetAll(Vec2 homeBase = {0.0, 0.0});

    // Mode switches from Dashboard / API
    void startCleanRoomMission();
    void startVisualPickTest();
    void stopImmediate();
    void commandGoToPoint(Vec2 targetWorldMm);
    void commandReturnToBase();
    void setManualDrive(DriveCmd cmd);

    // Friend's Camera Integration API hooks
    int             reportPaperRelative(Pose2D robotPose, double forwardMm, double leftMm, double confidence = 0.9);
    int             reportPaperWorld(Vec2 worldMm, double confidence = 0.95);
    // captureSec: camera capture time on the mission clock; < 0 means unknown, the
    // receive time (nowSec) is used instead.
    void            reportLiveCameraPaper(double xCm, double yCm, double confidence, double nowSec,
                                          double captureSec = -1.0);
    LiveCameraPaper liveCameraPaper(double nowSec) const;
    // Rear clearance from the chassis edge (Brain LiDAR back sector, or the simulator).
    // Decides whether the robot may back up before the grasp check (T-P16).
    void            reportRearClearanceMm(double clearanceMm, double nowSec);

    // Friend's 4-DOF Robotic Arm Integration API hooks
    ArmTaskInfo currentArmTask() const { return activeArmTask_; }
    bool        completeArmTask(uint32_t taskId, bool success);
    // Drops a pick task whose distance is outside the pick range and returns to visual
    // alignment (re-approach). Not counted as a failed attempt.
    bool rejectArmTask(uint32_t taskId, const std::string& reason);

    // Main 20-40Hz update tick
    struct MissionStep
    {
        MissionStage        stage = MissionStage::IDLE;
        DriveCmd            drive{};
        bool                mappedTurnBlocked = false;
        std::vector<Vec2>   plannedPath;
        std::optional<Vec2> activeGoal;
        double              coveragePercent = 0.0;
    };

    MissionStep update(const FastSlam2D& slam, HolonomicNavigator& nav, Pose2D pose, const MotionTuning& tuning,
                       double nowSec);

    // Accessors & runtime tuning
    MissionStage stage() const { return stage_; }
    Vec2         homeBase() const { return homeBase_; }
    void         setHomeBase(Vec2 b) { homeBase_ = b; }

    CameraFovConfig&       cameraConfig() { return camCfg_; }
    const CameraFovConfig& cameraConfig() const { return camCfg_; }

    void setAutoSimulateArm(bool enabled) { autoSimArm_ = enabled; }
    bool autoSimulateArm() const { return autoSimArm_; }

    void   setArmStandOffMm(double mm) { armStandOffMm_ = std::clamp(mm, 150.0, 400.0); }
    double armStandOffMm() const { return armStandOffMm_; }

    // Returns false (and changes nothing) when cm is outside [PICK_MIN_CM, PICK_MAX_CM].
    bool setVisualPickDistCm(double cm)
    {
        if (!RobotConstants::isPickDistanceInRange(static_cast<float>(cm))) return false;
        visualPickDistCm_ = cm;
        // Keep SLAM stand-off synced (distance is measured from the front US sensor)
        armStandOffMm_ = std::clamp((visualPickDistCm_ + RobotConstants::US_OFFSET_FROM_CENTER_CM) * 10.0, 150.0, 400.0);
        return true;
    }
    double             visualPickDistCm() const { return visualPickDistCm_; }
    VisualAlignConfig&       visualAlignConfig() { return alignCfg_; }
    const VisualAlignConfig& visualAlignConfig() const { return alignCfg_; }
    int                      visualAlignStepCount() const { return alignStepCount_; }
    const std::string& visualPickStatus() const { return visualPickStatus_; }

    int                           collectedCount() const { return collectedCount_; }
    double                        coveragePercent() const { return coveragePct_; }
    const std::vector<PaperItem>& papers() const { return papers_; }
    bool                          isCellInspected(GridCell c) const;

private:
    MissionStep planStep(const FastSlam2D& slam, HolonomicNavigator& nav, Pose2D pose, const MotionTuning& tuning,
                         double nowSec);
    void        markCameraFrustumInspected(const FastSlam2D& slam, Pose2D pose);
    std::optional<Pose2D> chooseBestSearchGoal(const FastSlam2D& slam, const HolonomicNavigator& nav, Pose2D pose,
                                               float safetyRadiusMm);
    std::optional<Pose2D> computePaperApproachPose(const FastSlam2D& slam, const HolonomicNavigator& nav,
                                                   Pose2D robotPose, Vec2 paperPos, float safetyRadiusMm) const;
    DriveCmd              computeVisualAlignStep(const MotionTuning& tuning, double nowSec, bool& outReadyToPick,
                                                 double& outLockedDistCm);
    void                  resetVisualAlign();
    void                  failActivePaper(const char* status);
    DriveCmd              verifyGrasp(Pose2D pose, const MotionTuning& tuning, double nowSec);
    void                  acceptGrasp();
    void                  startArmRelease(double nowSec);
    void                  finishArmRelease(bool success);
    void                  startLookAround(double yawRad);
    DriveCmd              computeLookAroundStep(Pose2D pose, double nowSec);
    bool medianDetectionSince(double sinceSec, double& outXCm, double& outYCm, int& outCount) const;

    MissionStage    stage_ = MissionStage::IDLE;
    Vec2            homeBase_{0.0, 0.0};
    CameraFovConfig camCfg_{};
    double          armStandOffMm_    = RobotConstants::PICK_STAND_OFF_MM; // Robot center to paper grab point (mm)
    double          visualPickDistCm_ = RobotConstants::PICK_TARGET_CM; // Visual-servo pickup distance from front US sensor (cm)
    double          baseDropRadiusMm_ = 290.0; // Papers inside base zone are ignored by camera
    bool            autoSimArm_ = true; // Default ON so missions can be tested without the arm; uncheck when the real arm is connected
    bool            standaloneVisualPick_ = false;
    LiveCameraPaper liveCam_{};

    // Stop-and-look alignment state
    enum class AlignPhase : uint8_t
    {
        LOOK, // stopped, collecting detections
        MOVE  // executing one short motion step
    };
    VisualAlignConfig               alignCfg_{};
    std::deque<LiveCameraDetection> liveDetections_;
    AlignPhase                      alignPhase_      = AlignPhase::LOOK;
    double                          alignStopSec_    = -1.0; // when the robot last stopped; < 0: not stopped yet
    double                          alignMoveEndSec_ = 0.0;
    DriveCmd                        alignMoveCmd_{};
    int                             alignStepCount_ = 0;
    enum class AlignAxis : uint8_t
    {
        NONE,
        Y, // turn or strafe
        X  // drive
    };
    AlignAxis lastStepAxis_  = AlignAxis::NONE;
    double    lastStepErrCm_ = 0.0;
    double    yGainScale_    = 1.0;
    double    xGainScale_    = 1.0;

    // Grasp verification state (K3, T-P16 backoff)
    enum class GraspCheckPhase : uint8_t
    {
        START,    // decide whether to back up
        BACKING,  // reversing at the minimum drive PWM
        SETTLING, // stopped, waiting for the chassis to settle
        CHECKING  // collecting detections
    };
    GraspCheckPhase graspCheckPhase_       = GraspCheckPhase::START;
    double          graspPhaseEndSec_      = 0.0;
    Pose2D          graspBackoffStartPose_{};
    double          graspBackoffDoneCm_    = 0.0; // distance actually backed up (odometry)
    double          rearClearanceMm_       = 0.0;
    double          rearClearanceAtSec_    = -100.0;
    double graspVerifyStartSec_ = -1.0;
    double lockedPickXCm_       = 0.0;
    double lockedPickYCm_       = 0.0;
    bool   graspRetryUsed_      = false; // one re-alignment per paper after a failed grasp

    // Look-around state (K2)
    bool   lookAroundActive_  = false;
    int    lookAroundIndex_   = 0;
    double lookAroundBaseYaw_ = 0.0;
    double lookAroundStopSec_ = -1.0; // when the robot stopped at the current heading; < 0: turning
    std::string     visualPickStatus_ = "Idle";

    std::vector<uint8_t> inspected_;
    double               coveragePct_ = 0.0;

    std::vector<PaperItem> papers_;
    int                    nextPaperId_    = 1;
    int                    activePaperIdx_ = -1;
    int                    collectedCount_ = 0;

    std::optional<Pose2D> currentSearchTarget_;
    double                searchTargetPickedAtSec_ = 0.0;

    Vec2     clickGoal_{};
    DriveCmd manualCmd_{};

    ArmTaskInfo activeArmTask_{};
    uint32_t    nextArmTaskId_       = 1;
    double      armActionStartedSec_ = 0.0;
};

// =============================================================================
// 2. BUILT-IN 60HZ FURNISHED ROOM + LIDAR + MECANUM + CAMERA SIMULATOR
// =============================================================================
class VirtualRoomSimulator
{
public:
    struct BoxObstacle
    {
        double minX, minY, maxX, maxY;
    };

    VirtualRoomSimulator();

    void resetScenario();
    void addVirtualPaper(Vec2 pos);
    void   clearPapers() { simFloorPapers_.clear(); }
    size_t paperCount() const { return simFloorPapers_.size(); }

    // Advances physics by dtSec; produces synthetic 360-deg LiDAR scan at 10Hz
    bool step(DriveCmd cmd, double dtSec, int16_t outWheelRpm[4], uint16_t outUsMm[3],
              std::vector<RawLidarSample>& outScanIfReady);

    // Checks if any uncollected simulated paper is currently inside unobstructed Camera FoV
    struct SimCameraSighting
    {
        double forwardMm;
        double leftMm;
    };
    std::vector<SimCameraSighting> detectVisiblePapers(const CameraFovConfig& fov) const;

    // Live camera model for visual alignment: the nearest visible paper in the camera
    // frame (cm from the front US sensor, y +right), captured at kCameraFps and delivered
    // latencySec after capture, like the YOLO pipeline does.
    struct SimLiveDetection
    {
        double captureSec;
        double xCm;
        double yCm;
    };
    static constexpr double kCameraFps = 16.0;
    void                    setCameraLatencySec(double latencySec) { cameraLatencySec_ = latencySec; }
    // Call once per control tick; returns the detections whose delivery time has come.
    std::vector<SimLiveDetection> pollLiveCamera(double nowSec, const CameraFovConfig& fov);

    // Removes simulated paper near grab point when PICK_UP completes
    void notifyPickupAt(Vec2 grabWorldPos);

    Pose2D                          truePose() const { return pose_; }
    // Smallest LiDAR-visible distance straight behind the rear chassis edge (mm), like the
    // Brain's back sector clearance.
    double                          rearClearanceMm() const;
    const std::vector<BoxObstacle>& obstacles() const { return boxes_; }
    const std::vector<BoxObstacle>& lowObstacles() const { return lowBoxes_; }

private:
    static double castRayListMm(const std::vector<BoxObstacle>& list, Vec2 origin, double worldAngleRad,
                                double maxRangeMm);
    double        castLidarRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const;
    double        castUltrasonicRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const;

    Pose2D pose_{0.0, 0.0, 0.0};
    double vxMmS_        = 0.0;
    double vyMmS_        = 0.0;
    double omegaRadS_    = 0.0;
    double scanTimerSec_ = 0.0;

    std::vector<BoxObstacle> boxes_;
    std::vector<BoxObstacle> lowBoxes_; // Low obstacles invisible to LiDAR, seen only by Ultrasonics
    std::vector<Vec2>        simFloorPapers_;

    double                        cameraLatencySec_      = 0.2;
    double                        nextCameraCaptureSec_  = 0.0;
    std::vector<SimLiveDetection> pendingLiveDetections_;
};

} // namespace rc
