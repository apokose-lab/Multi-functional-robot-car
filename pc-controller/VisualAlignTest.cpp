#include "RoomMissionAndSim.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>

namespace rc
{
namespace
{
constexpr double kDetectionDelaySec = 0.2; // artificial camera latency (T-P6)
constexpr int    kMaxSteps          = 8;
constexpr double kDt                = 0.025; // 40 Hz control loop
constexpr double kTimeoutSec        = 30.0;

struct Scenario
{
    const char* name;
    Vec2        paperMm;        // world position; the robot starts at (0, 0) facing +x
    double      yTargetCm = 0.0; // arm lateral offset to align to (T-P8), +right
};

int sign(int v) { return (v > 0) - (v < 0); }

// One stop-and-look run. Returns true when the robot locks within kMaxSteps steps,
// the true paper position at the lock is within tolerance and neither the turn nor
// the drive direction reverses more than once (no oscillation).
bool runScenario(const Scenario& sc)
{
    FastSlam2D           slam; // not initialised: the visual pick test runs without SLAM
    HolonomicNavigator   nav;
    RoomCoverageMission  mission;
    VirtualRoomSimulator sim;
    MotionTuning         tuning{};
    sim.clearPapers();
    sim.addVirtualPaper(sc.paperMm);
    sim.setCameraLatencySec(kDetectionDelaySec);
    mission.setAutoSimulateArm(false);
    mission.visualAlignConfig().yTargetCm = sc.yTargetCm;
    mission.startVisualPickTest();

    int      turnReversals  = 0;
    int      driveReversals = 0;
    int      lastTurnSign   = 0;
    int      lastDriveSign  = 0;
    DriveCmd prev{};

    for (double t = 0.0; t < kTimeoutSec; t += kDt)
    {
        for (const auto& det : sim.pollLiveCamera(t, mission.cameraConfig()))
        {
            mission.reportLiveCameraPaper(det.xCm, det.yCm, 0.95, t, det.captureSec);
        }
        const auto step = mission.update(slam, nav, slam.pose(), tuning, t);

        // A new step starts when the command changes from stop to motion.
        const bool moving    = step.drive.vx != 0 || step.drive.vy != 0 || step.drive.omega != 0;
        const bool wasMoving = prev.vx != 0 || prev.vy != 0 || prev.omega != 0;
        if (moving && !wasMoving)
        {
            const int ts = sign(step.drive.omega);
            const int ds = sign(step.drive.vx);
            if (ts != 0 && lastTurnSign != 0 && ts != lastTurnSign) ++turnReversals;
            if (ds != 0 && lastDriveSign != 0 && ds != lastDriveSign) ++driveReversals;
            if (ts != 0) lastTurnSign = ts;
            if (ds != 0) lastDriveSign = ds;
        }
        prev = step.drive;

        if (mission.stage() == MissionStage::WAITING_ARM_PICKUP)
        {
            // True paper position relative to the robot, in the camera frame (cm from the US sensor).
            const Pose2D p      = sim.truePose();
            const double dx     = sc.paperMm.x - p.x;
            const double dy     = sc.paperMm.y - p.y;
            const double fwdMm  = std::cos(p.yaw) * dx + std::sin(p.yaw) * dy;
            const double leftMm = -std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
            const double xCm    = (fwdMm - RobotConstants::US_OFFSET_FROM_CENTER_CM * 10.0) * 0.1;
            const double yCm    = -leftMm * 0.1;
            const auto&  cfg    = mission.visualAlignConfig();
            const int    steps  = mission.visualAlignStepCount();
            const bool   ok = steps <= kMaxSteps && std::abs(xCm - mission.visualPickDistCm()) <= cfg.xTolCm + 0.5 &&
                            std::abs(yCm - sc.yTargetCm) <= cfg.yTolCm + 0.5 && turnReversals <= 1 && driveReversals <= 1;
            std::cout << (ok ? "[PASS] " : "[FAIL] ") << sc.name << ": " << steps << " steps, " << std::fixed
                      << std::setprecision(2) << t << "s, true x=" << xCm << "cm y=" << yCm
                      << "cm, reversals turn=" << turnReversals << " drive=" << driveReversals << "\n";
            return ok;
        }
        int16_t                     rpm[4]{};
        uint16_t                    us[3]{};
        std::vector<RawLidarSample> scan;
        sim.step(step.drive, kDt, rpm, us, scan);
    }
    std::cout << "[FAIL] " << sc.name << ": no lock within " << kTimeoutSec << "s after "
              << mission.visualAlignStepCount() << " steps (" << mission.visualPickStatus() << ")\n";
    return false;
}
struct MissionRun
{
    bool   pickSent       = false;
    bool   lookedAround   = false;
    double minYawDevDeg   = 0.0; // heading range covered while looking around
    double maxYawDevDeg   = 0.0;
    bool   paperCollected = false;
    PaperState finalState = PaperState::PENDING;
};

// Full mission with SLAM: one paper is put into the map at mappedMm; the simulator's
// floor has a paper at trueMm (or none). Runs until the paper is collected or skipped.
MissionRun runMission(Vec2 mappedMm, std::optional<Vec2> trueMm)
{
    FastSlam2D           slam;
    HolonomicNavigator   nav;
    RoomCoverageMission  mission;
    VirtualRoomSimulator sim;
    MotionTuning         tuning{};
    sim.clearPapers();
    if (trueMm) sim.addVirtualPaper(*trueMm);
    sim.setCameraLatencySec(kDetectionDelaySec);
    mission.setAutoSimulateArm(true);
    mission.startCleanRoomMission();

    MissionRun run;
    bool       reported = false;
    double     lookYaw  = 0.0;
    for (double t = 0.0; t < 120.0; t += kDt)
    {
        mission.reportRearClearanceMm(sim.rearClearanceMm(), t);
        const auto step = mission.update(slam, nav, slam.pose(), tuning, t);
        int16_t                     rpm[4]{};
        uint16_t                    us[3]{};
        std::vector<RawLidarSample> scan;
        if (sim.step(step.drive, kDt, rpm, us, scan)) slam.processScan(scan, 0.0);
        slam.integrateWheelOdometry(rpm, kDt);
        if (slam.isInitialized() && !reported)
        {
            mission.reportPaperWorld(mappedMm, 0.95);
            reported = true;
        }
        for (const auto& det : sim.pollLiveCamera(t, mission.cameraConfig()))
        {
            mission.reportLiveCameraPaper(det.xCm, det.yCm, 0.95, t, det.captureSec);
        }

        const bool looking = mission.visualPickStatus().rfind("Looking for paper", 0) == 0;
        if (looking && !run.lookedAround)
        {
            run.lookedAround = true;
            lookYaw          = sim.truePose().yaw;
        }
        if (looking)
        {
            const double dev = wrapAngle(sim.truePose().yaw - lookYaw) * 180.0 / PI;
            run.minYawDevDeg = std::min(run.minYawDevDeg, dev);
            run.maxYawDevDeg = std::max(run.maxYawDevDeg, dev);
        }
        if (mission.stage() == MissionStage::WAITING_ARM_PICKUP)
        {
            run.pickSent    = true;
            const auto task = mission.currentArmTask();
            const Pose2D p  = sim.truePose();
            sim.notifyPickupAt({p.x + std::cos(p.yaw) * task.targetForwardMm - std::sin(p.yaw) * task.targetLeftMm,
                                p.y + std::sin(p.yaw) * task.targetForwardMm + std::cos(p.yaw) * task.targetLeftMm});
        }
        if (reported && !mission.papers().empty())
        {
            run.finalState = mission.papers().front().state;
            if (mission.collectedCount() > 0 || run.finalState == PaperState::SKIPPED) break;
        }
    }
    run.paperCollected = trueMm.has_value() && sim.paperCount() == 0 && run.pickSent;
    return run;
}

bool runLookAroundTests()
{
    bool ok = true;

    // Paper in the map but not on the floor: look around, never pick, skip after the attempts.
    const MissionRun phantom = runMission({800.0, 0.0}, std::nullopt);
    const bool phantomOk = phantom.lookedAround && !phantom.pickSent && phantom.finalState == PaperState::SKIPPED &&
                           phantom.minYawDevDeg <= -20.0 && phantom.maxYawDevDeg >= 20.0;
    std::cout << (phantomOk ? "[PASS] " : "[FAIL] ") << "phantom map paper: looked around "
              << (phantom.lookedAround ? "yes" : "no") << " (" << std::fixed << std::setprecision(1)
              << phantom.minYawDevDeg << ".." << phantom.maxYawDevDeg << " deg), pick sent "
              << (phantom.pickSent ? "yes" : "no") << ", skipped "
              << (phantom.finalState == PaperState::SKIPPED ? "yes" : "no") << "\n";
    ok &= phantomOk;

    // Map position 15 cm off: the camera finds the real paper and the pick removes it.
    const MissionRun offset   = runMission({800.0, 0.0}, Vec2{780.0, 150.0});
    const bool       offsetOk = offset.pickSent && offset.paperCollected;
    std::cout << (offsetOk ? "[PASS] " : "[FAIL] ") << "map position 15 cm off: pick sent "
              << (offset.pickSent ? "yes" : "no") << ", real paper removed "
              << (offset.paperCollected ? "yes" : "no") << ", looked around " << (offset.lookedAround ? "yes" : "no")
              << "\n";
    ok &= offsetOk;
    return ok;
}
// Standalone visual pick with grasp verification (K3) and the backoff before it (T-P16).
// The simulated grasp fails for the first failedGrasps pick attempts (the paper stays on
// the floor). The simulated room has a wall 95 mm behind the start position, so a near
// paper leaves too little rear clearance to back up and a far one leaves enough.
bool runGraspScenario(const char* name, Vec2 paper, int failedGrasps, int expectPicks, int expectCollected,
                      bool expectBackoff)
{
    FastSlam2D           slam;
    HolonomicNavigator   nav;
    RoomCoverageMission  mission;
    VirtualRoomSimulator sim;
    MotionTuning         tuning{};
    sim.clearPapers();
    sim.addVirtualPaper(paper);
    sim.setCameraLatencySec(kDetectionDelaySec);
    mission.setAutoSimulateArm(true);
    mission.startVisualPickTest();

    int    picks       = 0;
    bool   wasPicking  = false;
    bool   sawRelease  = false;
    bool   verifying   = false;
    Pose2D verifyStart{};
    double maxBackMm   = 0.0;
    for (double t = 0.0; t < 60.0 && mission.stage() != MissionStage::IDLE; t += kDt)
    {
        for (const auto& det : sim.pollLiveCamera(t, mission.cameraConfig()))
        {
            mission.reportLiveCameraPaper(det.xCm, det.yCm, 0.95, t, det.captureSec);
        }
        mission.reportRearClearanceMm(sim.rearClearanceMm(), t);
        const auto step    = mission.update(slam, nav, slam.pose(), tuning, t);
        const bool picking = mission.stage() == MissionStage::WAITING_ARM_PICKUP;
        const bool nowVerifying = mission.stage() == MissionStage::VERIFYING_PICK;
        if (nowVerifying && !verifying) verifyStart = sim.truePose();
        if (nowVerifying)
        {
            const Pose2D p = sim.truePose();
            maxBackMm      = std::max(maxBackMm, -((p.x - verifyStart.x) * std::cos(verifyStart.yaw) +
                                                   (p.y - verifyStart.y) * std::sin(verifyStart.yaw)));
        }
        verifying = nowVerifying;
        if (picking && !wasPicking) ++picks;
        wasPicking = picking;
        sawRelease |= mission.stage() == MissionStage::WAITING_ARM_RELEASE;
        if (picking && picks > failedGrasps)
        {
            const auto   task = mission.currentArmTask();
            const Pose2D p    = sim.truePose();
            sim.notifyPickupAt({p.x + std::cos(p.yaw) * task.targetForwardMm,
                                p.y + std::sin(p.yaw) * task.targetForwardMm});
        }
        int16_t                     rpm[4]{};
        uint16_t                    us[3]{};
        std::vector<RawLidarSample> scan;
        if (sim.step(step.drive, kDt, rpm, us, scan)) slam.processScan(scan, 0.0);
        slam.integrateWheelOdometry(rpm, kDt);
    }
    // Backed up: about GRASP_BACKOFF_CM (open loop at the minimum PWM, so within 3 cm).
    const bool backoffOk = expectBackoff ? std::abs(maxBackMm - GRASP_BACKOFF_CM * 10.0) <= 30.0 : maxBackMm < 5.0;
    const bool ok        = mission.stage() == MissionStage::IDLE && picks == expectPicks &&
                    mission.collectedCount() == expectCollected && sawRelease == (failedGrasps > 0) && backoffOk;
    std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << ": picks=" << picks << " collected="
              << mission.collectedCount() << " released=" << (sawRelease ? "yes" : "no") << " backed up "
              << std::fixed << std::setprecision(1) << maxBackMm / 10.0 << " cm ("
              << mission.visualPickStatus() << ")\n";
    return ok;
}
// K5: detections closer than PAPER_MERGE_RADIUS_MM merge, farther ones are separate papers.
bool runMergeRadiusTest()
{
    RoomCoverageMission mission;
    mission.resetAll({0.0, 0.0});
    const int a = mission.reportPaperWorld({2000.0, 1000.0});
    const int b = mission.reportPaperWorld({2080.0, 1000.0}); // 80 mm: same paper
    const int c = mission.reportPaperWorld({2000.0, 1150.0}); // 150 mm: a second paper
    const bool ok = a == b && a != c && mission.papers().size() == 2;
    std::cout << (ok ? "[PASS] " : "[FAIL] ") << "paper merge radius " << PAPER_MERGE_RADIUS_MM
              << " mm: papers=" << mission.papers().size() << "\n";
    return ok;
}
} // namespace

// Stop-and-look visual alignment against the simulator with a 200 ms detection delay,
// and the K2 rule (no pick without a camera sighting) in a full mission.
int runVisualAlignTest()
{
    const Scenario scenarios[] = {
        {"far, paper right", {380.0, -60.0}},
        {"near target, paper left", {330.0, 90.0}},
        {"too close, slightly left", {240.0, 40.0}},
        {"far, paper well right", {420.0, -120.0}},
        {"arm 4 cm right of centre", {380.0, 20.0}, 4.0},
        {"arm 4 cm left of centre", {380.0, -20.0}, -4.0},
    };
    bool ok = true;
    for (const auto& sc : scenarios) ok &= runScenario(sc);
    ok &= runLookAroundTests();
    const Vec2 nearPaper{380.0, -60.0}; // ~21 cm rear clearance at the pick: no backoff
    const Vec2 farPaper{550.0, -60.0};  // ~38 cm rear clearance: backs up GRASP_BACKOFF_CM
    ok &= runGraspScenario("grasp OK", farPaper, 0, 1, 1, true);
    ok &= runGraspScenario("grasp fails once, re-align, OK", farPaper, 1, 2, 1, true);
    ok &= runGraspScenario("grasp fails twice, give up", farPaper, 2, 2, 0, true);
    ok &= runGraspScenario("rear wall: no backoff, grasp fails once", nearPaper, 1, 2, 1, false);
    ok &= runMergeRadiusTest();
    std::cout << (ok ? "[ALIGN-TEST] PASS\n" : "[ALIGN-TEST] FAIL\n");
    return ok ? 0 : 1;
}
} // namespace rc
