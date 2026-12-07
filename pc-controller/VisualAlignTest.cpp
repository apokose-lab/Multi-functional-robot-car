#include "RoomMissionAndSim.h"

#include <cmath>
#include <iomanip>
#include <iostream>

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
    Vec2        paperMm; // world position; the robot starts at (0, 0) facing +x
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
                            std::abs(yCm) <= cfg.yTolCm + 0.5 && turnReversals <= 1 && driveReversals <= 1;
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
} // namespace

// Stop-and-look visual alignment against the simulator with a 200 ms detection delay.
int runVisualAlignTest()
{
    const Scenario scenarios[] = {
        {"far, paper right", {380.0, -60.0}},
        {"near target, paper left", {330.0, 90.0}},
        {"too close, slightly left", {240.0, 40.0}},
        {"far, paper well right", {420.0, -120.0}},
    };
    bool ok = true;
    for (const auto& sc : scenarios) ok &= runScenario(sc);
    std::cout << (ok ? "[ALIGN-TEST] PASS\n" : "[ALIGN-TEST] FAIL\n");
    return ok ? 0 : 1;
}
} // namespace rc
