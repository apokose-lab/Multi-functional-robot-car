#include "RoomMissionAndSim.h"
#if __has_include("ObstacleAvoidance.h")
#include "ObstacleAvoidance.h"
#elif __has_include("../lib/LIDAR-C1/ObstacleAvoidance.h")
#include "../lib/LIDAR-C1/ObstacleAvoidance.h"
#else
#include "../firmware/lib/LIDAR-C1/ObstacleAvoidance.h"
#endif

#include <cmath>
#include <iostream>

namespace rc
{
// Deterministic replay of a 300 mm glass passage around a 200 mm wide chassis.
int runGlassPassageTest()
{
    FastSlam2D slam;
    std::vector<RawLidarSample> distantWalls;
    for (int angle = 0; angle < 360; angle += 5) distantWalls.push_back({double(angle), 3000});
    slam.processScan(distantWalls);
    const uint16_t glassModerate[3]{2000, 260, 260};
    const uint16_t glassTight[3]{2000, 50, 50};
    const uint16_t openNoReturn[3]{2000, 2000, 2000};
    const GridCell leftModerate = FastSlam2D::worldToCell({0, 360});
    const GridCell leftTight    = FastSlam2D::worldToCell({0, 150});
    auto check = [](bool result, const char* name) {
        std::cout << (result ? "[PASS] " : "[FAIL] ") << name << "\n";
        return result;
    };
    bool ok = check(!slam.sonarBlocksTurn({}), "Empty space allows yaw");
    slam.integrateUltrasonicObstacles({}, glassModerate);
    ok &= check(!slam.isUltrasonicObstacle(leftModerate),
                "A single moderate echo (>220mm) does not create a mapped obstacle");
    slam.integrateUltrasonicObstacles({}, glassTight);
    for (int frame = 0; frame < 20; ++frame)
        slam.integrateUltrasonicObstacles({}, openNoReturn);
    slam.processScan(distantWalls);
    ok &= check(slam.isUltrasonicObstacle(leftTight) && slam.sonarBlocksTurn({}),
                "Glass survives 2000mm open no-return frames and LiDAR rays shooting through it");

    DirectionalClearances gap;
    gap.leftMm = gap.rightMm = 50;
    gap.spinMm = sonarSpinGap(2000, 50, 50, 250, 200);
    ok &= check(evaluateDirectionalSafety(0, 0, 80, gap) == SAFETY_BLOCK_SPIN &&
                evaluateDirectionalSafety(75, 0, -80, gap, true) == SAFETY_CLEAR,
                "Pure in-place turn respects corner sweep while moving steering stays unlocked");
    ok &= check(evaluateDirectionalSafety(75, 0, 0, gap) == SAFETY_CLEAR,
                "Straight, clear escape through the passage remains available");

    // Normal room corridor clearances (Front > 55mm, Side > 80mm -> spinMm > 20mm) must allow spinning
    DirectionalClearances roomGap;
    roomGap.frontMm = 1000;
    roomGap.leftMm = 1070;
    roomGap.rightMm = 640;
    roomGap.spinMm = sonarSpinGap(1000, 1070, 640, 250, 200);
    ok &= check(evaluateDirectionalSafety(0, 0, 95, roomGap) == SAFETY_CLEAR,
                "Open room corridor never falsely triggers SAFETY_BLOCK_SPIN");

    RoomCoverageMission mission;
    HolonomicNavigator nav;
    mission.setManualDrive({70, 0, 60});
    const auto guarded = mission.update(slam, nav, {}, {}, 1.0);
    ok &= check(guarded.drive.vx == 70 && guarded.drive.omega == 60,
                "PC manual drive preserves yaw alongside glass (ESP32 guard protects pure close spin)");

    const uint16_t measuredFarSide[3]{2000, 1100, 1100};
    slam.integrateUltrasonicObstacles({}, measuredFarSide);
    ok &= check(slam.isUltrasonicObstacle(leftTight), "One farther echo cannot release a near glass hit");
    for (int ping = 0; ping < 12; ++ping) slam.integrateUltrasonicObstacles({}, measuredFarSide);
    ok &= check(!slam.isUltrasonicObstacle(leftTight), "Measured farther echoes retire old glass cells");

    FastSlam2D aisle;
    distantWalls.clear();
    for (int q = 0; q < 1440; ++q) distantWalls.push_back({q * 0.25, 3000});
    aisle.processScan(distantWalls);
    const uint16_t panel[3]{250, 2000, 2000}; // Front panel at x = 375mm
    for (int y = -450; y <= -50; y += 50)
        for (int ping = 0; ping < 2; ++ping)
            aisle.integrateUltrasonicObstacles({0, double(y), 0}, panel);
    const uint16_t oppositeWall[3]{2000, 450, 2000}; // Side wall at y = 1000mm
    for (int x = -300; x <= 1000; x += 50)
        for (int ping = 0; ping < 2; ++ping)
            aisle.integrateUltrasonicObstacles({double(x), 450, 0}, oppositeWall);

    const auto nearGuard = FastSlam2D::worldToCell({325, 50});
    ok &= check(aisle.cellState(nearGuard) == '.', "Corner-bridging 3-cell strip does not bleed forward toward robot");
    const Vec2 goal{850, 250};
    auto step = nav.computeControl(aisle, {}, goal, 0.0, {});
    ok &= check(step.hasPath && (step.cmd.vx != 0 || step.cmd.vy != 0 || step.cmd.omega != 0),
                "Glass panel passage finds an active avoidance maneuver");

    // Closed-loop 40 Hz replay around the mapped ultrasonic glass panel without chassis collision
    Pose2D replay{};
    bool arrived = false, withinGap = true;
    for (int tick = 0; tick < 1200 && !arrived && withinGap; ++tick)
    {
        const auto next = nav.computeControl(aisle, replay, goal, 0.0, {});
        arrived = next.arrived;
        const double cy = std::cos(replay.yaw), sy = std::sin(replay.yaw);
        constexpr double travel = 0.025 * 364.4 / 255.0;
        replay.x += travel * (cy * next.cmd.vx - sy * next.cmd.vy);
        replay.y += travel * (sy * next.cmd.vx + cy * next.cmd.vy);
        replay.yaw = wrapAngle(replay.yaw + travel * next.cmd.omega / 160.0);
        auto touches = [&](double x, double y) {
            const double dx = x - replay.x, dy = y - replay.y;
            const double c = std::cos(replay.yaw), s = std::sin(replay.yaw);
            return std::abs(c*dx + s*dy) <= 125 && std::abs(-s*dx + c*dy) <= 100;
        };
        for (int y = -450; y <= -50; y += 5) withinGap &= !touches(375, y);
        for (int x = -300; x <= 1000; x += 5) withinGap &= !touches(x, 1000);
    }
    ok &= check(arrived && withinGap, "Closed-loop replay navigates cleanly around glass panel to goal");

    FastSlam2D parallel;
    parallel.processScan(distantWalls);
    for (int x = -400; x <= 1100; x += 50)
        for (int ping = 0; ping < 2; ++ping)
            parallel.integrateUltrasonicObstacles({double(x), 0, 0}, glassTight);
    step = nav.computeControl(parallel, {}, {800,0}, {}, {});
    ok &= check(step.hasPath && step.cmd.vx > 0 && !step.cmd.omega,
                "Known straight aisle narrower than the turning margin still allows translation");
    for (int ping = 0; ping < 2; ++ping) parallel.integrateUltrasonicObstacles({}, panel);
    step = nav.computeControl(parallel, {}, {800,0}, {}, {});
    ok &= check(!step.cmd.vx, "A front obstruction closes the straight-aisle fallback");

    // 15. Dynamic obstacle (person standing and walking away) clears rapidly across LiDAR & sonar
    FastSlam2D dynRoom;
    std::vector<RawLidarSample> openRoomScan;
    openRoomScan.reserve(360);
    for (int deg = 0; deg < 360; ++deg) openRoomScan.push_back({double(deg), 3000.0});
    dynRoom.processScan(openRoomScan);

    std::vector<RawLidarSample> personScan = openRoomScan;
    for (int deg = 0; deg <= 6; ++deg) personScan[deg].distanceMm = 600.0;
    for (int deg = 354; deg < 360; ++deg) personScan[deg].distanceMm = 600.0;
    const uint16_t personUs[3]{475, 2000, 2000};
    for (int s = 0; s < 8; ++s)
    {
        dynRoom.processScan(personScan);
        dynRoom.integrateUltrasonicObstacles({}, personUs);
    }
    const GridCell personCell = FastSlam2D::worldToCell({600, 0});
    const bool personMapped = (dynRoom.cellState(personCell) == '#');
    for (int s = 0; s < 3; ++s)
    {
        dynRoom.processScan(openRoomScan);
        dynRoom.integrateUltrasonicObstacles({}, openNoReturn);
    }
    const bool dynCleared = (personMapped && dynRoom.cellState(personCell) == '.' && !dynRoom.isUltrasonicObstacle(personCell));
    if (!dynCleared)
    {
        std::cout << "  diag: personMapped=" << personMapped
                  << " ev=" << int(dynRoom.rawEvidence(FastSlam2D::cellIndex(personCell)))
                  << " state='" << dynRoom.cellState(personCell) << "'"
                  << " usObs=" << dynRoom.isUltrasonicObstacle(personCell)
                  << " pose=(" << dynRoom.pose().x << "," << dynRoom.pose().y << "," << dynRoom.pose().yaw << ")\n";
    }
    ok &= check(dynCleared,
                "Dynamic obstacle (departed person) clears within 3 scans across LiDAR & sonar");

    // 16. Isolated 1-ray spike and single-scan glitch do not create phantom walls
    std::vector<RawLidarSample> spikeScan = openRoomScan;
    spikeScan[0].distanceMm = 850.0;
    for (int s = 0; s < 5; ++s) dynRoom.processScan(spikeScan);
    const bool noSpikeWall = (dynRoom.cellState(FastSlam2D::worldToCell({850, 0})) != '#');

    std::vector<RawLidarSample> singleGlitchScan = openRoomScan;
    singleGlitchScan[90].distanceMm = 1100.0;
    singleGlitchScan[91].distanceMm = 1100.0;
    singleGlitchScan[92].distanceMm = 1100.0;
    dynRoom.processScan(singleGlitchScan);
    const GridCell glitchCell = FastSlam2D::worldToCell({0, -1100});
    const bool noSingleScanGhost = (dynRoom.cellState(glitchCell) != '#');
    ok &= check(noSpikeWall && noSingleScanGhost,
                "Isolated 1-ray spike and single-scan glitch create zero phantom walls");

    return ok ? 0 : 1;
}

} // namespace rc
