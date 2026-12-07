#include "CoreSlamNav.h"
#include "RoomMissionAndSim.h"
#include "UdpAndWebServer.h"
#include "DashboardHtml.h"
namespace rc
{
int runGlassPassageTest();
int runVisualAlignTest();
}

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace rc;

namespace
{

struct SystemRuntime
{
    std::mutex mtx;
    bool       simMode        = true; // Starts in the built-in room simulator so the dashboard works without hardware
    uint8_t    pidMode        = 0; // 0 = Smooth Open-Loop PWM (prevents battery brownout when encoders are unplugged)
    double     lidarOffsetDeg = 0.0;

    FastSlam2D           slam;
    HolonomicNavigator   navigator;
    RoomCoverageMission  mission;
    VirtualRoomSimulator simulator;
    MotionTuning         tuning{};

    std::vector<Vec2> latestScanWorld;
    std::vector<Vec2> activePath;
    DriveCmd          latestCmd{};
    bool              mappedTurnBlocked = false;

    EspLiveStatus simTelemetry{};
    double        lastLocatedSec = -1.0;
    double        currentTimeSec = 0.0;

    // Hardware arm UDP handshake tracking (real robot mode)
    uint32_t hwArmTaskId       = 0;
    bool     hwArmSawBusy      = false;
    double   hwArmSentAtSec    = -100.0;
    double   hwArmLastRetrySec = -100.0;

    // Vision latency (T-P7), from capture_ms / sent_ms in the vision POST (PC epoch ms).
    double visionCaptureLatencyMs = -1.0; // camera capture -> PC receive, last detection
    double visionSendLatencyMs    = -1.0; // Python POST -> PC receive, last detection
};

// Detections whose capture time is more than this far from now are treated as having
// no usable timestamp (clock offset not measured, or clocks not comparable).
constexpr double MAX_PLAUSIBLE_VISION_LATENCY_MS = 5000.0;

double wallClockMs()
{
    return std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string encodeMapRle(const FastSlam2D& slam, const RoomCoverageMission& mission, int& outC0, int& outR0, int& outW,
                         int& outH)
{
    int minC, minR, maxC, maxR;
    slam.observedBounds(minC, minR, maxC, maxR);
    outC0        = std::max(0, minC - 2);
    outR0        = std::max(0, minR - 2);
    const int c1 = std::min(FastSlam2D::GRID_SIZE - 1, maxC + 2);
    const int r1 = std::min(FastSlam2D::GRID_SIZE - 1, maxR + 2);
    outW         = std::max(1, c1 - outC0 + 1);
    outH         = std::max(1, r1 - outR0 + 1);

    std::string rle;
    rle.reserve(4096);
    char curChar = 0;
    int  runLen  = 0;

    auto flushRun = [&]()
    {
        if (runLen <= 0) return;
        rle.push_back(curChar);
        if (runLen > 1) rle += std::to_string(runLen);
    };

    for (int r = outR0; r <= r1; ++r)
    {
        for (int c = outC0; c <= c1; ++c)
        {
            const GridCell cell{c, r};
            char           st = slam.cellState(cell);
            if (st == '#' && slam.isUltrasonicObstacle(cell))
            {
                st = 'U'; // Low obstacle detected by HC-SR04 ultrasonics (invisible to LiDAR)
            }
            else if (st == '.' && mission.isCellInspected(cell))
            {
                st = ','; // Free and camera-inspected
            }
            if (runLen == 0)
            {
                curChar = st;
                runLen  = 1;
            }
            else if (st == curChar)
            {
                ++runLen;
            }
            else
            {
                flushRun();
                curChar = st;
                runLen  = 1;
            }
        }
    }
    flushRun();
    return rle;
}

int runHeadlessSelfTest()
{
    std::cout
        << "[SELF-TEST] Running full Room SLAM + Rear-Wall Escape + Low-Obstacle Ultrasonic Fusion + Paper Pickup..."
        << std::endl;
    FastSlam2D           slam;
    HolonomicNavigator   nav;
    RoomCoverageMission  mission;
    VirtualRoomSimulator sim;
    MotionTuning         tuning{};
    tuning.cruiseSpeedPwm = 195;
    tuning.maxTurnPwm     = 165;

    mission.setAutoSimulateArm(true);
    mission.startCleanRoomMission();

    constexpr double dt              = 0.025; // 40 Hz control loop
    bool             escapedRearWall = false;
    int              maxSteps        = 12000; // Up to 300 simulated seconds

    for (int step = 0; step < maxSteps; ++step)
    {
        if (step > 0 && step % 2000 == 0)
        {
            std::cout << "  [step " << step << "] stage=" << stageCodeStr(mission.stage()) << " cov=" << std::fixed
                      << std::setprecision(1) << mission.coveragePercent() << "% papers=" << mission.collectedCount()
                      << " pose=(" << std::lround(slam.pose().x) << "," << std::lround(slam.pose().y) << ")"
                      << std::endl;
        }
        const double                nowSec = step * dt;
        int16_t                     rpm[4]{};
        uint16_t                    us[3]{};
        std::vector<RawLidarSample> scan;

        mission.reportRearClearanceMm(sim.rearClearanceMm(), nowSec);
        const auto mStep   = mission.update(slam, nav, slam.pose(), tuning, nowSec);
        const bool gotScan = sim.step(mStep.drive, dt, rpm, us, scan);
        slam.integrateWheelOdometry(rpm, dt);
        slam.integrateUltrasonicObstacles(slam.pose(), us);

        if (gotScan)
        {
            slam.processScan(scan, 0.0);
            const bool spinningFast = std::abs(mStep.drive.omega) > SPINNING_FAST_OMEGA;
            const auto visible      = spinningFast ? std::vector<VirtualRoomSimulator::SimCameraSighting>{}
                                                   : sim.detectVisiblePapers(mission.cameraConfig());
            for (const auto& v : visible)
            {
                mission.reportPaperRelative(slam.pose(), v.forwardMm, v.leftMm, 0.95);
            }
        }
        for (const auto& det : sim.pollLiveCamera(nowSec, mission.cameraConfig()))
        {
            mission.reportLiveCameraPaper(det.xCm, det.yCm, 0.95, nowSec);
        }

        if (mission.stage() == MissionStage::WAITING_ARM_PICKUP)
        {
            const auto   task = mission.currentArmTask();
            const Pose2D p    = sim.truePose();
            const Vec2   grabWorld{p.x + std::cos(p.yaw) * task.targetForwardMm - std::sin(p.yaw) * task.targetLeftMm,
                                 p.y + std::sin(p.yaw) * task.targetForwardMm + std::cos(p.yaw) * task.targetLeftMm};
            sim.notifyPickupAt(grabWorld);
        }

        if (sim.truePose().x > 300.0)
        {
            escapedRearWall = true;
        }

        if (mission.stage() == MissionStage::MISSION_COMPLETE)
        {
            std::cout << "[SELF-TEST] PASS in " << std::fixed << std::setprecision(1) << nowSec
                      << "s! Escaped rear wall=" << (escapedRearWall ? "YES" : "NO")
                      << ", Coverage=" << mission.coveragePercent() << "%"
                      << ", Papers collected=" << mission.collectedCount() << "\n";
            return (escapedRearWall && mission.collectedCount() >= 4) ? 0 : 1;
        }
    }

    std::cerr << "[SELF-TEST] Timed out at stage=" << stageCodeStr(mission.stage())
              << " coverage=" << mission.coveragePercent() << "% collected=" << mission.collectedCount() << "\n";
    return 1;
}

// Dashboard and REST API routes. Called on the HTTP server's worker threads.
std::string handleHttpRequest(SystemRuntime& rt, EspUdpClient& udp, const std::string& method, const std::string& path,
                              const std::string& body, std::string& contentType, int& status)
{
    if (method == "GET" && (path == "/" || path == "/index.html"))
    {
        contentType = "text/html; charset=utf-8";
        return DASHBOARD_HTML;
    }

    if (method == "GET" && path == "/api/state")
    {
        std::lock_guard<std::mutex> lk(rt.mtx);
        const Pose2D                p   = rt.slam.pose();
        const EspLiveStatus         esp = rt.simMode ? rt.simTelemetry : udp.status();
        int                         c0 = 0, r0 = 0, w = 1, h = 1;
        const std::string           rle = encodeMapRle(rt.slam, rt.mission, c0, r0, w, h);

        std::ostringstream js;
        js << std::fixed << std::setprecision(2);
        js << "{\"simMode\":" << (rt.simMode ? "true" : "false") << ",\"stage\":\"" << stageCodeStr(rt.mission.stage())
           << "\""
           << ",\"stageText\":\"" << stageDisplayName(rt.mission.stage()) << "\""
           << ",\"coverage\":" << rt.mission.coveragePercent() << ",\"collected\":" << rt.mission.collectedCount()
           << ",\"pose\":{\"x\":" << p.x << ",\"y\":" << p.y << ",\"yaw\":" << p.yaw << "}"
           << ",\"base\":[" << rt.mission.homeBase().x << "," << rt.mission.homeBase().y << "]"
           << ",\"cam\":{\"minMm\":" << rt.mission.cameraConfig().minDistMm
           << ",\"maxMm\":" << rt.mission.cameraConfig().maxDistMm << ",\"fovDeg\":" << rt.mission.cameraConfig().fovDeg
           << "}"
           << ",\"esp\":{\"connected\":" << (esp.connected ? "true" : "false") << ",\"ip\":\"" << esp.peerIp
           << "\",\"rttMs\":" << esp.rttMs << ",\"lidarHz\":" << esp.lidarHz
           << ",\"safety\":" << static_cast<int>(esp.safetyFlags)
           << ",\"mappedTurnBlocked\":" << (rt.mappedTurnBlocked ? "true" : "false") << ",\"rpm\":[" << esp.rpm[0]
           << "," << esp.rpm[1] << "," << esp.rpm[2] << "," << esp.rpm[3] << "]"
           << ",\"pwm\":[" << esp.pwm[0] << "," << esp.pwm[1] << "," << esp.pwm[2] << "," << esp.pwm[3] << "]"
           << ",\"sign\":[" << static_cast<int>(esp.sign[0]) << "," << static_cast<int>(esp.sign[1]) << ","
           << static_cast<int>(esp.sign[2]) << "," << static_cast<int>(esp.sign[3]) << "]"
           << ",\"us\":[" << esp.usMm[0] << "," << esp.usMm[1] << "," << esp.usMm[2] << "]"
           << ",\"armStatus\":" << static_cast<int>(esp.armStatus) << ",\"sec\":[" << esp.sectorMm[0] << ","
           << esp.sectorMm[1] << "," << esp.sectorMm[2] << "," << esp.sectorMm[3] << "," << esp.sectorMm[4] << "]}"
           << ",\"autoSimArm\":" << (rt.mission.autoSimulateArm() ? "true" : "false")
           << ",\"visualPickDistCm\":" << rt.mission.visualPickDistCm()
           << ",\"pickMinCm\":" << RobotConstants::PICK_MIN_CM << ",\"pickMaxCm\":" << RobotConstants::PICK_MAX_CM
           << ",\"visionCaptureLatencyMs\":" << rt.visionCaptureLatencyMs
           << ",\"visionSendLatencyMs\":" << rt.visionSendLatencyMs
           << ",\"visualPickStatus\":\""
           << rt.mission.visualPickStatus() << "\""
           << ",\"liveCam\":";
        const auto lc = rt.mission.liveCameraPaper(rt.currentTimeSec);
        js << "{\"valid\":" << (lc.valid ? "true" : "false") << ",\"xCm\":" << lc.xCm << ",\"yCm\":" << lc.yCm
           << ",\"conf\":" << lc.confidence << "}"
           << ",\"armTask\":{\"taskId\":" << rt.mission.currentArmTask().taskId
           << ",\"action\":" << static_cast<int>(rt.mission.currentArmTask().action)
           << ",\"paperId\":" << rt.mission.currentArmTask().paperId
           << ",\"forwardMm\":" << rt.mission.currentArmTask().targetForwardMm
           << ",\"leftMm\":" << rt.mission.currentArmTask().targetLeftMm
           << ",\"distFromUsCm\":" << rt.mission.currentArmTask().targetDistFromUsCm << "}"
           << ",\"map\":{\"c0\":" << c0 << ",\"r0\":" << r0 << ",\"w\":" << w << ",\"h\":" << h << ",\"rle\":\"" << rle
           << "\"}";

        js << ",\"scan\":[";
        for (size_t i = 0; i < rt.latestScanWorld.size(); ++i)
        {
            if (i > 0) js << ',';
            js << std::lround(rt.latestScanWorld[i].x) << ',' << std::lround(rt.latestScanWorld[i].y);
        }
        js << "],\"path\":[";
        for (size_t i = 0; i < rt.activePath.size(); ++i)
        {
            if (i > 0) js << ',';
            js << std::lround(rt.activePath[i].x) << ',' << std::lround(rt.activePath[i].y);
        }
        js << "],\"papers\":[";
        const auto& papers = rt.mission.papers();
        for (size_t i = 0; i < papers.size(); ++i)
        {
            if (i > 0) js << ',';
            js << "{\"id\":" << papers[i].id << ",\"x\":" << std::lround(papers[i].pos.x)
               << ",\"y\":" << std::lround(papers[i].pos.y) << ",\"st\":" << static_cast<int>(papers[i].state) << "}";
        }
        js << "]}";
        return js.str();
    }

    // =====================================================================
    // FRIEND'S CAMERA API: POST /api/vision/paper
    // Accepts {"forward_mm": 500, "left_mm": -40, "confidence": 0.9}
    //      OR {"map_x_mm": 1200, "map_y_mm": 300, "confidence": 0.9}
    // =====================================================================
    if (method == "POST" && path == "/api/vision/paper")
    {
        std::lock_guard<std::mutex> lk(rt.mtx);
        const double                conf      = jsonNumber(body, "confidence").value_or(0.9);
        int                         id        = -1;
        const auto                  fwd       = jsonNumber(body, "forward_mm");
        const auto                  left      = jsonNumber(body, "left_mm");
        const auto                  camX      = jsonNumber(body, "cam_x_cm");
        const auto                  camY      = jsonNumber(body, "cam_y_cm");
        const bool                  isNearest = jsonBool(body, "is_nearest").value_or(true);
        const auto                  mx        = jsonNumber(body, "map_x_mm");
        const auto                  my        = jsonNumber(body, "map_y_mm");
        const auto                  captureMs = jsonNumber(body, "capture_ms");
        const auto                  sentMs    = jsonNumber(body, "sent_ms");
        // Outside the calibrated region the floor position is extrapolated: map update only,
        // never visual alignment (T-P10). Clients that do not send the flag count as inside.
        const bool inCalibratedRegion = jsonBool(body, "in_calibrated_region").value_or(true);

        // Capture time on the mission clock. Python and Mission Control run on the same
        // PC, so the epoch-ms timestamps compare directly with this machine's wall clock.
        double captureSec = -1.0; // unknown: the mission uses the receive time
        if (captureMs.has_value())
        {
            const double latencyMs = wallClockMs() - *captureMs;
            if (latencyMs >= 0.0 && latencyMs <= MAX_PLAUSIBLE_VISION_LATENCY_MS)
            {
                captureSec                = rt.currentTimeSec - latencyMs / 1000.0;
                rt.visionCaptureLatencyMs = latencyMs;
            }
        }
        if (sentMs.has_value()) rt.visionSendLatencyMs = wallClockMs() - *sentMs;

        if (isNearest && inCalibratedRegion)
        {
            if (camX.has_value() && camY.has_value())
            {
                rt.mission.reportLiveCameraPaper(*camX, *camY, conf, rt.currentTimeSec, captureSec);
            }
            else if (fwd.has_value() && left.has_value())
            {
                rt.mission.reportLiveCameraPaper((*fwd - RobotConstants::CENTER_TO_FRONT_US_MM) * 0.1, -(*left) * 0.1,
                                                 conf, rt.currentTimeSec, captureSec);
            }
        }

        const bool hasPosition = (fwd.has_value() && left.has_value()) || (mx.has_value() && my.has_value());
        if (hasPosition && std::abs(rt.latestCmd.omega) > SPINNING_FAST_OMEGA)
        {
            // K5: no map update while spinning fast (the live-camera input above still runs).
            return "{\"ok\":true,\"paper_id\":-1,\"skipped\":\"spinning\"}";
        }
        if (fwd.has_value() && left.has_value())
        {
            id = rt.mission.reportPaperRelative(rt.slam.pose(), *fwd, *left, conf);
        }
        else if (mx.has_value() && my.has_value())
        {
            id = rt.mission.reportPaperWorld({*mx, *my}, conf);
        }
        else
        {
            status = 400;
            return "{\"ok\":false,\"error\":\"Expected forward_mm+left_mm or map_x_mm+map_y_mm\"}";
        }
        return "{\"ok\":true,\"paper_id\":" + std::to_string(id) + "}";
    }

    // =====================================================================
    // FRIEND'S 4-DOF ARM API: GET /api/arm/task & POST /api/arm/result
    // =====================================================================
    if (method == "GET" && path == "/api/arm/task")
    {
        std::lock_guard<std::mutex> lk(rt.mtx);
        const auto                  t       = rt.mission.currentArmTask();
        const char*                 actName = (t.action == ArmActionType::PICK_UP)  ? "PICK_UP"
                                              : (t.action == ArmActionType::UNLOAD) ? "UNLOAD"
                                                                                    : "NONE";
        std::ostringstream          js;
        js << "{\"task_id\":" << t.taskId << ",\"action\":\"" << actName << "\""
           << ",\"paper_id\":" << t.paperId << ",\"target_forward_mm\":" << t.targetForwardMm
           << ",\"target_left_mm\":" << t.targetLeftMm << "}";
        return js.str();
    }

    if (method == "POST" && path == "/api/arm/result")
    {
        std::lock_guard<std::mutex> lk(rt.mtx);
        const uint32_t              tid     = static_cast<uint32_t>(jsonNumber(body, "task_id").value_or(0.0));
        const bool                  ok      = jsonBool(body, "success").value_or(true);
        const bool                  applied = rt.mission.completeArmTask(tid, ok);
        return std::string("{\"ok\":") + (applied ? "true" : "false") + "}";
    }

    // =====================================================================
    // DASHBOARD UI CONTROL ENDPOINT: POST /api/control
    // =====================================================================
    if (method == "POST" && path == "/api/control")
    {
        const auto                  cmd = jsonString(body, "cmd").value_or("");
        std::lock_guard<std::mutex> lk(rt.mtx);

        if (cmd == "stop")
        {
            rt.mission.stopImmediate();
            rt.activePath.clear();
            rt.hwArmTaskId  = 0;
            rt.hwArmSawBusy = false;
            udp.sendOneShotCommand(2); // NET_CMD_STOP
        }
        else if (cmd == "start_mission")
        {
            rt.hwArmTaskId  = 0;
            rt.hwArmSawBusy = false;
            if (!rt.simMode) udp.sendArmCommand(NetArmAction::Clear, 0, 0); // Clear any stale armStatus before mission
            rt.mission.startCleanRoomMission();
        }
        else if (cmd == "visual_pick_test")
        {
            rt.activePath.clear();
            rt.hwArmTaskId  = 0;
            rt.hwArmSawBusy = false;
            if (!rt.simMode) udp.sendArmCommand(NetArmAction::Clear, 0, 0); // Clear any stale armStatus before test
            rt.mission.startVisualPickTest();
        }
        else if (cmd == "arm_direct")
        {
            const std::string act         = jsonString(body, "action").value_or("");
            const auto        lc          = rt.mission.liveCameraPaper(rt.currentTimeSec);
            const double      defaultDist = lc.valid ? lc.xCm : rt.mission.visualPickDistCm();
            const double      distCm      = jsonNumber(body, "distCm").value_or(defaultDist);
            const int16_t     distMm      = static_cast<int16_t>(std::lround(distCm * 10.0));

            // Out-of-range pick/drop distances are rejected, not clamped.
            if ((act == "pick" || act == "drop") && !RobotConstants::isPickDistanceInRange(static_cast<float>(distCm)))
            {
                status = 400;
                std::ostringstream err;
                err << "{\"ok\":false,\"error\":\"distCm " << distCm << " outside pick range "
                    << RobotConstants::PICK_MIN_CM << ".." << RobotConstants::PICK_MAX_CM << "\"}";
                return err.str();
            }

            rt.mission.stopImmediate();
            rt.activePath.clear();
            rt.hwArmTaskId  = 0;
            rt.hwArmSawBusy = false;

            if (act == "pick")
                udp.sendArmCommand(NetArmAction::Pick, distMm, 0);
            else if (act == "drop")
                udp.sendArmCommand(NetArmAction::Drop, distMm, 0);
            else if (act == "park")
                udp.sendArmCommand(NetArmAction::Park, 0, 0);
            else if (act == "open")
                udp.sendArmCommand(NetArmAction::Open, 0, 0);
            else if (act == "close")
                udp.sendArmCommand(NetArmAction::Close, 0, 0);
            else if (act == "ready")
                udp.sendArmCommand(NetArmAction::Ready, 0, 0);
            else if (act == "relax")
                udp.sendArmCommand(NetArmAction::Relax, 0, 0);
            else if (act == "clear")
                udp.sendArmCommand(NetArmAction::Clear, 0, 0);
        }
        else if (cmd == "return_base")
        {
            rt.mission.commandReturnToBase();
        }
        else if (cmd == "reset_map")
        {
            rt.slam.reset();
            rt.mission.resetAll({0.0, 0.0});
            rt.latestScanWorld.clear();
            rt.activePath.clear();
            if (rt.simMode) rt.simulator.resetScenario();
        }
        else if (cmd == "mode_sim")
        {
            udp.sendOneShotCommand(2); // Stop real robot before switching
            rt.simMode = true;
            rt.mission.setAutoSimulateArm(true);
            rt.slam.reset();
            rt.mission.resetAll({0.0, 0.0});
            rt.simulator.resetScenario();
            rt.latestScanWorld.clear();
            rt.activePath.clear();
        }
        else if (cmd == "mode_real")
        {
            const std::string ip = jsonString(body, "ip").value_or("");
            udp.setTargetIp(ip);
            rt.simMode = false;
            rt.mission.setAutoSimulateArm(false); // Real 4-DOF arm active by default on real robot
            rt.hwArmTaskId  = 0;
            rt.hwArmSawBusy = false;
            rt.slam.reset();
            rt.mission.resetAll({0.0, 0.0});
            rt.latestScanWorld.clear();
            rt.activePath.clear();
        }
        else if (cmd == "goto")
        {
            const double gx = jsonNumber(body, "x").value_or(0.0);
            const double gy = jsonNumber(body, "y").value_or(0.0);
            rt.mission.commandGoToPoint({gx, gy});
        }
        else if (cmd == "add_paper")
        {
            const double px = jsonNumber(body, "x").value_or(0.0);
            const double py = jsonNumber(body, "y").value_or(0.0);
            if (rt.simMode) rt.simulator.addVirtualPaper({px, py});
            rt.mission.reportPaperWorld({px, py}, 1.0);
        }
        else if (cmd == "wasd")
        {
            DriveCmd d{};
            d.vx    = static_cast<int>(jsonNumber(body, "vx").value_or(0.0));
            d.vy    = static_cast<int>(jsonNumber(body, "vy").value_or(0.0));
            d.omega = static_cast<int>(jsonNumber(body, "omega").value_or(0.0));
            rt.mission.setManualDrive(d);
        }
        else if (cmd == "wheel_diag")
        {
            rt.mission.stopImmediate();
            udp.sendOneShotCommand(3); // NET_CMD_WHEEL_DIAG
        }
        else if (cmd == "beep")
        {
            udp.sendOneShotCommand(0, 2); // NET_FLAG_BEEP
        }
        else if (cmd == "tuning")
        {
            if (auto v = jsonNumber(body, "cruiseSpeed")) rt.tuning.cruiseSpeedPwm = static_cast<int>(*v);
            if (auto v = jsonNumber(body, "turnSpeed")) rt.tuning.maxTurnPwm = static_cast<int>(*v);
            if (auto v = jsonNumber(body, "pidMode")) rt.pidMode = static_cast<uint8_t>(*v);
            if (auto v = jsonNumber(body, "lidarOffsetDeg")) rt.lidarOffsetDeg = *v;
            if (auto v = jsonBool(body, "autoSimArm")) rt.mission.setAutoSimulateArm(*v);
            if (auto v = jsonNumber(body, "armStandOffMm")) rt.mission.setArmStandOffMm(*v);
            if (auto v = jsonNumber(body, "visualPickDistCm"))
            {
                if (!rt.mission.setVisualPickDistCm(*v))
                {
                    status = 400;
                    return "{\"ok\":false,\"error\":\"visualPickDistCm outside pick range\"}";
                }
            }
            if (auto v = jsonNumber(body, "camMaxMm")) rt.mission.cameraConfig().maxDistMm = *v;
        }

        return "{\"ok\":true}";
    }

    status = 404;
    return "{\"error\":\"Not found\"}";
}

} // namespace

int main(int argc, char** argv)
{
#ifndef _WIN32
    // The socket code is Windows-only (Winsock). Other platforms build the SLAM,
    // simulator and self-tests, but cannot talk to the robot or serve the dashboard.
    std::cerr << "WARNING: UDP/HTTP networking is only supported on Windows; "
                 "only --glass-test, --headless-test and --align-test are useful on this platform.\n";
#endif
    bool     openBrowser = true;
    bool     lanAccess   = false;
    uint16_t httpPort    = 8080;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--glass-test") return runGlassPassageTest();
        if (arg == "--align-test") return runVisualAlignTest();
        if (arg == "--headless-test")
        {
            return runHeadlessSelfTest();
        }
        if (arg == "--no-browser")
        {
            openBrowser = false;
        }
        if (arg == "--lan")
        {
            lanAccess = true;
        }
        if (arg == "--port" && i + 1 < argc)
        {
            httpPort = static_cast<uint16_t>(std::atoi(argv[++i]));
        }
    }

    SystemRuntime rt;
    EspUdpClient  udp;
    if (!udp.start())
    {
        std::cerr << "Warning: Could not bind UDP client socket.\n";
    }

    LocalHttpServer web;
    const bool      webOk = web.start(
        httpPort,
        [&](const std::string& method, const std::string& path, const std::string& body, std::string& contentType,
            int& status) -> std::string { return handleHttpRequest(rt, udp, method, path, body, contentType, status); },
        lanAccess);

    if (!webOk)
    {
        std::cerr << "ERROR: Could not bind HTTP server on port " << httpPort << "\n";
        return 1;
    }

    const std::string url = "http://127.0.0.1:" + std::to_string(httpPort);
    std::cout << "============================================================\n"
              << "  ROBOT CLEANER V2 - MISSION CONTROL READY!\n"
              << "  Open Dashboard in Browser: " << url << "\n"
              << "  Camera API: POST " << url << "/api/vision/paper\n"
              << "  Arm API:    GET  " << url << "/api/arm/task\n"
              << (lanAccess ? "  HTTP API bound to all interfaces (--lan).\n"
                            : "  HTTP API bound to 127.0.0.1 only (use --lan for other hosts).\n")
              << "  Press Ctrl+C to exit.\n"
              << "============================================================\n";

    if (openBrowser)
    {
#ifdef _WIN32
        const std::string launchCmd = "start \"\" \"" + url + "\"";
        std::system(launchCmd.c_str());
#else
        std::cout << "Open " << url << " in a browser (automatic opening is Windows-only).\n";
#endif
    }

    // =========================================================================
    // 40 HZ REAL-TIME SLAM + COVERAGE + HOLONOMIC CONTROL LOOP
    // =========================================================================
    using Clock          = std::chrono::steady_clock;
    auto       prevTime  = Clock::now();
    const auto startTime = prevTime;

    while (true)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(25)); // 40 Hz
        const auto   now    = Clock::now();
        const double dtSec  = std::chrono::duration<double>(now - prevTime).count();
        const double nowSec = std::chrono::duration<double>(now - startTime).count();
        prevTime            = now;

        std::lock_guard<std::mutex> lk(rt.mtx);
        rt.currentTimeSec = nowSec;

        if (rt.simMode)
        {
            int16_t                     simRpm[4]{};
            uint16_t                    simUs[3]{};
            std::vector<RawLidarSample> simScan;
            const bool                  hasScan = rt.simulator.step(rt.latestCmd, dtSec, simRpm, simUs, simScan);
            rt.slam.integrateWheelOdometry(simRpm, dtSec);
            rt.slam.integrateUltrasonicObstacles(rt.slam.pose(), simUs);

            rt.simTelemetry.connected = true;
            rt.simTelemetry.peerIp    = "SIMULATOR";
            rt.simTelemetry.lidarHz   = 10.0;
            for (int i = 0; i < 4; ++i)
            {
                rt.simTelemetry.rpm[i] = simRpm[i];
                rt.simTelemetry.pwm[i] = static_cast<int16_t>(std::clamp(simRpm[i] * 2, -255, 255));
            }
            for (int i = 0; i < 3; ++i) rt.simTelemetry.usMm[i] = simUs[i];

            if (hasScan)
            {
                auto res           = rt.slam.processScan(simScan, 0.0);
                rt.latestScanWorld = std::move(res.worldPoints);
                if (std::abs(rt.latestCmd.omega) <= SPINNING_FAST_OMEGA)
                {
                    for (const auto& vis : rt.simulator.detectVisiblePapers(rt.mission.cameraConfig()))
                    {
                        rt.mission.reportPaperRelative(rt.slam.pose(), vis.forwardMm, vis.leftMm, 0.95);
                    }
                }
            }
            for (const auto& det : rt.simulator.pollLiveCamera(nowSec, rt.mission.cameraConfig()))
            {
                rt.mission.reportLiveCameraPaper(det.xCm, det.yCm, 0.95, nowSec);
            }

            if (rt.mission.stage() == MissionStage::WAITING_ARM_PICKUP)
            {
                const auto   task = rt.mission.currentArmTask();
                const Pose2D sp   = rt.simulator.truePose();
                rt.simulator.notifyPickupAt(
                    {sp.x + std::cos(sp.yaw) * task.targetForwardMm - std::sin(sp.yaw) * task.targetLeftMm,
                     sp.y + std::sin(sp.yaw) * task.targetForwardMm + std::cos(sp.yaw) * task.targetLeftMm});
            }

            rt.mission.reportRearClearanceMm(rt.simulator.rearClearanceMm(), nowSec);
            const auto stepOut   = rt.mission.update(rt.slam, rt.navigator, rt.slam.pose(), rt.tuning, nowSec);
            rt.latestCmd         = stepOut.drive;
            rt.mappedTurnBlocked = stepOut.mappedTurnBlocked;
            rt.activePath        = stepOut.plannedPath;
        }
        else
        {
            const EspLiveStatus esp = udp.status();
            if (esp.connected)
            {
                rt.slam.integrateWheelOdometry(esp.rpm, dtSec);
                // sectorMm[1] is the Brain's back clearance (0 while its LiDAR is stale)
                rt.mission.reportRearClearanceMm(esp.sectorMm[1], nowSec);
            }

            std::vector<RawLidarSample> realScan;
            if (udp.popCompletedScan(realScan))
            {
                const bool spinningFast = std::abs(rt.latestCmd.omega) > SPINNING_FAST_OMEGA;
                auto       res          = rt.slam.processScan(realScan, rt.lidarOffsetDeg, spinningFast);
                if (res.accepted) rt.lastLocatedSec = nowSec;
                rt.latestScanWorld = std::move(res.worldPoints);
            }

            if (esp.connected && rt.slam.isInitialized() && (nowSec - rt.lastLocatedSec <= 1.2))
            {
                rt.slam.integrateUltrasonicObstacles(rt.slam.odometryPose(), esp.usMm);
            }

            const auto stepOut   = rt.mission.update(rt.slam, rt.navigator, rt.slam.pose(), rt.tuning, nowSec);
            rt.latestCmd         = stepOut.drive;
            rt.mappedTurnBlocked = stepOut.mappedTurnBlocked;
            rt.activePath        = stepOut.plannedPath;

            const bool waitingHwArm =
                !rt.mission.autoSimulateArm() && (rt.mission.stage() == MissionStage::WAITING_ARM_PICKUP ||
                                                  rt.mission.stage() == MissionStage::WAITING_ARM_UNLOAD ||
                                                  rt.mission.stage() == MissionStage::WAITING_ARM_RELEASE);

            if (waitingHwArm)
            {
                const auto task = rt.mission.currentArmTask();
                if (task.taskId != 0)
                {
                    // RELEASE (after a failed grasp) is a park: PARK opens the gripper and folds the arm.
                    const NetArmAction udpAction = (task.action == ArmActionType::PICK_UP)   ? NetArmAction::Pick
                                                   : (task.action == ArmActionType::RELEASE) ? NetArmAction::Park
                                                                                             : NetArmAction::Drop;
                    const int16_t distMm = static_cast<int16_t>(std::lround(task.targetDistFromUsCm * 10.0));

                    if (task.action == ArmActionType::PICK_UP &&
                        !RobotConstants::isPickDistanceInRange(static_cast<float>(task.targetDistFromUsCm)))
                    {
                        // Rejected, not clamped: back to alignment instead of sending the pick.
                        rt.mission.rejectArmTask(task.taskId, "Pick distance outside pick range, re-aligning");
                    }
                    else if (task.taskId != rt.hwArmTaskId)
                    {
                        udp.sendArmCommand(udpAction, distMm, 0);
                        rt.hwArmTaskId       = task.taskId;
                        rt.hwArmSawBusy      = false;
                        rt.hwArmSentAtSec    = nowSec;
                        rt.hwArmLastRetrySec = nowSec;
                    }
                    else
                    {
                        if (esp.armStatus == NetArmStatus::Busy)
                        {
                            rt.hwArmSawBusy = true;
                        }

                        if (!rt.hwArmSawBusy && (nowSec - rt.hwArmLastRetrySec >= 0.25) &&
                            (nowSec - rt.hwArmSentAtSec <= 2.0))
                        {
                            udp.sendArmCommand(udpAction, distMm, 0);
                            rt.hwArmLastRetrySec = nowSec;
                        }
                        else if ((rt.hwArmSawBusy || (nowSec - rt.hwArmSentAtSec >= 0.35)) &&
                                 (esp.armStatus == NetArmStatus::DoneOk || esp.armStatus == NetArmStatus::DoneFail))
                        {
                            const bool ok = (esp.armStatus == NetArmStatus::DoneOk);
                            rt.mission.completeArmTask(task.taskId, ok);
                            udp.sendArmCommand(NetArmAction::Clear, 0, 0); // Reset ESP32 armStatus to IDLE
                            rt.hwArmTaskId  = 0;
                            rt.hwArmSawBusy = false;
                        }
                        else if (nowSec - rt.hwArmSentAtSec >= 38.0)
                        {
                            rt.mission.completeArmTask(task.taskId, false);
                            udp.sendArmCommand(NetArmAction::Clear, 0, 0);
                            rt.hwArmTaskId  = 0;
                            rt.hwArmSawBusy = false;
                        }
                        else
                        {
                            // Keep telemetry alive with zero-velocity ping while arm executes
                            udp.sendDrive({0, 0, 0, false}, rt.pidMode, rt.lidarOffsetDeg);
                        }
                    }
                }
            }
            else
            {
                rt.hwArmTaskId  = 0;
                rt.hwArmSawBusy = false;
                if (rt.mission.stage() == MissionStage::IDLE || rt.mission.stage() == MissionStage::MISSION_COMPLETE)
                {
                    // Keep UDP link alive with zero-velocity ping so discovery & live telemetry stay active
                    udp.sendDrive({0, 0, 0, false}, rt.pidMode, rt.lidarOffsetDeg);
                }
                else
                {
                    udp.sendDrive(rt.latestCmd, rt.pidMode, rt.lidarOffsetDeg);
                }
            }
        }
    }

    return 0;
}
