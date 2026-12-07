#pragma once

#include "CoreSlamNav.h"
#include "RoomMissionAndSim.h"
#include "NetProtocol.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rc
{

// Wire format shared with the Brain firmware (lib/RobotProtocol/NetProtocol.h).
using UdpCmdPacket       = ::NetCommandPacket;
using UdpTelemetryPacket = ::NetTelemetryPacket;
using UdpScanSample      = ::PackedScanSample;
using UdpScanChunkHeader = ::NetScanChunkHeader;

struct EspLiveStatus
{
    bool        connected = false;
    std::string peerIp;
    double      rttMs   = 0.0;
    double      lidarHz = 0.0;
    int16_t     rpm[4]{0, 0, 0, 0};
    int16_t     pwm[4]{0, 0, 0, 0};
    int8_t      sign[4]{1, 1, 1, 1};
    uint16_t    usMm[3]{2000, 2000, 2000};
    int64_t     usReceivedAt[3]{}; // Host monotonic microseconds of the last new event
    uint16_t    sectorMm[5]{9999, 9999, 9999, 9999, 9999};
    uint8_t     safetyFlags = 0;
    uint8_t     armStatus   = 0; // 0=IDLE, 1=BUSY, 2=DONE_OK, 3=DONE_FAIL
    int8_t      rssi        = 0;
};

// =============================================================================
// 1. REAL-TIME WINSOCK2 UDP CLIENT FOR ESP32-S3
// =============================================================================
class EspUdpClient
{
public:
    EspUdpClient();
    ~EspUdpClient();

    bool start();
    void stop();

    // Empty ip = automatic broadcast discovery on port 8888!
    void setTargetIp(const std::string& ip);

    void sendDrive(DriveCmd cmd, uint8_t pidMode, double lidarOffsetDeg);
    void sendOneShotCommand(uint8_t cmdType, uint8_t flags = 0, uint8_t armAction = 0);
    void sendArmCommand(uint8_t armAction, int16_t distMm = 0, int16_t heightMm = 0);

    bool          popCompletedScan(std::vector<RawLidarSample>& outScan);
    EspLiveStatus status() const;

private:
    void rxLoop();
    bool transmitPacket(UdpCmdPacket& pkt);

    // Fields marked [[maybe_unused]] are used only by the _WIN32 socket code.
    [[maybe_unused]] uintptr_t sock_ = static_cast<uintptr_t>(~0ULL);
    std::atomic<bool>          running_{false};
    std::thread                rxThread_;

    mutable std::mutex mtx_;
    std::string        configuredIp_;
    std::string        discoveredIp_;
    EspLiveStatus      status_{};

    [[maybe_unused]] uint32_t nextSeq_     = 1;
    [[maybe_unused]] uint32_t lastSentSeq_ = 0;
    [[maybe_unused]] int64_t  lastSentUs_  = 0;
    int64_t                   lastRxUs_    = 0;

    // Multi-chunk scan reassembly
    [[maybe_unused]] uint32_t   assemblingScanId_         = 0;
    [[maybe_unused]] uint8_t    assemblingExpectedChunks_ = 0;
    [[maybe_unused]] uint8_t    assemblingReceivedMask_   = 0;
    std::vector<RawLidarSample> assemblingPoints_;
    std::vector<RawLidarSample> readyScan_;
    bool                        hasReadyScan_ = false;
};

// =============================================================================
// 2. EMBEDDED LOCAL HTTP SERVER (DASHBOARD + CAMERA/ARM JSON API)
// =============================================================================
class LocalHttpServer
{
public:
    using HandlerFn = std::function<std::string(const std::string& method, const std::string& path,
                                                const std::string& body, std::string& outContentType, int& outStatus)>;

    LocalHttpServer() = default;
    ~LocalHttpServer();

    // Binds 127.0.0.1 by default; lanAccess = true binds all interfaces (--lan).
    bool start(uint16_t port, HandlerFn handler, bool lanAccess = false);
    void stop();

private:
    void acceptLoop();
    void handleClient(uintptr_t clientSock);

    [[maybe_unused]] uintptr_t listenSock_ = static_cast<uintptr_t>(~0ULL); // used only by the _WIN32 code
    std::atomic<bool>          running_{false};
    std::atomic<int>           activeWorkers_{0};
    std::thread                acceptThread_;
    HandlerFn                  handler_;
};

// Minimal zero-dependency JSON number/string/bool extractors for clean REST API parsing
std::optional<double>      jsonNumber(const std::string& json, const char* key);
std::optional<std::string> jsonString(const std::string& json, const char* key);
std::optional<bool>        jsonBool(const std::string& json, const char* key);

} // namespace rc
