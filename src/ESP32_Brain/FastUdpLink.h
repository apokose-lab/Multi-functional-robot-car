#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "LidarC1Protocol.h"
#if __has_include(<RobotSecrets.h>)
#include <RobotSecrets.h>
#else
#error                                                                                                                 \
    "Missing lib/RobotSecrets/RobotSecrets.h: copy lib/RobotSecrets/RobotSecrets.example.h to RobotSecrets.h and fill in the Wi-Fi credentials"
#endif

#include <cmath>
#include <cstdint>
#include <cstring>

// Packet structs, flags and the XOR checksum are shared with the PC.
#include <NetProtocol.h>

class FastUdpLink
{
public:
    static constexpr uint16_t UDP_PORT         = 8888;
    static constexpr size_t   MAX_SCAN_POINTS  = 900;
    static constexpr size_t   MAX_CHUNK_POINTS = 220;

    // Credentials come from the untracked RobotSecrets.h (see RobotSecrets.example.h).
    static constexpr const char* STA_SSID = RobotSecrets::WIFI_STA_SSID;
    static constexpr const char* STA_PASS = RobotSecrets::WIFI_STA_PASS;
    static constexpr const char* AP_SSID  = RobotSecrets::WIFI_AP_SSID;
    static constexpr const char* AP_PASS  = RobotSecrets::WIFI_AP_PASS;

    void begin();

    void updateWifiFallback(unsigned long now);

    bool pollCommand(NetCommandPacket& outCmd);

    void sendTelemetry(NetTelemetryPacket& pkt);

    // O(1) double-buffered point capture so the 460800-baud UART drain does not wait for UDP transmission
    void pushLidarPoint(const ScanPoint& pt, unsigned long now);

    // Called outside UART byte-drain loop to keep the LiDAR RX FIFO from overflowing
    void flushPendingScan();

    bool hasActivePeer(unsigned long maxIdleMs = 6000) const
    {
        return hasPeer_ && (millis() - lastPeerSeenMs_ <= maxIdleMs);
    }

    void printStatus() const;

private:
    WiFiUDP       udp_;
    bool          udpStarted_        = false;
    bool          everConnectedSta_  = false;
    bool          apFallbackStarted_ = false;
    unsigned long bootMs_            = 0;

    bool          hasPeer_ = false;
    IPAddress     peerIp_;
    uint16_t      peerPort_       = 0;
    unsigned long lastPeerSeenMs_ = 0;
    uint32_t      lastSeqAck_     = 0;

    PackedScanSample scanBuf_[2][MAX_SCAN_POINTS]{};
    uint8_t          activeBufIdx_ = 0;
    size_t           count_        = 0;
    bool             sync_         = false;
    uint32_t         scanId_       = 0;
    unsigned long    scanStartMs_  = 0;

    bool     hasReadyScan_ = false;
    uint32_t readyId_      = 0;
    uint32_t readyStartMs_ = 0;
    uint32_t readyEndMs_   = 0;
    size_t   readyCount_   = 0;
};
