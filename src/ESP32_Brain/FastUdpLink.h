#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "LidarC1Protocol.h"
#if __has_include(<RobotSecrets.h>)
#include <RobotSecrets.h>
#else
#error "Missing lib/RobotSecrets/RobotSecrets.h: copy lib/RobotSecrets/RobotSecrets.example.h to RobotSecrets.h and fill in the Wi-Fi credentials"
#endif

#include <cmath>
#include <cstdint>
#include <cstring>

#pragma pack(push, 1)

enum NetCmdType : uint8_t
{
    NET_CMD_DISCOVER   = 0,
    NET_CMD_DRIVE      = 1,
    NET_CMD_STOP       = 2,
    NET_CMD_WHEEL_DIAG = 3,
    NET_CMD_LOCAL_DEMO = 4,
    NET_CMD_ARM        = 5
};

enum NetCmdFlags : uint8_t
{
    NET_FLAG_CLOSE_APPROACH = 1 << 0,
    NET_FLAG_BEEP           = 1 << 1
    // Bit 2 is reserved: it was a safety-bypass flag that the PC never sent; removed.
};

struct NetCommandPacket
{
    uint8_t  magic0 = 'R';
    uint8_t  magic1 = 'C';
    uint8_t  version = 2;
    uint8_t  cmdType = 0;
    uint32_t seq = 0;
    int16_t  vx = 0;
    int16_t  vy = 0;
    int16_t  omega = 0;
    uint8_t  pidMode = 0;
    uint8_t  flags = 0;
    int16_t  lidarOffsetDeg10 = 0;
    uint8_t  armAction = 0; // 0=CLEAR, 1=PICK(vx=distMm,vy=hMm), 2=DROP(vx=distMm), 3=PARK, 4=OPEN, 5=CLOSE, 6=READY, 7=RELAX
    uint8_t  checksum = 0;
};

struct NetTelemetryPacket
{
    uint8_t  magic0 = 'R';
    uint8_t  magic1 = 'T';
    uint8_t  version = 2;
    uint8_t  robotState = 0;
    uint32_t seqAck = 0;
    uint32_t uptimeMs = 0;
    uint8_t  safetyFlags = 0;
    uint8_t  pidMode = 0;
    uint8_t  driverAlive = 0;
    int8_t   wifiRssi = 0;
    int16_t  wheelRpm[4]{};
    int16_t  wheelPwm[4]{};
    int8_t   encSign[4]{1, 1, 1, 1};
    uint16_t usMm[3]{};
    uint16_t lidarSectorMm[5]{};
    uint16_t lidarHz10 = 0;
    uint8_t  armStatus = 0;
    uint8_t  checksum = 0;
};

struct PackedScanSample
{
    uint16_t angleQ6;
    uint16_t distanceQ2;
};

struct NetScanChunkHeader
{
    uint8_t  magic0 = 'R';
    uint8_t  magic1 = 'S';
    uint8_t  chunkIndex = 0;
    uint8_t  chunkCount = 1;
    uint32_t scanId = 0;
    uint32_t scanStartMs = 0;
    uint32_t scanEndMs = 0;
    uint16_t pointCount = 0;
    uint8_t  reserved = 0;
    uint8_t  checksum = 0;
};

#pragma pack(pop)

inline uint8_t computeXorBytes(const uint8_t* data, size_t len)
{
    uint8_t x = 0;
    for (size_t i = 0; i < len; ++i) x ^= data[i];
    return x;
}

class FastUdpLink
{
public:
    static constexpr uint16_t UDP_PORT = 8888;
    static constexpr size_t MAX_SCAN_POINTS = 900;
    static constexpr size_t MAX_CHUNK_POINTS = 220;

    // Credentials come from the untracked RobotSecrets.h (see RobotSecrets.example.h).
    static constexpr const char* STA_SSID = RobotSecrets::WIFI_STA_SSID;
    static constexpr const char* STA_PASS = RobotSecrets::WIFI_STA_PASS;
    static constexpr const char* AP_SSID  = RobotSecrets::WIFI_AP_SSID;
    static constexpr const char* AP_PASS  = RobotSecrets::WIFI_AP_PASS;

    void begin()
    {
        WiFi.persistent(false);
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false); // Eliminate Wi-Fi modem sleep lag spikes
        WiFi.setTxPower(WIFI_POWER_15dBm); // Reduce peak RF current spikes on shared 5V/3.3V rail!
        WiFi.setAutoReconnect(true);
        WiFi.begin(STA_SSID, STA_PASS);
        bootMs_ = millis();
        udp_.begin(UDP_PORT);
        udpStarted_ = true;
    }

    void updateWifiFallback(unsigned long now)
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            everConnectedSta_ = true;
            return;
        }
        // Only start SoftAP if the station network was never found within 30s of boot
        if (!everConnectedSta_ && !apFallbackStarted_ && (now - bootMs_ >= 30000))
        {
            WiFi.mode(WIFI_AP_STA);
            WiFi.setSleep(false);
            WiFi.setTxPower(WIFI_POWER_15dBm);
            WiFi.softAP(AP_SSID, AP_PASS);
            apFallbackStarted_ = true;
        }
    }

    bool pollCommand(NetCommandPacket& outCmd)
    {
        if (!udpStarted_) return false;
        bool gotValid = false;

        int pktSize = udp_.parsePacket();
        while (pktSize > 0)
        {
            if (pktSize == static_cast<int>(sizeof(NetCommandPacket)))
            {
                NetCommandPacket candidate{};
                const int readLen = udp_.read(reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate));
                if (readLen == static_cast<int>(sizeof(candidate)) &&
                    candidate.magic0 == 'R' && candidate.magic1 == 'C' && candidate.version == 2)
                {
                    const uint8_t expected = computeXorBytes(
                        reinterpret_cast<const uint8_t*>(&candidate), sizeof(candidate) - 1);
                    if (candidate.checksum == expected)
                    {
                        peerIp_ = udp_.remoteIP();
                        peerPort_ = udp_.remotePort();
                        hasPeer_ = true;
                        lastPeerSeenMs_ = millis();
                        lastSeqAck_ = candidate.seq;
                        outCmd = candidate;
                        gotValid = true;
                    }
                }
            }
            else
            {
                uint8_t dump[64];
                while (udp_.available() > 0)
                {
                    udp_.read(dump, sizeof(dump));
                }
            }
            pktSize = udp_.parsePacket();
        }
        return gotValid;
    }

    void sendTelemetry(NetTelemetryPacket& pkt)
    {
        if (!hasActivePeer() || (WiFi.status() != WL_CONNECTED && !apFallbackStarted_)) return;
        pkt.seqAck = lastSeqAck_;
        pkt.wifiRssi = (WiFi.status() == WL_CONNECTED) ? static_cast<int8_t>(WiFi.RSSI()) : 0;
        pkt.checksum = computeXorBytes(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

        udp_.beginPacket(peerIp_, peerPort_);
        udp_.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
        udp_.endPacket();
    }

    // O(1) double-buffered point capture so 460800-baud UART never stalls on UDP transmission!
    void pushLidarPoint(const ScanPoint& pt, unsigned long now)
    {
        if (pt.newRotation)
        {
            if (sync_ && count_ >= 24 && hasActivePeer())
            {
                ++scanId_;
                readyId_ = scanId_;
                readyStartMs_ = scanStartMs_;
                readyEndMs_ = now;
                readyCount_ = count_;
                activeBufIdx_ ^= 1; // Swap double buffer in O(1) without blocking UART!
                hasReadyScan_ = true;
            }
            sync_ = true;
            count_ = 0;
            scanStartMs_ = now;
        }

        if (sync_ && pt.distanceMm > 0.0f && pt.quality >= 6 && count_ < MAX_SCAN_POINTS)
        {
            const uint32_t aQ6 = static_cast<uint32_t>(std::lround(pt.angleDeg * 64.0f)) % (360u * 64u);
            const float clampedMm = pt.distanceMm > 16000.0f ? 16000.0f : pt.distanceMm;
            const uint16_t dQ2 = static_cast<uint16_t>(std::lround(clampedMm * 4.0f));
            scanBuf_[activeBufIdx_][count_++] = {static_cast<uint16_t>(aQ6), dQ2};
        }
    }

    // Called outside UART byte-drain loop so LiDAR RX FIFO never overflows!
    void flushPendingScan()
    {
        if (!hasReadyScan_) return;
        hasReadyScan_ = false;
        if (!hasActivePeer() || (WiFi.status() != WL_CONNECTED && !apFallbackStarted_)) return;

        const PackedScanSample* txSamples = scanBuf_[activeBufIdx_ ^ 1];
        const size_t totalPts = readyCount_;
        const uint8_t totalChunks = static_cast<uint8_t>((totalPts + MAX_CHUNK_POINTS - 1) / MAX_CHUNK_POINTS);
        uint8_t packetBuf[sizeof(NetScanChunkHeader) + MAX_CHUNK_POINTS * sizeof(PackedScanSample)];

        for (uint8_t c = 0; c < totalChunks; ++c)
        {
            const size_t offset = static_cast<size_t>(c) * MAX_CHUNK_POINTS;
            const size_t rem = totalPts - offset;
            const uint16_t n = static_cast<uint16_t>(rem > MAX_CHUNK_POINTS ? MAX_CHUNK_POINTS : rem);

            NetScanChunkHeader hdr{};
            hdr.chunkIndex = c;
            hdr.chunkCount = totalChunks;
            hdr.scanId = readyId_;
            hdr.scanStartMs = readyStartMs_;
            hdr.scanEndMs = readyEndMs_;
            hdr.pointCount = n;
            hdr.checksum = 0;

            const size_t payloadBytes = n * sizeof(PackedScanSample);
            std::memcpy(packetBuf, &hdr, sizeof(hdr));
            std::memcpy(packetBuf + sizeof(hdr), &txSamples[offset], payloadBytes);

            uint8_t x = computeXorBytes(packetBuf, sizeof(hdr) + payloadBytes);
            reinterpret_cast<NetScanChunkHeader*>(packetBuf)->checksum = x;

            udp_.beginPacket(peerIp_, peerPort_);
            udp_.write(packetBuf, sizeof(hdr) + payloadBytes);
            udp_.endPacket();
            if (c + 1 < totalChunks) delayMicroseconds(250);
        }
    }

    bool hasActivePeer(unsigned long maxIdleMs = 6000) const
    {
        return hasPeer_ && (millis() - lastPeerSeenMs_ <= maxIdleMs);
    }

    void printStatus() const
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            Serial.printf(" | STA=%s:%u (RSSI=%ddBm)",
                          WiFi.localIP().toString().c_str(), UDP_PORT, WiFi.RSSI());
        }
        else if (apFallbackStarted_)
        {
            Serial.printf(" | AP=%s (%s:%u)",
                          AP_SSID, WiFi.softAPIP().toString().c_str(), UDP_PORT);
        }
        else
        {
            Serial.printf(" | WiFi connecting to %s...", STA_SSID);
        }
        if (hasActivePeer())
        {
            Serial.printf(" Peer=%s:%u", peerIp_.toString().c_str(), peerPort_);
        }
    }

private:
    WiFiUDP udp_;
    bool udpStarted_ = false;
    bool everConnectedSta_ = false;
    bool apFallbackStarted_ = false;
    unsigned long bootMs_ = 0;

    bool hasPeer_ = false;
    IPAddress peerIp_;
    uint16_t peerPort_ = 0;
    unsigned long lastPeerSeenMs_ = 0;
    uint32_t lastSeqAck_ = 0;

    PackedScanSample scanBuf_[2][MAX_SCAN_POINTS]{};
    uint8_t activeBufIdx_ = 0;
    size_t count_ = 0;
    bool sync_ = false;
    uint32_t scanId_ = 0;
    unsigned long scanStartMs_ = 0;

    bool hasReadyScan_ = false;
    uint32_t readyId_ = 0;
    uint32_t readyStartMs_ = 0;
    uint32_t readyEndMs_ = 0;
    size_t readyCount_ = 0;
};
