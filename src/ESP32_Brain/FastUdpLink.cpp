#include "FastUdpLink.h"

void FastUdpLink::begin()
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);              // Eliminate Wi-Fi modem sleep lag spikes
    WiFi.setTxPower(WIFI_POWER_15dBm); // Reduce peak RF current spikes on shared 5V/3.3V rail!
    WiFi.setAutoReconnect(true);
    WiFi.begin(STA_SSID, STA_PASS);
    bootMs_ = millis();
    udp_.begin(UDP_PORT);
    udpStarted_ = true;
}

void FastUdpLink::updateWifiFallback(unsigned long now)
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

bool FastUdpLink::pollCommand(NetCommandPacket& outCmd)
{
    if (!udpStarted_) return false;
    bool gotValid = false;

    int pktSize = udp_.parsePacket();
    while (pktSize > 0)
    {
        if (pktSize == static_cast<int>(sizeof(NetCommandPacket)))
        {
            NetCommandPacket candidate{};
            const int        readLen = udp_.read(reinterpret_cast<uint8_t*>(&candidate), sizeof(candidate));
            if (readLen == static_cast<int>(sizeof(candidate)) && candidate.magic0 == 'R' && candidate.magic1 == 'C' &&
                candidate.version == 2)
            {
                const uint8_t expected =
                    computeXorBytes(reinterpret_cast<const uint8_t*>(&candidate), sizeof(candidate) - 1);
                if (candidate.checksum == expected)
                {
                    peerIp_         = udp_.remoteIP();
                    peerPort_       = udp_.remotePort();
                    hasPeer_        = true;
                    lastPeerSeenMs_ = millis();
                    lastSeqAck_     = candidate.seq;
                    outCmd          = candidate;
                    gotValid        = true;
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

void FastUdpLink::sendTelemetry(NetTelemetryPacket& pkt)
{
    if (!hasActivePeer() || (WiFi.status() != WL_CONNECTED && !apFallbackStarted_)) return;
    pkt.seqAck   = lastSeqAck_;
    pkt.wifiRssi = (WiFi.status() == WL_CONNECTED) ? static_cast<int8_t>(WiFi.RSSI()) : 0;
    pkt.checksum = computeXorBytes(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

    udp_.beginPacket(peerIp_, peerPort_);
    udp_.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    udp_.endPacket();
}

void FastUdpLink::pushLidarPoint(const ScanPoint& pt, unsigned long now)
{
    if (pt.newRotation)
    {
        if (sync_ && count_ >= 24 && hasActivePeer())
        {
            ++scanId_;
            readyId_      = scanId_;
            readyStartMs_ = scanStartMs_;
            readyEndMs_   = now;
            readyCount_   = count_;
            activeBufIdx_ ^= 1; // Swap double buffer in O(1) without blocking UART!
            hasReadyScan_ = true;
        }
        sync_        = true;
        count_       = 0;
        scanStartMs_ = now;
    }

    if (sync_ && pt.distanceMm > 0.0f && pt.quality >= 6 && count_ < MAX_SCAN_POINTS)
    {
        const uint32_t aQ6                = static_cast<uint32_t>(std::lround(pt.angleDeg * 64.0f)) % (360u * 64u);
        const float    clampedMm          = pt.distanceMm > 16000.0f ? 16000.0f : pt.distanceMm;
        const uint16_t dQ2                = static_cast<uint16_t>(std::lround(clampedMm * 4.0f));
        scanBuf_[activeBufIdx_][count_++] = {static_cast<uint16_t>(aQ6), dQ2};
    }
}

void FastUdpLink::flushPendingScan()
{
    if (!hasReadyScan_) return;
    hasReadyScan_ = false;
    if (!hasActivePeer() || (WiFi.status() != WL_CONNECTED && !apFallbackStarted_)) return;

    const PackedScanSample* txSamples   = scanBuf_[activeBufIdx_ ^ 1];
    const size_t            totalPts    = readyCount_;
    const uint8_t           totalChunks = static_cast<uint8_t>((totalPts + MAX_CHUNK_POINTS - 1) / MAX_CHUNK_POINTS);
    uint8_t                 packetBuf[sizeof(NetScanChunkHeader) + MAX_CHUNK_POINTS * sizeof(PackedScanSample)];

    for (uint8_t c = 0; c < totalChunks; ++c)
    {
        const size_t   offset = static_cast<size_t>(c) * MAX_CHUNK_POINTS;
        const size_t   rem    = totalPts - offset;
        const uint16_t n      = static_cast<uint16_t>(rem > MAX_CHUNK_POINTS ? MAX_CHUNK_POINTS : rem);

        NetScanChunkHeader hdr{};
        hdr.chunkIndex  = c;
        hdr.chunkCount  = totalChunks;
        hdr.scanId      = readyId_;
        hdr.scanStartMs = readyStartMs_;
        hdr.scanEndMs   = readyEndMs_;
        hdr.pointCount  = n;
        hdr.checksum    = 0;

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

void FastUdpLink::printStatus() const
{
    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.printf(" | STA=%s:%u (RSSI=%ddBm)", WiFi.localIP().toString().c_str(), UDP_PORT, WiFi.RSSI());
    }
    else if (apFallbackStarted_)
    {
        Serial.printf(" | AP=%s (%s:%u)", AP_SSID, WiFi.softAPIP().toString().c_str(), UDP_PORT);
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
