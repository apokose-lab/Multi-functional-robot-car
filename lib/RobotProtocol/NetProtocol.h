#pragma once

/**
 * @file NetProtocol.h
 * @brief UDP wire format between the ESP32-S3 Brain and PC Mission Control (port 8888).
 *
 * Single source of truth for both sides: src/ESP32_Brain/FastUdpLink.h and
 * pc-controller/UdpAndWebServer.h include this file. It must stay free of Arduino
 * headers so the PC (MSVC/GCC/Clang) and the native unit tests can compile it.
 * Every packet is packed to 1 byte and ends with an XOR checksum of all preceding bytes.
 */

#include <cstddef>
#include <cstdint>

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

// Value of NetCommandPacket::armAction. The packet field stays uint8_t (wire format).
enum class NetArmAction : uint8_t
{
    Clear = 0, // Reset armStatus to Idle; leaves MODE_ARM_ACTION
    Pick  = 1,
    Drop  = 2,
    Park  = 3,
    Open  = 4, // Open gripper
    Close = 5, // Close gripper
    Ready = 6,
    Relax = 7 // De-energise all servos
};

// Value of NetTelemetryPacket::armStatus. The packet field stays uint8_t (wire format).
enum class NetArmStatus : uint8_t
{
    Idle     = 0,
    Busy     = 1,
    DoneOk   = 2,
    DoneFail = 3
};

#pragma pack(push, 1)

// PC -> Brain ('R','C').
struct NetCommandPacket
{
    uint8_t  magic0  = 'R';
    uint8_t  magic1  = 'C';
    uint8_t  version = 2;
    uint8_t  cmdType = 0; // NetCmdType
    uint32_t seq     = 0;
    // DRIVE uses vx/vy; ARM uses the same two bytes as distance/height in mm.
    union
    {
        int16_t vx = 0;
        int16_t armDistanceMm;
    };
    union
    {
        int16_t vy = 0;
        int16_t armHeightMm;
    };
    int16_t omega            = 0;
    uint8_t pidMode          = 0;
    uint8_t flags            = 0; // NetCmdFlags
    int16_t lidarOffsetDeg10 = 0;
    uint8_t armAction        = 0; // NetArmAction
    uint8_t checksum         = 0;
};

// Brain -> PC ('R','T'), 25 Hz.
struct NetTelemetryPacket
{
    uint8_t  magic0      = 'R';
    uint8_t  magic1      = 'T';
    uint8_t  version     = 2;
    uint8_t  robotState  = 0;
    uint32_t seqAck      = 0;
    uint32_t uptimeMs    = 0;
    uint8_t  safetyFlags = 0; // SafetyBlockBits (lib/Safety/ObstacleAvoidance.h)
    uint8_t  pidMode     = 0;
    uint8_t  driverAlive = 0;
    int8_t   wifiRssi    = 0;
    int16_t  wheelRpm[4]{};
    int16_t  wheelPwm[4]{};
    int8_t   encSign[4]{1, 1, 1, 1};
    uint16_t usMm[3]{};
    uint16_t lidarSectorMm[5]{};
    uint16_t lidarHz10 = 0;
    uint8_t  armStatus = 0; // NetArmStatus
    uint8_t  checksum  = 0;
};

// One LiDAR point inside a scan chunk.
struct PackedScanSample
{
    uint16_t angleQ6;    // degrees * 64
    uint16_t distanceQ2; // millimetres * 4
};

// Brain -> PC ('R','S'): header followed by pointCount PackedScanSample entries.
// The checksum covers the header (with checksum = 0) and all samples.
struct NetScanChunkHeader
{
    uint8_t  magic0      = 'R';
    uint8_t  magic1      = 'S';
    uint8_t  chunkIndex  = 0;
    uint8_t  chunkCount  = 1;
    uint32_t scanId      = 0;
    uint32_t scanStartMs = 0;
    uint32_t scanEndMs   = 0;
    uint16_t pointCount  = 0;
    uint8_t  reserved    = 0;
    uint8_t  checksum    = 0;
};

#pragma pack(pop)

static_assert(sizeof(NetCommandPacket) == 20, "NetCommandPacket wire size changed");
static_assert(sizeof(NetTelemetryPacket) == 56, "NetTelemetryPacket wire size changed");
static_assert(sizeof(PackedScanSample) == 4, "PackedScanSample wire size changed");
static_assert(sizeof(NetScanChunkHeader) == 20, "NetScanChunkHeader wire size changed");

inline uint8_t computeXorBytes(const uint8_t* data, size_t len)
{
    uint8_t x = 0;
    for (size_t i = 0; i < len; ++i) x ^= data[i];
    return x;
}
