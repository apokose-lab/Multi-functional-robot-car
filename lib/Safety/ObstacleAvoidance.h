#pragma once

// Directional obstacle-safety rules shared by the ESP32-S3 Brain and the PC simulator/tests.
// Host-compilable; depends on LidarSectors.h (lib/LIDAR-C1) and RobotConstants.h.

#include "LidarSectors.h"
#include "RobotConstants.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

enum SafetyBlockBits : uint8_t
{
    SAFETY_CLEAR       = 0,
    SAFETY_BLOCK_FRONT = 1 << 0,
    SAFETY_BLOCK_BACK  = 1 << 1,
    SAFETY_BLOCK_LEFT  = 1 << 2,
    SAFETY_BLOCK_RIGHT = 1 << 3,
    SAFETY_BLOCK_SPIN  = 1 << 4,
    SAFETY_LIDAR_STALE = 1 << 5  // Set by the Brain when no LiDAR scan arrived recently; not returned by evaluateDirectionalSafety()
};

struct DirectionalClearances
{
    float frontMm = LidarSectors::OPEN_MM;
    float backMm  = LidarSectors::OPEN_MM;
    float leftMm  = LidarSectors::OPEN_MM;
    float rightMm = LidarSectors::OPEN_MM;
    float spinMm  = LidarSectors::OPEN_MM;
};

// Convert edge gaps from face-mounted sonar to distance beyond the swept corner circle.
inline float sonarSpinGap(float front, float left, float right, float length, float width)
{
    const float radius = std::hypot(length * 0.5f, width * 0.5f);
    const float nearest = std::min(length * 0.5f + front, width * 0.5f + std::min(left, right));
    return std::max(0.0f, nearest - radius);
}

inline void applyProximitySlowdown(int16_t& vx, int16_t& vy,
                                   const DirectionalClearances& c,
                                   bool closeApproachMode = false)
{
    if (closeApproachMode) return;

    using namespace RobotConstants;
    // Linear deceleration zone ahead (stop distance .. slowdown start) so the robot slows before stopping
    if (vx > 0 && c.frontMm > SAFETY_FRONT_STOP_MM && c.frontMm < SAFETY_FRONT_SLOWDOWN_START_MM)
    {
        const float ratio = (c.frontMm - SAFETY_FRONT_STOP_MM) / (SAFETY_FRONT_SLOWDOWN_START_MM - SAFETY_FRONT_STOP_MM);
        const int16_t cap = static_cast<int16_t>(50.0f + ratio * 125.0f);
        if (vx > cap) vx = cap;
    }
    else if (vx < 0 && c.backMm > SAFETY_BACK_STOP_MM && c.backMm < SAFETY_REAR_SIDE_SLOWDOWN_START_MM)
    {
        const float ratio = (c.backMm - SAFETY_BACK_STOP_MM) / (SAFETY_REAR_SIDE_SLOWDOWN_START_MM - SAFETY_BACK_STOP_MM);
        const int16_t cap = static_cast<int16_t>(50.0f + ratio * 115.0f);
        if (-vx > cap) vx = -cap;
    }

    // Slow forward speed when grazing close to a low side obstacle
    if (vx > 0 && (c.leftMm < SAFETY_SIDE_GRAZE_MM || c.rightMm < SAFETY_SIDE_GRAZE_MM))
    {
        if (vx > 58) vx = 58;
    }

    if (vy > 0 && c.leftMm > SAFETY_SIDE_STOP_MM && c.leftMm < SAFETY_REAR_SIDE_SLOWDOWN_START_MM)
    {
        const float ratio = (c.leftMm - SAFETY_SIDE_STOP_MM) / (SAFETY_REAR_SIDE_SLOWDOWN_START_MM - SAFETY_SIDE_STOP_MM);
        const int16_t cap = static_cast<int16_t>(55.0f + ratio * 115.0f);
        if (vy > cap) vy = cap;
    }
    else if (vy < 0 && c.rightMm > SAFETY_SIDE_STOP_MM && c.rightMm < SAFETY_REAR_SIDE_SLOWDOWN_START_MM)
    {
        const float ratio = (c.rightMm - SAFETY_SIDE_STOP_MM) / (SAFETY_REAR_SIDE_SLOWDOWN_START_MM - SAFETY_SIDE_STOP_MM);
        const int16_t cap = static_cast<int16_t>(55.0f + ratio * 115.0f);
        if (-vy > cap) vy = -cap;
    }
}

inline uint8_t evaluateDirectionalSafety(int16_t vx, int16_t vy, int16_t omega,
                                         const DirectionalClearances& c,
                                         bool closeApproachMode = false)
{
    using namespace RobotConstants;
    const float frontStopMm = closeApproachMode ? SAFETY_FRONT_STOP_CLOSE_MM : SAFETY_FRONT_STOP_MM;
    const float backStopMm  = SAFETY_BACK_STOP_MM;
    const float sideStopMm  = closeApproachMode ? SAFETY_SIDE_STOP_CLOSE_MM : SAFETY_SIDE_STOP_MM;
    const float spinStopMm  = SAFETY_SPIN_STOP_MM;

    uint8_t blocked = SAFETY_CLEAR;

    if (vx > 0 && c.frontMm <= frontStopMm)
    {
        blocked |= SAFETY_BLOCK_FRONT;
    }
    if (vx < 0 && c.backMm <= backStopMm)
    {
        blocked |= SAFETY_BLOCK_BACK;
    }
    if (vy > 0 && c.leftMm <= sideStopMm)
    {
        blocked |= SAFETY_BLOCK_LEFT;
    }
    if (vy < 0 && c.rightMm <= sideStopMm)
    {
        blocked |= SAFETY_BLOCK_RIGHT;
    }
    // Check tight corner spin clearance ONLY on pure in-place rotation so steering never locks!
    if (vx == 0 && vy == 0 && omega != 0 && c.spinMm <= spinStopMm)
    {
        blocked |= SAFETY_BLOCK_SPIN;
    }

    return blocked;
}
