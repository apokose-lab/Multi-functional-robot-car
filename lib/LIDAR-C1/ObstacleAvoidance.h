#pragma once

#include "LidarSectors.h"
#include <cstdint>

enum SafetyBlockBits : uint8_t
{
    SAFETY_CLEAR       = 0,
    SAFETY_BLOCK_FRONT = 1 << 0,
    SAFETY_BLOCK_BACK  = 1 << 1,
    SAFETY_BLOCK_LEFT  = 1 << 2,
    SAFETY_BLOCK_RIGHT = 1 << 3,
    SAFETY_BLOCK_SPIN  = 1 << 4
};

struct DirectionalClearances
{
    float frontMm = LidarSectors::OPEN_MM;
    float backMm  = LidarSectors::OPEN_MM;
    float leftMm  = LidarSectors::OPEN_MM;
    float rightMm = LidarSectors::OPEN_MM;
    float spinMm  = LidarSectors::OPEN_MM;
};

/**
 * @brief Evaluates ONLY the directions into which the robot is actually moving!
 *        - Rear obstacles NEVER block forward motion (vx > 0) or strafing!
 *        - Open space (> 200 cm ultrasonic / no LiDAR hit) is treated as CLEAR, never Unknown!
 *        - Pure in-place rotation checks only tight corner spin clearance (~45 mm), so the
 *          robot can turn freely next to walls without getting stuck.
 */
inline void applyProximitySlowdown(int16_t& vx, int16_t& vy,
                                   const DirectionalClearances& c,
                                   bool closeApproachMode = false)
{
    if (closeApproachMode) return;

    // Smooth linear deceleration zone (310..560 mm ahead) so robot brakes gently before stopping!
    if (vx > 0 && c.frontMm > 310.0f && c.frontMm < 560.0f)
    {
        const float ratio = (c.frontMm - 310.0f) / (560.0f - 310.0f);
        const int16_t cap = static_cast<int16_t>(60.0f + ratio * 120.0f);
        if (vx > cap) vx = cap;
    }
    else if (vx < 0 && c.backMm > 220.0f && c.backMm < 440.0f)
    {
        const float ratio = (c.backMm - 220.0f) / (440.0f - 220.0f);
        const int16_t cap = static_cast<int16_t>(60.0f + ratio * 110.0f);
        if (-vx > cap) vx = -cap;
    }

    if (vy > 0 && c.leftMm > 240.0f && c.leftMm < 440.0f)
    {
        const float ratio = (c.leftMm - 240.0f) / (440.0f - 240.0f);
        const int16_t cap = static_cast<int16_t>(65.0f + ratio * 110.0f);
        if (vy > cap) vy = cap;
    }
    else if (vy < 0 && c.rightMm > 240.0f && c.rightMm < 440.0f)
    {
        const float ratio = (c.rightMm - 240.0f) / (440.0f - 240.0f);
        const int16_t cap = static_cast<int16_t>(65.0f + ratio * 110.0f);
        if (-vy > cap) vy = -cap;
    }
}

inline uint8_t evaluateDirectionalSafety(int16_t vx, int16_t vy, int16_t omega,
                                         const DirectionalClearances& c,
                                         bool closeApproachMode = false)
{
    const float frontStopMm = closeApproachMode ? 120.0f : 310.0f;
    const float backStopMm  = 220.0f;
    const float sideStopMm  = closeApproachMode ? 140.0f : 240.0f;
    const float spinStopMm  = 50.0f;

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
    if (vx == 0 && vy == 0 && omega != 0 && c.spinMm <= spinStopMm)
    {
        blocked |= SAFETY_BLOCK_SPIN;
    }

    return blocked;
}
