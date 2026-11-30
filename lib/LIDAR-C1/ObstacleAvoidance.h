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
inline uint8_t evaluateDirectionalSafety(int16_t vx, int16_t vy, int16_t omega,
                                         const DirectionalClearances& c,
                                         bool closeApproachMode = false)
{
    const float frontStopMm = closeApproachMode ? 90.0f  : 220.0f;
    const float backStopMm  = 180.0f;
    const float sideStopMm  = closeApproachMode ? 110.0f : 180.0f;
    const float spinStopMm  = 45.0f;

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
