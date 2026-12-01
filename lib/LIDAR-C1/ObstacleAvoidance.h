#pragma once

#include "LidarSectors.h"
#include <cstdint>
#include <algorithm>
#include <cmath>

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

    // Smooth linear deceleration zone (190..480 mm ahead) so robot slows to ~8 cm/s before stopping!
    if (vx > 0 && c.frontMm > 190.0f && c.frontMm < 480.0f)
    {
        const float ratio = (c.frontMm - 190.0f) / (480.0f - 190.0f);
        const int16_t cap = static_cast<int16_t>(52.0f + ratio * 125.0f);
        if (vx > cap) vx = cap;
    }
    else if (vx < 0 && c.backMm > 170.0f && c.backMm < 400.0f)
    {
        const float ratio = (c.backMm - 170.0f) / (400.0f - 170.0f);
        const int16_t cap = static_cast<int16_t>(52.0f + ratio * 115.0f);
        if (-vx > cap) vx = -cap;
    }

    // Slow forward speed if grazing close to a low side obstacle (< 140 mm)
    if (vx > 0 && (c.leftMm < 140.0f || c.rightMm < 140.0f))
    {
        if (vx > 60) vx = 60;
    }

    if (vy > 0 && c.leftMm > 165.0f && c.leftMm < 380.0f)
    {
        const float ratio = (c.leftMm - 165.0f) / (380.0f - 165.0f);
        const int16_t cap = static_cast<int16_t>(58.0f + ratio * 115.0f);
        if (vy > cap) vy = cap;
    }
    else if (vy < 0 && c.rightMm > 165.0f && c.rightMm < 380.0f)
    {
        const float ratio = (c.rightMm - 165.0f) / (380.0f - 165.0f);
        const int16_t cap = static_cast<int16_t>(58.0f + ratio * 115.0f);
        if (-vy > cap) vy = -cap;
    }
}

inline uint8_t evaluateDirectionalSafety(int16_t vx, int16_t vy, int16_t omega,
                                         const DirectionalClearances& c,
                                         bool closeApproachMode = false)
{
    const float frontStopMm = closeApproachMode ? 105.0f : 190.0f;
    const float backStopMm  = 170.0f;
    const float sideStopMm  = closeApproachMode ? 115.0f : 165.0f;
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
    if (omega != 0 && c.spinMm <= spinStopMm)
    {
        blocked |= SAFETY_BLOCK_SPIN;
    }

    return blocked;
}
