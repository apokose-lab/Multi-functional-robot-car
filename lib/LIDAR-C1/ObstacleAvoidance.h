#pragma once

#include "LidarSectors.h"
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
    SAFETY_BLOCK_SPIN  = 1 << 4
};

struct DirectionalClearances
{
    float frontMm            = LidarSectors::OPEN_MM;
    float backMm             = LidarSectors::OPEN_MM;
    float leftMm             = LidarSectors::OPEN_MM;
    float rightMm            = LidarSectors::OPEN_MM;
    float spinMm             = LidarSectors::OPEN_MM;
    float armSpinMm          = LidarSectors::OPEN_MM; // Swept turn clearance including front arm overhang
    float frontArmOverhangMm = 0.0f;                  // Forward arm protrusion beyond front chassis edge (mm)
};

// Convert edge gaps from face-mounted sonar to distance beyond the swept corner circle.
inline float sonarSpinGap(float front, float left, float right, float length, float width)
{
    const float radius = std::hypot(length * 0.5f, width * 0.5f);
    const float nearest = std::min(length * 0.5f + front, width * 0.5f + std::min(left, right));
    return std::max(0.0f, nearest - radius);
}

// Convert edge gaps from face-mounted sonar to distance beyond the protruding arm's swept turn circle.
inline float sonarArmSpinGap(float front, float left, float right,
                             float length, float width,
                             float frontArmOverhangMm, float armHalfWidthMm = 65.0f)
{
    const float chassisRadius = std::hypot(length * 0.5f, width * 0.5f);
    const float radius = (frontArmOverhangMm > 0.0f)
        ? std::max(chassisRadius, std::hypot(length * 0.5f + frontArmOverhangMm, armHalfWidthMm))
        : chassisRadius;
    const float nearest = std::min(length * 0.5f + front, width * 0.5f + std::min(left, right));
    return std::max(0.0f, nearest - radius);
}

inline void applyProximitySlowdown(int16_t& vx, int16_t& vy,
                                   const DirectionalClearances& c,
                                   bool closeApproachMode = false)
{
    if (closeApproachMode) return;

    // Smooth linear deceleration zone ahead (scales automatically with protruding front arm overhang!)
    const float frontStop = std::max(220.0f, c.frontArmOverhangMm + 140.0f);
    const float frontSlow = frontStop + 360.0f;
    if (vx > 0 && c.frontMm > frontStop && c.frontMm < frontSlow)
    {
        const float ratio = (c.frontMm - frontStop) / (frontSlow - frontStop);
        const int16_t cap = static_cast<int16_t>(50.0f + ratio * 125.0f);
        if (vx > cap) vx = cap;
    }
    else if (vx < 0 && c.backMm > 180.0f && c.backMm < 420.0f)
    {
        const float ratio = (c.backMm - 180.0f) / (420.0f - 180.0f);
        const int16_t cap = static_cast<int16_t>(50.0f + ratio * 115.0f);
        if (-vx > cap) vx = -cap;
    }

    // Slow forward speed when grazing close to a low side obstacle (< 180 mm)
    if (vx > 0 && (c.leftMm < 180.0f || c.rightMm < 180.0f))
    {
        if (vx > 58) vx = 58;
    }

    if (vy > 0 && c.leftMm > 190.0f && c.leftMm < 420.0f)
    {
        const float ratio = (c.leftMm - 190.0f) / (420.0f - 190.0f);
        const int16_t cap = static_cast<int16_t>(55.0f + ratio * 115.0f);
        if (vy > cap) vy = cap;
    }
    else if (vy < 0 && c.rightMm > 190.0f && c.rightMm < 420.0f)
    {
        const float ratio = (c.rightMm - 190.0f) / (420.0f - 190.0f);
        const int16_t cap = static_cast<int16_t>(55.0f + ratio * 115.0f);
        if (-vy > cap) vy = -cap;
    }
}

inline uint8_t evaluateDirectionalSafety(int16_t vx, int16_t vy, int16_t omega,
                                         const DirectionalClearances& c,
                                         bool closeApproachMode = false)
{
    const float cruiseFrontStopMm = std::max(220.0f, c.frontArmOverhangMm + 140.0f);
    const float frontStopMm = closeApproachMode ? 105.0f : cruiseFrontStopMm;
    const float backStopMm  = 180.0f;
    const float sideStopMm  = closeApproachMode ? 115.0f : 190.0f;
    const float spinStopMm  = 20.0f;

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
    // During normal cruising, protect the full protruding arm sweep radius; during fine close-approach
    // alignment (small yaw nudges facing the paper), check the chassis corner circle.
    const float effectiveSpinMm = (!closeApproachMode && c.frontArmOverhangMm > 0.0f)
                                      ? std::min(c.spinMm, c.armSpinMm)
                                      : c.spinMm;
    if (vx == 0 && vy == 0 && omega != 0 && effectiveSpinMm <= spinStopMm)
    {
        blocked |= SAFETY_BLOCK_SPIN;
    }

    return blocked;
}
