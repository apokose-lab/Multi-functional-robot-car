#include "LidarSectors.h"

#include <cmath>

namespace
{
    void updateNearest(float& nearestMm, float gapMm)
    {
        const float clearanceMm = gapMm > 0.0f ? gapMm : 0.0f;
        if (clearanceMm < nearestMm)
        {
            nearestMm = clearanceMm;
        }
    }
}

LidarSectorAccumulator::LidarSectorAccumulator(LidarChassisGeometry geometry)
    : geometry(geometry)
{
}

bool LidarSectorAccumulator::push(const ScanPoint& point, LidarSectors& completed)
{
    const bool rotationCompleted = point.newRotation && collecting;

    if (point.newRotation)
    {
        if (rotationCompleted)
        {
            completed = current;
        }

        current = LidarSectors{};
        collecting = true;
    }

    if (!collecting || point.distanceMm <= 0.0f || point.quality < 6)
    {
        return rotationCompleted;
    }

    constexpr float degreesToRadians = 0.01745329252f;
    const float angle = (point.angleDeg - geometry.forwardAngleDeg) * degreesToRadians;
    const float x = geometry.lidarForwardMm + point.distanceMm * std::cos(angle);
    // C1 angles grow clockwise; in robot coordinates +X is forward and +Y is left.
    const float y = geometry.lidarLeftMm - point.distanceMm * std::sin(angle);

    const float halfLength = geometry.lengthMm * 0.5f;
    const float halfWidth = geometry.widthMm * 0.5f;

    // Ignore returns inside the robot's own chassis footprint (wires, mounts, robotic arm base)
    if (std::fabs(x) <= halfLength + 10.0f && std::fabs(y) <= halfWidth + 10.0f)
    {
        return rotationCompleted;
    }

    ++current.validPoints;

    const float corridorHalfWidth = halfWidth + geometry.marginMm;
    const float corridorHalfLength = halfLength + geometry.marginMm;

    // Front corridor (ONLY x > halfLength! Obstacles behind NEVER affect frontMm!)
    if (x > halfLength && std::fabs(y) <= corridorHalfWidth)
    {
        updateNearest(current.frontMm, x - halfLength);
    }
    // Back corridor (ONLY x < -halfLength! Used strictly when reversing vx < 0)
    else if (x < -halfLength && std::fabs(y) <= corridorHalfWidth)
    {
        updateNearest(current.backMm, -x - halfLength);
    }

    // Left & Right strafe corridors (strictly within chassis length, excluding rear obstacles)
    if (x >= -halfLength && x <= corridorHalfLength)
    {
        if (y > halfWidth)
        {
            updateNearest(current.leftMm, y - halfWidth);
        }
        else if (y < -halfWidth)
        {
            updateNearest(current.rightMm, -y - halfWidth);
        }
    }

    // In-place rotation clearance outside both the chassis corner circle and the protruding arm sweep circle
    const float cornerRadius = std::hypot(halfLength, halfWidth);
    const float armRadius = (geometry.frontArmOverhangMm > 0.0f)
        ? std::max(cornerRadius, std::hypot(halfLength + geometry.frontArmOverhangMm, geometry.armHalfWidthMm))
        : cornerRadius;
    const float radialDist = std::hypot(x, y);
    updateNearest(current.spinMm, radialDist - cornerRadius);
    updateNearest(current.armSpinMm, radialDist - armRadius);

    return rotationCompleted;
}
