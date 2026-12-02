#pragma once

#include "LidarC1Protocol.h"

struct LidarSectors
{
    static constexpr float OPEN_MM = 9999.0f;

    // Clearances measured outward from the physical chassis edges (mm).
    // If no LiDAR ray hits inside a sector during a valid rotation, it defaults to OPEN_MM (clear),
    // NEVER to "unknown/blocked"!
    float frontMm = OPEN_MM;
    float backMm = OPEN_MM;
    float leftMm = OPEN_MM;
    float rightMm = OPEN_MM;
    float spinMm = OPEN_MM;    // Clearance outside the spinning corner circle of the chassis
    float armSpinMm = OPEN_MM; // Clearance outside the swept circle including protruding front arm
    unsigned int validPoints = 0;
};

struct LidarChassisGeometry
{
    float lengthMm;                 // Front-to-back chassis length (e.g. 250 mm)
    float widthMm;                  // Left-to-right chassis width (e.g. 200 mm)
    float marginMm;                 // Lateral safety margin added to corridor width (e.g. 25 mm)
    float lidarForwardMm;           // LiDAR offset forward from chassis center (mm)
    float lidarLeftMm;              // LiDAR offset left from chassis center (mm)
    float forwardAngleDeg;          // Raw C1 angle (deg) pointing toward robot +X (front)
    float frontArmOverhangMm = 0.0f; // Forward arm/gripper protrusion beyond front chassis edge (e.g. 150 mm)
    float armHalfWidthMm     = 65.0f; // Half-width of protruding arm/gripper assembly (mm)
};

class LidarSectorAccumulator
{
public:
    explicit LidarSectorAccumulator(LidarChassisGeometry geometry);
    void setForwardAngleDeg(float deg) { geometry.forwardAngleDeg = deg; }
    float forwardAngleDeg() const { return geometry.forwardAngleDeg; }
    bool push(const ScanPoint& point, LidarSectors& completed);

private:
    LidarChassisGeometry geometry;
    bool collecting = false;
    LidarSectors current{};
};
