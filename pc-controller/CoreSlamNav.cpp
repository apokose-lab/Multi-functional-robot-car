#include "CoreSlamNav.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>

namespace rc
{

FastSlam2D::FastSlam2D()
    : evidence_(TOTAL_CELLS, 0),
      usObstacle_(TOTAL_CELLS, 0),
      cellFlags_(TOTAL_CELLS, 0),
      likelihood_(TOTAL_CELLS, 0.0f),
      clearanceMm_(TOTAL_CELLS, 9999.0f)
{
}

void FastSlam2D::reset(Pose2D initialPose)
{
    std::fill(evidence_.begin(), evidence_.end(), 0);
    std::fill(usObstacle_.begin(), usObstacle_.end(), 0);
    std::fill(cellFlags_.begin(), cellFlags_.end(), 0);
    for (auto& pending : pendingSonar_) pending = {-1,-1};
    std::fill(likelihood_.begin(), likelihood_.end(), 0.0f);
    std::fill(clearanceMm_.begin(), clearanceMm_.end(), 9999.0f);
    currentPose_ = initialPose;
    odomAccum_ = {};
    lastAcceptedPose_ = initialPose;
    initialized_ = false;
    lost_ = false;
    hasLastPose_ = false;
    hadWheelOdom_ = false;
    const GridCell c = worldToCell({initialPose.x, initialPose.y});
    minObsCol_ = std::max(0, c.col - 10);
    maxObsCol_ = std::min(GRID_SIZE - 1, c.col + 10);
    minObsRow_ = std::max(0, c.row - 10);
    maxObsRow_ = std::min(GRID_SIZE - 1, c.row + 10);
}

GridCell FastSlam2D::worldToCell(Vec2 pt)
{
    return {
        static_cast<int>(std::lround(pt.x / CELL_MM + CENTER)),
        static_cast<int>(std::lround(-pt.y / CELL_MM + CENTER))
    };
}

Vec2 FastSlam2D::cellToWorld(GridCell c)
{
    return {
        static_cast<double>((c.col - CENTER) * CELL_MM),
        static_cast<double>((CENTER - c.row) * CELL_MM)
    };
}

bool FastSlam2D::inBounds(GridCell c)
{
    return c.col >= 0 && c.col < GRID_SIZE && c.row >= 0 && c.row < GRID_SIZE;
}

char FastSlam2D::cellState(GridCell c) const
{
    if (!inBounds(c)) return '#';
    const int idx = cellIndex(c);
    if (evidence_[idx] >= OCC_THRESH || usObstacle_[idx] >= 10) return '#';
    if (evidence_[idx] <= -2 || (cellFlags_[idx] & FLAG_EVER_CLEARED) != 0) return '.';
    return '?';
}

bool FastSlam2D::isUltrasonicObstacle(GridCell c) const
{
    if (!inBounds(c)) return false;
    const int idx = cellIndex(c);
    return usObstacle_[idx] >= 10 && evidence_[idx] < OCC_THRESH;
}

float FastSlam2D::obstacleClearanceMm(GridCell c) const
{
    if (!inBounds(c)) return 0.0f;
    return clearanceMm_[cellIndex(c)];
}

void FastSlam2D::observedBounds(int& minCol, int& minRow, int& maxCol, int& maxRow) const
{
    minCol = minObsCol_;
    minRow = minObsRow_;
    maxCol = maxObsCol_;
    maxRow = maxObsRow_;
}

void FastSlam2D::integrateWheelOdometry(const int16_t rpm[4], double dtSec)
{
    if (dtSec <= 0.0 || dtSec > 0.5) return;

    // Guard against unplugged/broken encoders (e.g. [4, -2, 1, 0] stray noise):
    // Only integrate wheel odometry when at least 3 wheels report coherent real rotation (>= 12 RPM).
    int activeWheels = 0;
    for (int i = 0; i < 4; ++i)
    {
        if (std::abs(rpm[i]) >= 12) ++activeWheels;
    }
    if (activeWheels < 3) return;
    hadWheelOdom_ = true;

    // 58mm Mecanum wheels -> circumference = PI * 58 = 182.212 mm
    constexpr double wheelCircMm = PI * 58.0;
    constexpr double rpmToMmPerSec = wheelCircMm / 60.0;
    constexpr double turnRadiusMm = 160.0; // Lx + Ly = 16 cm

    const double v0 = rpm[0] * rpmToMmPerSec; // FL
    const double v1 = rpm[1] * rpmToMmPerSec; // FR
    const double v2 = rpm[2] * rpmToMmPerSec; // RL
    const double v3 = rpm[3] * rpmToMmPerSec; // RR

    // Forward kinematics for X-configuration Mecanum chassis
    const double vx = 0.25 * (v0 + v1 + v2 + v3);
    // Strafe rollers have ~0.88 efficiency due to roller slip
    const double vy = 0.25 * (-v0 + v1 + v2 - v3) * 0.88;
    const double omegaRad = 0.25 * (-v0 + v1 - v2 + v3) / turnRadiusMm;

    const double midYaw = odomAccum_.yaw + 0.5 * omegaRad * dtSec;
    const double c = std::cos(midYaw);
    const double s = std::sin(midYaw);
    odomAccum_.x += (vx * c - vy * s) * dtSec;
    odomAccum_.y += (vx * s + vy * c) * dtSec;
    odomAccum_.yaw = wrapAngle(odomAccum_.yaw + omegaRad * dtSec);
}

Pose2D FastSlam2D::odometryPose() const
{
    const double pc = std::cos(currentPose_.yaw);
    const double ps = std::sin(currentPose_.yaw);
    return {
        currentPose_.x + pc * odomAccum_.x - ps * odomAccum_.y,
        currentPose_.y + ps * odomAccum_.x + pc * odomAccum_.y,
        wrapAngle(currentPose_.yaw + odomAccum_.yaw)
    };
}

float FastSlam2D::sampleLikelihood(Vec2 worldPt) const
{
    const double gx = worldPt.x / CELL_MM + CENTER;
    const double gy = -worldPt.y / CELL_MM + CENTER;
    if (gx < 0.0 || gy < 0.0 || gx >= GRID_SIZE - 1 || gy >= GRID_SIZE - 1)
    {
        return 0.0f;
    }
    const int x0 = static_cast<int>(gx);
    const int y0 = static_cast<int>(gy);
    const float fx = static_cast<float>(gx - x0);
    const float fy = static_cast<float>(gy - y0);
    const int idx = y0 * GRID_SIZE + x0;
    const float top = likelihood_[idx] * (1.0f - fx) + likelihood_[idx + 1] * fx;
    const float bot = likelihood_[idx + GRID_SIZE] * (1.0f - fx) + likelihood_[idx + GRID_SIZE + 1] * fx;
    return top * (1.0f - fy) + bot * fy;
}

void FastSlam2D::clearRobotFootprint(Pose2D pose)
{
    // Clear LiDAR and sonar artifacts ONLY strictly inside the physical 250x200mm chassis interior (<= 105mm),
    // preserving adjacent side glass / obstacles at 150mm+ from robot center.
    const GridCell center = worldToCell({pose.x, pose.y});
    for (int dr = -2; dr <= 2; ++dr)
    {
        for (int dc = -2; dc <= 2; ++dc)
        {
            const GridCell cell{center.col + dc, center.row + dr};
            if (!inBounds(cell)) continue;
            const Vec2 w = cellToWorld(cell);
            if (std::hypot(w.x - pose.x, w.y - pose.y) <= 105.0)
            {
                const int idx = cellIndex(cell);
                if (evidence_[idx] > -3) evidence_[idx] = -3;
                usObstacle_[idx] = 0;
                cellFlags_[idx] = FLAG_EVER_CLEARED;
            }
        }
    }
}

void FastSlam2D::integrateUltrasonicObstacles(Pose2D pose, const uint16_t usMm[3])
{
    if (!initialized_) return;

    struct UsSensorMount
    {
        double mountFwdMm;
        double mountLeftMm;
        double dirFwd;
        double dirLeft;
        double halfSpreadMm;
    };

    static constexpr UsSensorMount mounts[3] = {
        {125.0,    0.0, 1.0,  0.0, 50.0}, // Front HC-SR04 (3-cell ~15cm beam footprint)
        {  0.0,  100.0, 0.0,  1.0, 50.0}, // Left HC-SR04
        {  0.0, -100.0, 0.0, -1.0, 50.0}  // Right HC-SR04
    };

    const double cy = std::cos(pose.yaw);
    const double sy = std::sin(pose.yaw);
    bool clearanceChanged = false;

    auto bodyToWorld = [&](double fwd, double left) -> Vec2 {
        return {
            pose.x + cy * fwd - sy * left,
            pose.y + sy * fwd + cy * left
        };
    };

    for (int ch = 0; ch < 3; ++ch)
    {
        if (usMm[ch] == UINT16_MAX) continue;
        const double dist = static_cast<double>(usMm[ch]);

        // Glass-Safe Persistence:
        // Open space or oblique specular bounce off glass (>= 1950mm) MUST NEVER erase existing
        // usObstacle_ glass cells! Only a finite measured echo behind a cell proves clear air.
        if (dist >= 1950.0)
        {
            pendingSonar_[ch] = {-1, -1};
            continue;
        }

        const auto& m = mounts[ch];
        const double latFwd  = -m.dirLeft;
        const double latLeft =  m.dirFwd;

        // 1. Decay previously marked ultrasonic cells ONLY when a finite measured echo (< 1900mm)
        // proves sound passed cleanly through that corridor and bounced off a farther wall.
        if (dist < 1900.0)
        {
            const double clearLimit = std::min(850.0, dist - 160.0);
            GridCell lastCleared[3]{{-1, -1}, {-1, -1}, {-1, -1}};
            for (double r = 40.0; r < clearLimit; r += 45.0)
            {
                for (int s = -1; s <= 1; ++s)
                {
                    const double lat = s * m.halfSpreadMm;
                    const Vec2 wp = bodyToWorld(m.mountFwdMm + m.dirFwd * r + latFwd * lat,
                                                m.mountLeftMm + m.dirLeft * r + latLeft * lat);
                    const GridCell cell = worldToCell(wp);
                    if (!inBounds(cell) || cell == lastCleared[s + 1]) continue;
                    lastCleared[s + 1] = cell;
                    const int idx = cellIndex(cell);
                    if (usObstacle_[idx] > 0)
                    {
                        const bool wasBlocked = (usObstacle_[idx] >= 10);
                        usObstacle_[idx] = (usObstacle_[idx] > 5) ? static_cast<uint8_t>(usObstacle_[idx] - 5) : 0;
                        if (usObstacle_[idx] == 0) cellFlags_[idx] &= static_cast<uint8_t>(~FLAG_LIDAR_BACKED);
                        if (wasBlocked && usObstacle_[idx] < 10) clearanceChanged = true;
                    }
                }
            }
        }

        // 2. Inject corner-bridging 3-cell low obstacle / glass barrier when <= 780 mm
        if (dist > 780.0)
        {
            pendingSonar_[ch] = {-1, -1};
            continue;
        }

        const Vec2 centerWp = bodyToWorld(m.mountFwdMm + m.dirFwd * dist,
                                          m.mountLeftMm + m.dirLeft * dist);
        const GridCell centerHit = worldToCell(centerWp);
        const GridCell previous = pendingSonar_[ch];
        pendingSonar_[ch] = centerHit;
        if (!inBounds(centerHit)) continue;

        const bool repeat = inBounds(previous) &&
                            std::abs(previous.col - centerHit.col) <= 2 &&
                            std::abs(previous.row - centerHit.row) <= 2;
        const bool alreadyMarked = usObstacle_[cellIndex(centerHit)] >= 10;
        if (!repeat && dist > 220.0 && !alreadyMarked)
        {
            continue; // Require 2-ping confirmation for moderate range to ignore stray spikes
        }

        for (int s = -1; s <= 1; ++s)
        {
            const double lat = s * m.halfSpreadMm;
            const Vec2 wp = bodyToWorld(m.mountFwdMm + m.dirFwd * dist + latFwd * lat,
                                        m.mountLeftMm + m.dirLeft * dist + latLeft * lat);
            const GridCell hit = worldToCell(wp);
            if (!inBounds(hit)) continue;

            minObsCol_ = std::min(minObsCol_, hit.col);
            maxObsCol_ = std::max(maxObsCol_, hit.col);
            minObsRow_ = std::min(minObsRow_, hit.row);
            maxObsRow_ = std::max(maxObsRow_, hit.row);

            auto& confidence = usObstacle_[cellIndex(hit)];
            const bool wasBlocked = confidence >= 10;
            confidence = wasBlocked ? static_cast<uint8_t>(std::min(22, confidence + 5)) : 18;
            if (!wasBlocked && confidence >= 10) clearanceChanged = true;

            for (int dr = -1; dr <= 1; ++dr)
            {
                for (int dc = -1; dc <= 1; ++dc)
                {
                    const GridCell nb{hit.col + dc, hit.row + dr};
                    if (inBounds(nb) && evidence_[cellIndex(nb)] >= OCC_THRESH)
                    {
                        cellFlags_[cellIndex(hit)] |= FLAG_LIDAR_BACKED;
                    }
                }
            }
        }
    }

    clearRobotFootprint(pose);
    if (clearanceChanged)
    {
        rebuildClearanceField();
    }
}

bool FastSlam2D::sonarBlocksTurn(Pose2D pose, double positionToleranceMm) const
{
    // Strict < 175 mm close-contact corner-sweep guard (cornerRadius 160.1 mm + 15 mm)
    constexpr double halfCell = CELL_MM * 0.5;
    const double guardRadius = std::hypot(125.0, 100.0) + 15.0 + positionToleranceMm;
    const GridCell origin = worldToCell({pose.x, pose.y});
    const int reach = static_cast<int>(std::ceil(guardRadius / CELL_MM)) + 1;
    for (int r = -reach; r <= reach; ++r)
        for (int c = -reach; c <= reach; ++c)
        {
            const GridCell cell{origin.col + c, origin.row + r};
            if (!inBounds(cell) || usObstacle_[cellIndex(cell)] < 10) continue;
            const Vec2 p = cellToWorld(cell);
            const double dx = std::max(0.0, std::abs(p.x - pose.x) - halfCell);
            const double dy = std::max(0.0, std::abs(p.y - pose.y) - halfCell);
            if (dx * dx + dy * dy <= guardRadius * guardRadius) return true;
        }
    return false;
}

void FastSlam2D::insertScanRays(
    const std::vector<Vec2>& localPts, Pose2D pose, bool initialSeed, bool allowOccupiedHits)
{
    thread_local std::vector<uint8_t> obs(TOTAL_CELLS, 0);
    std::fill(obs.begin(), obs.end(), 0);

    const GridCell origin = worldToCell({pose.x, pose.y});
    if (inBounds(origin))
    {
        minObsCol_ = std::min(minObsCol_, origin.col);
        maxObsCol_ = std::max(maxObsCol_, origin.col);
        minObsRow_ = std::min(minObsRow_, origin.row);
        maxObsRow_ = std::max(maxObsRow_, origin.row);
    }

    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);

    for (const Vec2& p : localPts)
    {
        const Vec2 worldHit{pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y};
        const double range = std::hypot(p.x, p.y);
        const bool isMaxRangeClear = (range >= 11500.0);
        const GridCell end = worldToCell(worldHit);

        GridCell cur = origin;
        const int dx = std::abs(end.col - cur.col);
        const int dy = -std::abs(end.row - cur.row);
        const int sx = end.col > cur.col ? 1 : -1;
        const int sy = end.row > cur.row ? 1 : -1;
        int err = dx + dy;

        while (inBounds(cur))
        {
            minObsCol_ = std::min(minObsCol_, cur.col);
            maxObsCol_ = std::max(maxObsCol_, cur.col);
            minObsRow_ = std::min(minObsRow_, cur.row);
            maxObsRow_ = std::max(maxObsRow_, cur.row);

            const int idx = cellIndex(cur);
            if (cur == end)
            {
                obs[idx] = isMaxRangeClear ? 1 : 3; // 3 = Solid Hit, 1 = Open Pass-Through
                break;
            }
            if (!isMaxRangeClear && std::abs(end.col - cur.col) <= 1 && std::abs(end.row - cur.row) <= 1)
            {
                if (obs[idx] == 0) obs[idx] = 2; // Near-endpoint guard (prevents eroding wall faces)
            }
            else if (obs[idx] < 2)
            {
                obs[idx] = 1; // True pass-through ray shooting well past this cell
            }

            const int e2 = 2 * err;
            if (e2 >= dy) { err += dy; cur.col += sx; }
            if (e2 <= dx) { err += dx; cur.row += sy; }
        }
    }

    for (int r = minObsRow_; r <= maxObsRow_; ++r)
    {
        for (int col = minObsCol_; col <= maxObsCol_; ++col)
        {
            const int idx = r * GRID_SIZE + col;
            if (obs[idx] == 3)
            {
                if (allowOccupiedHits)
                {
                    const int inc = initialSeed ? 8 : 5;
                    evidence_[idx] = static_cast<int8_t>(std::min<int>(OCC_MAX, evidence_[idx] + inc));
                    if (evidence_[idx] >= OCC_THRESH)
                    {
                        for (int dr = -1; dr <= 1; ++dr)
                        {
                            const int nr = r + dr;
                            if (nr < 0 || nr >= GRID_SIZE) continue;
                            for (int dc = -1; dc <= 1; ++dc)
                            {
                                const int nc = col + dc;
                                if (nc < 0 || nc >= GRID_SIZE) continue;
                                cellFlags_[nr * GRID_SIZE + nc] |= FLAG_LIDAR_BACKED;
                            }
                        }
                    }
                }
            }
            else if (obs[idx] == 1)
            {
                // Fast dynamic clearing: rays passing cleanly past a vacated obstacle clear it in 2-3 scans
                cellFlags_[idx] |= FLAG_EVER_CLEARED;
                evidence_[idx] = static_cast<int8_t>(std::max<int>(FREE_MIN, evidence_[idx] - 5));
                if ((cellFlags_[idx] & FLAG_LIDAR_BACKED) != 0)
                {
                    usObstacle_[idx] = (usObstacle_[idx] > 12) ? static_cast<uint8_t>(usObstacle_[idx] - 12) : 0;
                    if (usObstacle_[idx] == 0 && evidence_[idx] < OCC_THRESH)
                    {
                        cellFlags_[idx] &= static_cast<uint8_t>(~FLAG_LIDAR_BACKED);
                    }
                }
            }
            else if (obs[idx] == 2 && evidence_[idx] < OCC_THRESH)
            {
                cellFlags_[idx] |= FLAG_EVER_CLEARED;
                evidence_[idx] = static_cast<int8_t>(std::max<int>(FREE_MIN, evidence_[idx] - 2));
            }
        }
    }

    clearRobotFootprint(pose);
    updateLikelihoodAndClearance();
}

void FastSlam2D::updateLikelihoodAndClearance()
{
    constexpr int R = 3;
    static const auto gaussKernel = [] {
        std::array<std::array<float, 2 * R + 1>, 2 * R + 1> k{};
        constexpr double sigma = 1.3;
        for (int y = -R; y <= R; ++y)
            for (int x = -R; x <= R; ++x)
                k[y + R][x + R] = static_cast<float>(std::exp(-(x * x + y * y) / (2.0 * sigma * sigma)));
        return k;
    }();

    const int r0 = std::max(0, minObsRow_ - R - 1);
    const int r1 = std::min(GRID_SIZE - 1, maxObsRow_ + R + 1);
    const int c0 = std::max(0, minObsCol_ - R - 1);
    const int c1 = std::min(GRID_SIZE - 1, maxObsCol_ + R + 1);

    for (int r = r0; r <= r1; ++r)
    {
        std::fill(likelihood_.begin() + r * GRID_SIZE + c0,
                  likelihood_.begin() + r * GRID_SIZE + c1 + 1, 0.0f);
    }

    for (int r = minObsRow_; r <= maxObsRow_; ++r)
    {
        for (int c = minObsCol_; c <= maxObsCol_; ++c)
        {
            const int idx = r * GRID_SIZE + c;
            // LiDAR scan-matching likelihood uses confirmed LiDAR-visible walls (evidence_ >= OCC_THRESH)
            if (evidence_[idx] >= OCC_THRESH)
            {
                for (int dy = -R; dy <= R; ++dy)
                {
                    const int nr = r + dy;
                    if (nr < 0 || nr >= GRID_SIZE) continue;
                    for (int dx = -R; dx <= R; ++dx)
                    {
                        const int nc = c + dx;
                        if (nc < 0 || nc >= GRID_SIZE) continue;
                        float& lk = likelihood_[nr * GRID_SIZE + nc];
                        lk = std::max(lk, gaussKernel[dy + R][dx + R]);
                    }
                }
            }
        }
    }

    rebuildClearanceField();
}

void FastSlam2D::rebuildClearanceField()
{
    constexpr float INF_DIST = 9999.0f;
    std::fill(clearanceMm_.begin(), clearanceMm_.end(), INF_DIST);

    for (int r = minObsRow_; r <= maxObsRow_; ++r)
    {
        for (int c = minObsCol_; c <= maxObsCol_; ++c)
        {
            const int idx = r * GRID_SIZE + c;
            // Navigation clearance fuses confirmed LiDAR walls AND Ultrasonic low obstacles!
            if (evidence_[idx] >= OCC_THRESH || usObstacle_[idx] >= 10)
            {
                clearanceMm_[idx] = 0.0f;
            }
        }
    }

    // Fast 2-pass Chamfer Euclidean Distance Transform (orthogonal = 50mm, diagonal = 70.71mm)
    constexpr float ORTHO = static_cast<float>(CELL_MM);
    constexpr float DIAG  = static_cast<float>(CELL_MM * 1.41421356);

    const int dr0 = std::max(1, minObsRow_ - 12);
    const int dr1 = std::min(GRID_SIZE - 2, maxObsRow_ + 12);
    const int dc0 = std::max(1, minObsCol_ - 12);
    const int dc1 = std::min(GRID_SIZE - 2, maxObsCol_ + 12);

    for (int r = dr0; r <= dr1; ++r)
    {
        for (int c = dc0; c <= dc1; ++c)
        {
            const int idx = r * GRID_SIZE + c;
            float d = clearanceMm_[idx];
            d = std::min(d, clearanceMm_[idx - 1] + ORTHO);
            d = std::min(d, clearanceMm_[idx - GRID_SIZE] + ORTHO);
            d = std::min(d, clearanceMm_[idx - GRID_SIZE - 1] + DIAG);
            d = std::min(d, clearanceMm_[idx - GRID_SIZE + 1] + DIAG);
            clearanceMm_[idx] = d;
        }
    }
    for (int r = dr1; r >= dr0; --r)
    {
        for (int c = dc1; c >= dc0; --c)
        {
            const int idx = r * GRID_SIZE + c;
            float d = clearanceMm_[idx];
            d = std::min(d, clearanceMm_[idx + 1] + ORTHO);
            d = std::min(d, clearanceMm_[idx + GRID_SIZE] + ORTHO);
            d = std::min(d, clearanceMm_[idx + GRID_SIZE + 1] + DIAG);
            d = std::min(d, clearanceMm_[idx + GRID_SIZE - 1] + DIAG);
            clearanceMm_[idx] = d;
        }
    }
}

FastSlam2D::SlamResult FastSlam2D::processScan(
    const std::vector<RawLidarSample>& rawScan, double lidarForwardOffsetDeg, bool isSpinningFast)
{
    std::vector<RawLidarSample> filtered;
    filtered.reserve(rawScan.size());
    for (const auto& s : rawScan)
    {
        // Filter self-hits on chassis/wires (<140mm) and out-of-range (>12000mm)
        if (s.distanceMm < 140.0 || s.distanceMm > 12000.0) continue;
        double ang = std::fmod(s.angleDeg, 360.0);
        if (ang < 0.0) ang += 360.0;
        filtered.push_back({ang, s.distanceMm});
    }
    std::sort(filtered.begin(), filtered.end(), [](const RawLidarSample& a, const RawLidarSample& b) {
        return a.angleDeg < b.angleDeg;
    });

    std::vector<Vec2> localPts;
    localPts.reserve(filtered.size());
    const size_t nFilt = filtered.size();
    for (size_t i = 0; i < nFilt; ++i)
    {
        if (nFilt >= 16)
        {
            const size_t prev = (i + nFilt - 1) % nFilt;
            const size_t next = (i + 1) % nFilt;
            const double gapPrev = std::fmod(filtered[i].angleDeg - filtered[prev].angleDeg + 360.0, 360.0);
            const double gapNext = std::fmod(filtered[next].angleDeg - filtered[i].angleDeg + 360.0, 360.0);
            const double tol = std::max(130.0, 0.07 * filtered[i].distanceMm);
            if (gapPrev <= 3.5 && gapNext <= 3.5 &&
                std::abs(filtered[i].distanceMm - filtered[prev].distanceMm) > tol &&
                std::abs(filtered[i].distanceMm - filtered[next].distanceMm) > tol)
            {
                continue; // Reject isolated 1-ray dToF mixed-pixel phantom spike
            }
        }
        // C1 angle grows clockwise; robot +X is forward, +Y is left (CCW)
        const double rad = (lidarForwardOffsetDeg - filtered[i].angleDeg) * (PI / 180.0);
        localPts.push_back({filtered[i].distanceMm * std::cos(rad), filtered[i].distanceMm * std::sin(rad)});
    }

    // Apply accumulated wheel odometry (zero when stationary or when encoders are unplugged)
    const Pose2D prior = odometryPose();
    odomAccum_ = {};
    const bool usedWheelOdom = hadWheelOdom_;
    hadWheelOdom_ = false;

    if (localPts.size() < 30)
    {
        return {false, currentPose_, 0.0, {}};
    }

    if (!initialized_)
    {
        initialized_ = true;
        lost_ = false;
        lastAcceptedPose_ = currentPose_;
        hasLastPose_ = true;
        insertScanRays(localPts, currentPose_, true, true);
        std::vector<Vec2> worldVis;
        const double wc = std::cos(currentPose_.yaw), ws = std::sin(currentPose_.yaw);
        for (size_t i = 0; i < localPts.size(); i += 2)
        {
            worldVis.push_back({
                currentPose_.x + wc * localPts[i].x - ws * localPts[i].y,
                currentPose_.y + ws * localPts[i].x + wc * localPts[i].y
            });
        }
        return {true, currentPose_, 1.0, std::move(worldVis)};
    }

    // Subsample up to 160 evenly spaced points for fast multi-resolution scan-to-map matching
    constexpr size_t MAX_MATCH_PTS = 160;
    const size_t nMatch = std::min(localPts.size(), MAX_MATCH_PTS);
    std::vector<Vec2> samplePts(nMatch);
    for (size_t i = 0; i < nMatch; ++i)
    {
        samplePts[i] = localPts[i * localPts.size() / nMatch];
    }

    struct MatchCandidate
    {
        Pose2D pose{};
        double score = -1e9;
        double support = 0.0;
    };

    std::vector<Vec2> rotPts(nMatch);
    auto searchWindow = [&](Pose2D center, int xySteps, double xyStepMm, int yawSteps, double yawStepRad)
    {
        MatchCandidate best{};
        best.pose = center;

        for (int ia = -yawSteps; ia <= yawSteps; ++ia)
        {
            const double yaw = wrapAngle(center.yaw + ia * yawStepRad);
            const double cy = std::cos(yaw);
            const double sy = std::sin(yaw);
            for (size_t i = 0; i < nMatch; ++i)
            {
                rotPts[i] = {cy * samplePts[i].x - sy * samplePts[i].y,
                             sy * samplePts[i].x + cy * samplePts[i].y};
            }

            const double yawDiff = std::abs(wrapAngle(yaw - prior.yaw));
            for (int iy = -xySteps; iy <= xySteps; ++iy)
            {
                const double py = center.y + iy * xyStepMm;
                for (int ix = -xySteps; ix <= xySteps; ++ix)
                {
                    const double px = center.x + ix * xyStepMm;
                    const GridCell originCell = worldToCell({px, py});
                    if (!inBounds(originCell) || cellState(originCell) == '#') continue;

                    double sum = 0.0;
                    size_t supCount = 0;
                    for (size_t i = 0; i < nMatch; ++i)
                    {
                        const float lk = sampleLikelihood({px + rotPts[i].x, py + rotPts[i].y});
                        sum += lk;
                        if (lk >= 0.50f) ++supCount;
                    }
                    const double matchAvg = sum / static_cast<double>(nMatch);
                    const double posDrift = std::hypot(px - prior.x, py - prior.y);
                    const double regPenalty = 0.00005 * posDrift + 0.015 * yawDiff;
                    const double totalScore = matchAvg - regPenalty;

                    if (totalScore > best.score)
                    {
                        best.score = totalScore;
                        best.pose = {px, py, yaw};
                        best.support = static_cast<double>(supCount) / static_cast<double>(nMatch);
                    }
                }
            }
        }
        return best;
    };

    // Wide 3-stage search tracks cleanly from LiDAR alone even without wheel encoders!
    const int coarseXy  = lost_ ? 9 : 6;
    const int coarseYaw = (lost_ || isSpinningFast) ? 8 : 6;
    const auto c1 = searchWindow(prior, coarseXy, 50.0, coarseYaw, 4.0 * PI / 180.0);
    const auto c2 = searchWindow(c1.pose, 3, 15.0, 3, 1.0 * PI / 180.0);
    const auto best = searchWindow(c2.pose, 2, 5.0, 2, 0.25 * PI / 180.0);

    const bool poseAccepted = (best.score >= 0.42 && best.support >= 0.46);
    if (poseAccepted)
    {
        const double actualYawDelta = hasLastPose_ ? std::abs(wrapAngle(best.pose.yaw - lastAcceptedPose_.yaw)) : 0.0;
        lastAcceptedPose_ = best.pose;
        hasLastPose_ = true;
        currentPose_ = best.pose;
        lost_ = false;

        // Only suppress new '#' wall hits during rapid un-odometered spins where C1 scan twist occurs
        const bool unodometeredFastSpin = (!usedWheelOdom) && (isSpinningFast || actualYawDelta > (7.0 * PI / 180.0));
        if (!unodometeredFastSpin && best.score >= 0.45 && best.support >= 0.50)
        {
            insertScanRays(localPts, currentPose_, false, true);
        }
        else if (best.score >= 0.44 && best.support >= 0.48 && actualYawDelta < (12.0 * PI / 180.0))
        {
            insertScanRays(localPts, currentPose_, false, false);
        }
    }
    else
    {
        lost_ = true;
    }

    std::vector<Vec2> worldVis;
    worldVis.reserve(localPts.size() / 2 + 1);
    const double wc = std::cos(currentPose_.yaw), ws = std::sin(currentPose_.yaw);
    for (size_t i = 0; i < localPts.size(); i += 2)
    {
        worldVis.push_back({
            currentPose_.x + wc * localPts[i].x - ws * localPts[i].y,
            currentPose_.y + ws * localPts[i].x + wc * localPts[i].y
        });
    }

    return {poseAccepted, currentPose_, std::max(0.0, best.score), std::move(worldVis)};
}

// =============================================================================
// 2. HOLONOMIC NAVIGATOR IMPLEMENTATION
// =============================================================================
bool HolonomicNavigator::lineOfSightFree(
    const FastSlam2D& slam,
    GridCell a,
    GridCell b,
    float minClearanceMm,
    bool allowUnknownCells) const
{
    int x0 = a.col, y0 = a.row;
    const int x1 = b.col, y1 = b.row;
    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    const float startClear = slam.obstacleClearanceMm(a);

    while (true)
    {
        const GridCell cur{x0, y0};
        if (!FastSlam2D::inBounds(cur)) return false;
        const char st = slam.cellState(cur);
        if (st == '#' || (!allowUnknownCells && st == '?')) return false;

        const float clear = slam.obstacleClearanceMm(cur);
        if (clear < minClearanceMm && !(cur == a || clear > startClear))
        {
            return false;
        }

        if (x0 == x1 && y0 == y1) break;
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
    return true;
}

std::vector<Vec2> HolonomicNavigator::findSmoothPath(
    const FastSlam2D& slam,
    Vec2 startPos,
    Vec2 goalPos,
    float minClearanceMm,
    bool allowUnknownCells) const
{
    const GridCell start = FastSlam2D::worldToCell(startPos);
    GridCell goal = FastSlam2D::worldToCell(goalPos);
    if (!FastSlam2D::inBounds(start) || !FastSlam2D::inBounds(goal))
    {
        return {};
    }

    if (start == goal)
    {
        return {startPos, goalPos};
    }

    // If goal lies slightly inside clearance margin (e.g. near furniture), snap goal to nearest safe cell
    if (slam.cellState(goal) == '#')
    {
        bool snapped = false;
        for (int rad = 1; rad <= 4 && !snapped; ++rad)
        {
            for (int dy = -rad; dy <= rad && !snapped; ++dy)
            {
                for (int dx = -rad; dx <= rad && !snapped; ++dx)
                {
                    GridCell cand{goal.col + dx, goal.row + dy};
                    if (FastSlam2D::inBounds(cand) && slam.obstacleClearanceMm(cand) >= minClearanceMm)
                    {
                        goal = cand;
                        goalPos = FastSlam2D::cellToWorld(goal);
                        snapped = true;
                    }
                }
            }
        }
        if (!snapped) return {};
    }

    constexpr int N = FastSlam2D::GRID_SIZE;
    constexpr int TOTAL = FastSlam2D::TOTAL_CELLS;

    thread_local std::vector<int> gScore(TOTAL);
    thread_local std::vector<int> parent(TOTAL);
    std::fill(gScore.begin(), gScore.end(), std::numeric_limits<int>::max());
    std::fill(parent.begin(), parent.end(), -1);

    struct Node
    {
        int idx;
        int g;
        int f;
        bool operator<(const Node& o) const { return f > o.f; }
    };

    auto heuristic = [](GridCell a, GridCell b) {
        const int dx = std::abs(a.col - b.col);
        const int dy = std::abs(a.row - b.row);
        const int diag = std::min(dx, dy);
        return 14 * diag + 10 * (dx + dy - 2 * diag);
    };

    std::priority_queue<Node> open;
    const int startIdx = FastSlam2D::cellIndex(start);
    const int goalIdx  = FastSlam2D::cellIndex(goal);

    gScore[startIdx] = 0;
    open.push({startIdx, 0, heuristic(start, goal)});
    const float goalClear = slam.obstacleClearanceMm(goal);
    const float nearGoalFloor = std::min(minClearanceMm, std::max(135.0f, goalClear - 15.0f));

    constexpr int dirs[8][3] = {
        {1, 0, 10}, {-1, 0, 10}, {0, 1, 10}, {0, -1, 10},
        {1, 1, 14}, {1, -1, 14}, {-1, 1, 14}, {-1, -1, 14}
    };

    bool found = false;
    while (!open.empty())
    {
        const Node cur = open.top();
        open.pop();
        if (cur.g != gScore[cur.idx]) continue;
        if (cur.idx == goalIdx)
        {
            found = true;
            break;
        }

        const GridCell u{cur.idx % N, cur.idx / N};
        const float uClear = slam.obstacleClearanceMm(u);

        for (const auto& d : dirs)
        {
            const GridCell v{u.col + d[0], u.row + d[1]};
            if (!FastSlam2D::inBounds(v)) continue;

            const char st = slam.cellState(v);
            if (st == '#') continue;
            if (!allowUnknownCells && st == '?') continue;

            const float vClear = slam.obstacleClearanceMm(v);
            const Vec2 vw = FastSlam2D::cellToWorld(v);
            const bool nearGoal = std::hypot(vw.x - goalPos.x, vw.y - goalPos.y) <= 260.0;
            const float reqClear = nearGoal ? nearGoalFloor : minClearanceMm;

            // KEY MATHEMATICAL GUARANTEE:
            // Normal cells require vClear >= minClearanceMm (relaxing cleanly near Home Base walls).
            // If starting near a wall (uClear < reqClear), ANY clearance-increasing step is permitted!
            if (vClear < reqClear && !(vClear > uClear && vClear >= 50.0f) && v != goal)
            {
                continue;
            }

            // Soft proximity cost keeps trajectories centered well clear of walls & glass (with +15 cm arm)
            int proximityPenalty = 0;
            if (vClear < 560.0f)
            {
                proximityPenalty = static_cast<int>((560.0f - vClear) * 0.22f);
            }
            const int unknownPenalty = (st == '?') ? 16 : 0;
            const int tentativeG = cur.g + d[2] + proximityPenalty + unknownPenalty;

            const int vIdx = FastSlam2D::cellIndex(v);
            if (tentativeG < gScore[vIdx])
            {
                gScore[vIdx] = tentativeG;
                parent[vIdx] = cur.idx;
                open.push({vIdx, tentativeG, tentativeG + heuristic(v, goal)});
            }
        }
    }

    if (!found) return {};

    std::vector<GridCell> rawCells;
    for (int at = goalIdx; at != -1; at = parent[at])
    {
        rawCells.push_back({at % N, at / N});
    }
    std::reverse(rawCells.begin(), rawCells.end());

    // Any-angle string-pulling (Theta*-style line-of-sight smoothing)
    std::vector<GridCell> smoothCells;
    smoothCells.push_back(rawCells.front());
    size_t anchor = 0;
    while (anchor + 1 < rawCells.size())
    {
        size_t farthest = anchor + 1;
        for (size_t probe = rawCells.size() - 1; probe > anchor + 1; --probe)
        {
            if (lineOfSightFree(slam, rawCells[anchor], rawCells[probe], minClearanceMm, allowUnknownCells))
            {
                farthest = probe;
                break;
            }
        }
        smoothCells.push_back(rawCells[farthest]);
        anchor = farthest;
    }

    std::vector<Vec2> worldPath;
    worldPath.reserve(smoothCells.size());
    worldPath.push_back(startPos);
    for (size_t i = 1; i + 1 < smoothCells.size(); ++i)
    {
        worldPath.push_back(FastSlam2D::cellToWorld(smoothCells[i]));
    }
    worldPath.push_back(goalPos);
    return worldPath;
}

// Test a single body-frame box [xMin..xMax] x [-halfWidth..+halfWidth] swept by straight Mecanum translation.
static bool boxTranslationFits(
    const FastSlam2D& slam, Pose2D pose, Vec2 end,
    double xMin, double xMax, double halfWidth, bool requireObserved)
{
    const double halfLength = 0.5 * (xMax - xMin);
    const double xCenterOffset = 0.5 * (xMax + xMin);
    constexpr double cell = FastSlam2D::CELL_MM / 2.0;
    const Vec2 f{std::cos(pose.yaw), std::sin(pose.yaw)}, l{-f.y, f.x};
    const Vec2 p0{pose.x + f.x * xCenterOffset, pose.y + f.y * xCenterOffset};
    const Vec2 p1{end.x + f.x * xCenterOffset, end.y + f.y * xCenterOffset};
    const Vec2 delta{(p1.x - p0.x) * 0.5, (p1.y - p0.y) * 0.5};
    const Vec2 mid{p0.x + delta.x, p0.y + delta.y};
    const double ex = halfLength * std::abs(f.x) + halfWidth * std::abs(l.x);
    const double ey = halfLength * std::abs(f.y) + halfWidth * std::abs(l.y);
    const auto lo = slam.worldToCell({std::min(p0.x, p1.x) - ex, std::max(p0.y, p1.y) + ey});
    const auto hi = slam.worldToCell({std::max(p0.x, p1.x) + ex, std::min(p0.y, p1.y) - ey});
    if (!slam.inBounds(lo) || !slam.inBounds(hi)) return false;

    // Separating axes of the two rectangles and of the translation segment.
    const Vec2 axes[]{{1,0}, {0,1}, f, l, {-delta.y,delta.x}};
    for (int row = lo.row; row <= hi.row; ++row)
        for (int col = lo.col; col <= hi.col; ++col)
        {
            const GridCell c{col, row};
            const char state = slam.cellState(c);
            if (state == '.' || (!requireObserved && state == '?')) continue;
            const auto p = slam.cellToWorld(c);
            bool separate = false;
            for (const Vec2 a : axes)
            {
                const double extent = cell * (std::abs(a.x) + std::abs(a.y))
                    + halfLength * std::abs(a.x*f.x + a.y*f.y)
                    + halfWidth * std::abs(a.x*l.x + a.y*l.y)
                    + std::abs(a.x*delta.x + a.y*delta.y);
                if (std::abs(a.x*(p.x-mid.x) + a.y*(p.y-mid.y)) > extent)
                {
                    separate = true;
                    break;
                }
            }
            if (!separate) return false;
        }
    return true;
}

// Test the asymmetric T-shaped footprint (250x200 chassis + protruding front arm) swept by straight translation.
static bool translationFits(
    const FastSlam2D& slam, Pose2D pose, Vec2 end,
    bool requireObserved = true,
    double frontArmOverhangMm = 150.0,
    double armHalfWidthMm = 65.0)
{
    if (!boxTranslationFits(slam, pose, end, -140.0, 140.0, 115.0, requireObserved))
    {
        return false;
    }
    if (frontArmOverhangMm > 5.0)
    {
        if (!boxTranslationFits(slam, pose, end, 125.0, 125.0 + frontArmOverhangMm + 15.0,
                                armHalfWidthMm + 15.0, requireObserved))
        {
            return false;
        }
    }
    return true;
}

// Check whether rotating in place from pose.yaw by deltaYaw would swing the protruding front arm into an obstacle.
static bool armTurnArcClear(
    const FastSlam2D& slam, Pose2D pose, double deltaYaw,
    double frontArmOverhangMm, double armHalfWidthMm)
{
    if (frontArmOverhangMm <= 5.0) return true;
    const double armTipDist = 125.0 + frontArmOverhangMm;
    const double armMidDist = 125.0 + 0.5 * frontArmOverhangMm;
    const float reqClearMm = static_cast<float>(armHalfWidthMm + 25.0);
    const int steps = std::max(3, static_cast<int>(std::ceil(std::abs(deltaYaw) / (15.0 * PI / 180.0))));
    for (int i = 1; i <= steps; ++i)
    {
        const double ang = pose.yaw + deltaYaw * (static_cast<double>(i) / steps);
        const double ca = std::cos(ang), sa = std::sin(ang);
        for (const double dist : {armMidDist, armTipDist})
        {
            const GridCell cell = slam.worldToCell({pose.x + ca * dist, pose.y + sa * dist});
            if (!FastSlam2D::inBounds(cell)) return false;
            if (slam.cellState(cell) == '#' || slam.obstacleClearanceMm(cell) < reqClearMm)
            {
                return false;
            }
        }
    }
    return true;
}

HolonomicNavigator::NavOutput HolonomicNavigator::computeControl(
    const FastSlam2D& slam,
    Pose2D currentPose,
    Vec2 goalPos,
    std::optional<double> goalYawRad,
    const MotionTuning& tuning,
    bool allowUnknownCells,
    bool closeApproach)
{
    NavOutput out{};
    const double distToGoal = std::hypot(goalPos.x - currentPose.x, goalPos.y - currentPose.y);
    const double yawTolRad = tuning.arrivalYawTolDeg * (PI / 180.0);

    if (distToGoal <= tuning.arrivalPosTolMm)
    {
        if (!goalYawRad.has_value())
        {
            out.arrived = true;
            out.hasPath = true;
            return out;
        }
        const double yawErr = wrapAngle(*goalYawRad - currentPose.yaw);
        if (std::abs(yawErr) <= yawTolRad)
        {
            out.arrived = true;
            out.hasPath = true;
            return out;
        }
        // Pure final heading alignment at goal
        int omegaCmd = static_cast<int>(std::lround(yawErr * 150.0));
        if (omegaCmd > 0 && omegaCmd < 68) omegaCmd = 68;
        if (omegaCmd < 0 && omegaCmd > -68) omegaCmd = -68;
        omegaCmd = std::clamp(omegaCmd, -tuning.maxTurnPwm, tuning.maxTurnPwm);
        out.hasPath = true;
        out.cmd = {0, 0, omegaCmd, closeApproach};
        return out;
    }

    const double armOverhang = closeApproach ? 0.0 : static_cast<double>(tuning.frontArmOverhangMm);
    const double armHalfW    = static_cast<double>(tuning.armHalfWidthMm);

    const float effRadius = closeApproach ? 135.0f : tuning.safetyRadiusMm;
    out.worldPath = findSmoothPath(slam, {currentPose.x, currentPose.y}, goalPos, effRadius, allowUnknownCells);
    const double c = std::cos(currentPose.yaw), s = std::sin(currentPose.yaw);
    const double gx = goalPos.x - currentPose.x, gy = goalPos.y - currentPose.y;
    const double forwardGoal = c * gx + s * gy, leftGoal = -s * gx + c * gy;
    if (out.worldPath.size() < 2)
    {
        // A straight chassis (+ horizontal front arm) can fit a parallel aisle that cannot fit a turning circle.
        if (distToGoal > 1200 || forwardGoal <= 0 || std::abs(leftGoal) > 0.35 * forwardGoal ||
            !translationFits(slam, currentPose, goalPos, true, armOverhang, armHalfW)) return out;
        out.worldPath = {{currentPose.x, currentPose.y}, goalPos};
        out.hasPath = true;
        out.cmd = {int(std::lround(tuning.approachSpeedPwm * forwardGoal / distToGoal)),
                   int(std::lround(tuning.approachSpeedPwm * leftGoal / distToGoal)), 0, closeApproach};
        return out;
    }
    out.hasPath = true;

    // Pick Pure-Pursuit lookahead point 340mm along the smoothed path
    constexpr double LOOKAHEAD_MM = 340.0;
    Vec2 targetPt = out.worldPath.back();
    double accum = 0.0;
    for (size_t i = 0; i + 1 < out.worldPath.size(); ++i)
    {
        const Vec2 a = out.worldPath[i];
        const Vec2 b = out.worldPath[i + 1];
        const double segLen = std::hypot(b.x - a.x, b.y - a.y);
        if (accum + segLen >= LOOKAHEAD_MM)
        {
            const double t = std::clamp((LOOKAHEAD_MM - accum) / std::max(1.0, segLen), 0.0, 1.0);
            targetPt = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
            break;
        }
        accum += segLen;
    }

    const double dx = targetPt.x - currentPose.x;
    const double dy = targetPt.y - currentPose.y;
    // Transform lookahead vector into robot body frame (+forward, +left)
    const double bodyFwd  =  c * dx + s * dy;
    const double bodyLeft = -s * dx + c * dy;
    const double bodyNorm = std::hypot(bodyFwd, bodyLeft);
    if (bodyNorm < 1.0)
    {
        return out;
    }

    // Desired heading: keep 0-deg Front Ultrasonic + 64-deg Camera aimed along path while cruising,
    // and blend into goalYawRad only inside final 240mm docking zone!
    double desiredYaw = std::atan2(dy, dx);
    if (goalYawRad.has_value() && distToGoal <= 240.0)
    {
        desiredYaw = *goalYawRad;
    }
    const double yawErr = wrapAngle(desiredYaw - currentPose.yaw);
    const GridCell curCell = slam.worldToCell({currentPose.x, currentPose.y});
    const float curClear = slam.obstacleClearanceMm(curCell);
    const bool turnBlockedBySonar = slam.sonarBlocksTurn(currentPose);

    // 1. Rotate toward the planned path FIRST whenever misaligned (> 22 deg) and free to spin!
    //    If the +15 cm protruding front arm would swing into a nearby wall along this turn arc,
    //    use holonomic Mecanum translation along the clearance gradient to pull clear FIRST, then rotate.
    if (distToGoal > 240.0 && std::abs(yawErr) > (22.0 * PI / 180.0) && !turnBlockedBySonar)
    {
        const int spin = (yawErr > 0.0) ? tuning.maxTurnPwm : -tuning.maxTurnPwm;
        const bool armArcFree = armTurnArcClear(slam, currentPose, yawErr, armOverhang, armHalfW);
        if (!armArcFree || curClear < 185.0f)
        {
            double gradX = 0.0, gradY = 0.0;
            for (int r = -1; r <= 1; ++r)
            {
                for (int col = -1; col <= 1; ++col)
                {
                    if (r == 0 && col == 0) continue;
                    const GridCell nb{curCell.col + col, curCell.row + r};
                    const float nClear = slam.obstacleClearanceMm(nb);
                    gradX += static_cast<double>(col) * nClear;
                    gradY += static_cast<double>(-r) * nClear;
                }
            }
            const double gn = std::hypot(gradX, gradY);
            if (gn > 1e-3)
            {
                const double eFwd  =  c * (gradX / gn) + s * (gradY / gn);
                const double eLeft = -s * (gradX / gn) + c * (gradY / gn);
                // When arm arc is blocked, pull back/strafe into open space WITHOUT spinning arm into the wall!
                const double pushSpd = armArcFree ? 60.0 : static_cast<double>(tuning.approachSpeedPwm);
                const int escVx = static_cast<int>(std::lround(pushSpd * eFwd));
                const int escVy = static_cast<int>(std::lround(pushSpd * eLeft));
                const int escOmega = armArcFree ? spin : 0;
                out.cmd = {escVx, escVy, escOmega, closeApproach};
                return out;
            }
        }
        out.cmd = {0, 0, spin, closeApproach};
        return out;
    }

    // 2. Close-panel edge clearance: only used when heading is already aligned (<= 22 deg) or
    //    when close side glass blocks in-place rotation, and forward translation (with +15 cm arm) clips an edge.
    const double frontTravel = closeApproach ? 105.0 : 190.0;
    if (forwardGoal > frontTravel && bodyFwd > 0 && curClear < 460.0f &&
        !translationFits(slam, currentPose, {currentPose.x + c * frontTravel, currentPose.y + s * frontTravel},
                         false, armOverhang, armHalfW))
    {
        const double preferred = (std::abs(bodyLeft) > 2.0 ? bodyLeft : leftGoal) >= 0.0 ? 1.0 : -1.0;
        const int steerOmega = turnBlockedBySonar
            ? 0
            : std::clamp(static_cast<int>(std::lround(yawErr * 120.0)), -tuning.maxTurnPwm, tuning.maxTurnPwm);
        for (double sign : {preferred, -preferred})
        {
            for (double offset : {75.0, 125.0, 175.0, 225.0, 300.0, 400.0})
            {
                const Vec2 side{currentPose.x - s * sign * offset, currentPose.y + c * sign * offset};
                const Pose2D shifted{side.x, side.y, currentPose.yaw};
                if (!translationFits(slam, currentPose, side, true, armOverhang, armHalfW) ||
                    !translationFits(slam, shifted, {side.x + c * frontTravel, side.y + s * frontTravel},
                                     true, armOverhang, armHalfW)) continue;
                out.cmd = {0, static_cast<int>(sign) * tuning.approachSpeedPwm, steerOmega, closeApproach};
                return out;
            }
        }
    }

    // Smooth deceleration ramp inside final 320mm
    double speedMag = static_cast<double>(tuning.cruiseSpeedPwm);
    if (distToGoal < 320.0)
    {
        const double ratio = std::clamp(distToGoal / 320.0, 0.0, 1.0);
        speedMag = tuning.approachSpeedPwm + ratio * (tuning.cruiseSpeedPwm - tuning.approachSpeedPwm);
    }
    // Slightly reduce linear speed during sharp heading corrections for silky trajectories
    speedMag *= std::max(0.45, std::cos(yawErr * 0.7));

    int vx = static_cast<int>(std::lround(speedMag * (bodyFwd / bodyNorm)));
    int vy = static_cast<int>(std::lround(speedMag * (bodyLeft / bodyNorm)));
    int omega = static_cast<int>(std::lround(yawErr * 135.0));
    omega = std::clamp(omega, -tuning.maxTurnPwm, tuning.maxTurnPwm);

    // Overcome Mecanum static roller friction on tiny commands
    if (std::abs(vx) < 10 && std::abs(vy) < 10 && distToGoal > tuning.arrivalPosTolMm)
    {
        vx = (bodyFwd >= 0.0) ? tuning.approachSpeedPwm : -tuning.approachSpeedPwm;
    }

    out.cmd = {vx, vy, omega, closeApproach};
    return out;
}

} // namespace rc
