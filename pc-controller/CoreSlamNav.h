#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rc
{

constexpr double PI = 3.14159265358979323846;

struct Vec2
{
    double x = 0.0; // mm (+Forward at boot)
    double y = 0.0; // mm (+Left at boot)
};

struct Pose2D
{
    double x = 0.0;   // mm
    double y = 0.0;   // mm
    double yaw = 0.0; // rad, CCW positive, [-PI..PI]
};

struct GridCell
{
    int col = 0;
    int row = 0;
    bool operator==(const GridCell& o) const { return col == o.col && row == o.row; }
    bool operator!=(const GridCell& o) const { return !(*this == o); }
};

struct RawLidarSample
{
    double angleDeg = 0.0;   // Clockwise degrees from C1
    double distanceMm = 0.0; // mm
};

struct DriveCmd
{
    int vx = 0;    // -255..255
    int vy = 0;    // -255..255
    int omega = 0; // -255..255
    bool closeApproach = false;
};

inline double wrapAngle(double rad)
{
    while (rad > PI) rad -= 2.0 * PI;
    while (rad < -PI) rad += 2.0 * PI;
    return rad;
}

// =============================================================================
// 1. ODOMETRY-ASSISTED MULTI-RESOLUTION 2D SLAM
// =============================================================================
class FastSlam2D
{
public:
    static constexpr int CELL_MM = 50;
    static constexpr int GRID_SIZE = 360; // 18m x 18m @ 5cm resolution
    static constexpr int CENTER = GRID_SIZE / 2;
    static constexpr int TOTAL_CELLS = GRID_SIZE * GRID_SIZE;
    static constexpr int8_t OCC_THRESH = 6;
    static constexpr int8_t OCC_MAX = 12;
    static constexpr int8_t FREE_MIN = -4;

    FastSlam2D();

    void reset(Pose2D initialPose = {});

    // Integrates 4-wheel Mecanum RPMs [FL, FR, RL, RR] over dtSec into odometry prior
    void integrateWheelOdometry(const int16_t rpm[4], double dtSec);

    // Fuses 3x HC-SR04 ultrasonic clearances [Front, Left, Right] (mm) into the 2D SLAM map
    // so low obstacles invisible to the top-mounted LiDAR are mapped & routed around!
    void integrateUltrasonicObstacles(Pose2D pose, const uint16_t usMm[3]);

    struct SlamResult
    {
        bool accepted = false;
        Pose2D pose{};
        double matchScore = 0.0;
        std::vector<Vec2> worldPoints; // Downsampled world-frame scan hits for live UI visualization
    };

    SlamResult processScan(const std::vector<RawLidarSample>& rawScan,
                           double lidarForwardOffsetDeg = 0.0,
                           bool isSpinningFast = false);

    Pose2D odometryPose() const;
    Pose2D pose() const { return currentPose_; }
    bool isInitialized() const { return initialized_; }

    static GridCell worldToCell(Vec2 pt);
    static Vec2 cellToWorld(GridCell c);
    static bool inBounds(GridCell c);
    static int cellIndex(GridCell c) { return c.row * GRID_SIZE + c.col; }

    // '.' = free, '#' = occupied (LiDAR or Ultrasonic), '?' = unknown
    char cellState(GridCell c) const;
    bool isUltrasonicObstacle(GridCell c) const;
    bool sonarBlocksTurn(Pose2D pose, double positionToleranceMm = 0.0) const;
    int8_t rawEvidence(int idx) const { return evidence_[idx]; }

    // Euclidean/Chamfer obstacle clearance in mm for every cell (updated after each scan)
    float obstacleClearanceMm(GridCell c) const;
    const std::vector<float>& clearanceFieldMm() const { return clearanceMm_; }

    // Active bounding box of observed map cells
    void observedBounds(int& minCol, int& minRow, int& maxCol, int& maxRow) const;

private:
    void insertScanRays(const std::vector<Vec2>& localPts, Pose2D pose, bool initialSeed = false, bool allowOccupiedHits = true);
    void clearRobotFootprint(Pose2D pose);
    void updateLikelihoodAndClearance();
    void rebuildClearanceField();
    float sampleLikelihood(Vec2 worldPt) const;

    static constexpr uint8_t FLAG_LIDAR_BACKED = 1;
    static constexpr uint8_t FLAG_EVER_CLEARED = 2;

    std::vector<int8_t> evidence_;
    GridCell pendingSonar_[3]{{-1,-1}, {-1,-1}, {-1,-1}};
    std::vector<uint8_t> usObstacle_; // Persistent ultrasonic low-obstacle confidence [0..22]
    std::vector<uint8_t> cellFlags_;  // Bitflags: FLAG_LIDAR_BACKED | FLAG_EVER_CLEARED
    std::vector<float> likelihood_;
    std::vector<float> clearanceMm_;

    Pose2D currentPose_{};
    Pose2D odomAccum_{}; // Accumulated robot-frame delta since last scan
    Pose2D lastAcceptedPose_{};
    bool initialized_ = false;
    bool lost_ = false;
    bool hasLastPose_ = false;
    bool hadWheelOdom_ = false;

    int minObsCol_ = CENTER - 10;
    int maxObsCol_ = CENTER + 10;
    int minObsRow_ = CENTER - 10;
    int maxObsRow_ = CENTER + 10;
};

// =============================================================================
// 2. ANY-ANGLE THETA* PATH PLANNER + HOLONOMIC MECANUM CONTROLLER
// =============================================================================
struct MotionTuning
{
    int cruiseSpeedPwm = 100;          // Smooth battery-safe cruising PWM (adjustable 60..185)
    int approachSpeedPwm = 72;         // Precision docking speed near paper / base
    int maxTurnPwm = 95;               // Smooth rotational PWM (adjustable 65..165)
    float frontArmOverhangMm = 150.0f; // Parked horizontal gripper protrusion ahead of front chassis (mm)
    float armHalfWidthMm = 65.0f;      // Half-width of protruding front gripper assembly (mm)
    float safetyRadiusMm = 265.0f;     // Center-to-obstacle hard clearance (sized for +15 cm front arm)
    float arrivalPosTolMm = 45.0f;
    float arrivalYawTolDeg = 6.0f;
};

class HolonomicNavigator
{
public:
    struct NavOutput
    {
        bool hasPath = false;
        bool arrived = false;
        DriveCmd cmd{};
        std::vector<Vec2> worldPath;
    };

    // Plans collision-free smoothed path & computes simultaneous (vx, vy, omega) Mecanum command.
    // GUARANTEED NEVER TO BLOCK FORWARD/ESCAPE MOTION WHEN AN OBSTACLE IS BEHIND THE ROBOT!
    NavOutput computeControl(
        const FastSlam2D& slam,
        Pose2D currentPose,
        Vec2 goalPos,
        std::optional<double> goalYawRad,
        const MotionTuning& tuning,
        bool allowUnknownCells = true,
        bool closeApproach = false);

    // Pure path query (used by RoomCoverageMission to verify reachability & estimate travel distance)
    std::vector<Vec2> findSmoothPath(
        const FastSlam2D& slam,
        Vec2 startPos,
        Vec2 goalPos,
        float minClearanceMm,
        bool allowUnknownCells) const;

private:
    bool lineOfSightFree(
        const FastSlam2D& slam,
        GridCell a,
        GridCell b,
        float minClearanceMm,
        bool allowUnknownCells) const;
};

} // namespace rc
