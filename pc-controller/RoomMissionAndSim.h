#pragma once

#include "CoreSlamNav.h"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rc
{

struct CameraFovConfig
{
    double minDistMm = 180.0;  // Blind spot directly under front bumper
    double maxDistMm = 1150.0; // Effective paper-ball recognition distance ahead
    double fovDeg    = 64.0;   // Horizontal camera field of view (deg)
};

enum class PaperState : uint8_t
{
    PENDING   = 0,
    ACTIVE    = 1,
    COLLECTED = 2,
    SKIPPED   = 3
};

struct PaperItem
{
    int        id = 0;
    Vec2       pos{}; // World map coordinates (mm)
    double     confidence = 1.0;
    int        sightings  = 1;
    int        failCount  = 0;
    PaperState state      = PaperState::PENDING;
};

enum class ArmActionType : uint8_t
{
    NONE    = 0,
    PICK_UP = 1,
    UNLOAD  = 2
};

struct ArmTaskInfo
{
    uint32_t      taskId  = 0;
    ArmActionType action  = ArmActionType::NONE;
    int           paperId = -1;
    // Residual position of the paper in the robot body frame (mm) when stopped for pickup,
    // passed to the 4-DOF arm inverse kinematics
    double targetForwardMm = RobotConstants::PICK_STAND_OFF_MM;
    double targetLeftMm    = 0.0;
    // Exact distance from front ultrasonic sensor face (cm) for ServoArm::cmdPick/cmdDrop
    double targetDistFromUsCm = RobotConstants::PICK_TARGET_CM;
};

struct LiveCameraPaper
{
    bool   valid        = false;
    double xCm          = 0.0; // Forward distance from front ultrasonic sensor (cm)
    double yCm          = 0.0; // Lateral offset from robot centerline (cm, +RIGHT, -LEFT)
    double confidence   = 0.0;
    double updatedAtSec = -100.0;
};

enum class MissionStage : uint8_t
{
    IDLE               = 0,
    MANUAL_WASD        = 1,
    CLICK_GOAL         = 2,
    SEARCHING_ROOM     = 3,
    APPROACHING_PAPER  = 4,
    WAITING_ARM_PICKUP = 5,
    RETURNING_TO_BASE  = 6,
    WAITING_ARM_UNLOAD = 7,
    MISSION_COMPLETE   = 8,
    VISUAL_PICK_TEST   = 9
};

const char* stageDisplayName(MissionStage st);
const char* stageCodeStr(MissionStage st);

// =============================================================================
// 1. SMART ROOM COVERAGE + ONE-BY-ONE PAPER COLLECTION MISSION CONTROLLER
// =============================================================================
class RoomCoverageMission
{
public:
    RoomCoverageMission();

    void resetAll(Vec2 homeBase = {0.0, 0.0});

    // Mode switches from Dashboard / API
    void startCleanRoomMission();
    void startVisualPickTest();
    void stopImmediate();
    void commandGoToPoint(Vec2 targetWorldMm);
    void commandReturnToBase();
    void setManualDrive(DriveCmd cmd);

    // Friend's Camera Integration API hooks
    int             reportPaperRelative(Pose2D robotPose, double forwardMm, double leftMm, double confidence = 0.9);
    int             reportPaperWorld(Vec2 worldMm, double confidence = 0.95);
    void            reportLiveCameraPaper(double xCm, double yCm, double confidence, double nowSec);
    LiveCameraPaper liveCameraPaper(double nowSec) const;

    // Friend's 4-DOF Robotic Arm Integration API hooks
    ArmTaskInfo currentArmTask() const { return activeArmTask_; }
    bool        completeArmTask(uint32_t taskId, bool success);
    // Drops a pick task whose distance is outside the pick range and returns to visual
    // alignment (re-approach). Not counted as a failed attempt.
    bool rejectArmTask(uint32_t taskId, const std::string& reason);

    // Main 20-40Hz update tick
    struct MissionStep
    {
        MissionStage        stage = MissionStage::IDLE;
        DriveCmd            drive{};
        bool                mappedTurnBlocked = false;
        std::vector<Vec2>   plannedPath;
        std::optional<Vec2> activeGoal;
        double              coveragePercent = 0.0;
    };

    MissionStep update(const FastSlam2D& slam, HolonomicNavigator& nav, Pose2D pose, const MotionTuning& tuning,
                       double nowSec);

    // Accessors & runtime tuning
    MissionStage stage() const { return stage_; }
    Vec2         homeBase() const { return homeBase_; }
    void         setHomeBase(Vec2 b) { homeBase_ = b; }

    CameraFovConfig&       cameraConfig() { return camCfg_; }
    const CameraFovConfig& cameraConfig() const { return camCfg_; }

    void setAutoSimulateArm(bool enabled) { autoSimArm_ = enabled; }
    bool autoSimulateArm() const { return autoSimArm_; }

    void   setArmStandOffMm(double mm) { armStandOffMm_ = std::clamp(mm, 150.0, 400.0); }
    double armStandOffMm() const { return armStandOffMm_; }

    // Returns false (and changes nothing) when cm is outside [PICK_MIN_CM, PICK_MAX_CM].
    bool setVisualPickDistCm(double cm)
    {
        if (!RobotConstants::isPickDistanceInRange(static_cast<float>(cm))) return false;
        visualPickDistCm_ = cm;
        // Keep SLAM stand-off synced (distance is measured from the front US sensor)
        armStandOffMm_ = std::clamp((visualPickDistCm_ + RobotConstants::US_OFFSET_FROM_CENTER_CM) * 10.0, 150.0, 400.0);
        return true;
    }
    double             visualPickDistCm() const { return visualPickDistCm_; }
    const std::string& visualPickStatus() const { return visualPickStatus_; }

    int                           collectedCount() const { return collectedCount_; }
    double                        coveragePercent() const { return coveragePct_; }
    const std::vector<PaperItem>& papers() const { return papers_; }
    bool                          isCellInspected(GridCell c) const;

private:
    MissionStep planStep(const FastSlam2D& slam, HolonomicNavigator& nav, Pose2D pose, const MotionTuning& tuning,
                         double nowSec);
    void        markCameraFrustumInspected(const FastSlam2D& slam, Pose2D pose);
    std::optional<Pose2D> chooseBestSearchGoal(const FastSlam2D& slam, const HolonomicNavigator& nav, Pose2D pose,
                                               float safetyRadiusMm);
    std::optional<Pose2D> computePaperApproachPose(const FastSlam2D& slam, const HolonomicNavigator& nav,
                                                   Pose2D robotPose, Vec2 paperPos, float safetyRadiusMm) const;
    DriveCmd              computeVisualAlignStep(const MotionTuning& tuning, double nowSec, bool& outReadyToPick,
                                                 double& outLockedDistCm);

    MissionStage    stage_ = MissionStage::IDLE;
    Vec2            homeBase_{0.0, 0.0};
    CameraFovConfig camCfg_{};
    double          armStandOffMm_    = RobotConstants::PICK_STAND_OFF_MM; // Robot center to paper grab point (mm)
    double          visualPickDistCm_ = RobotConstants::PICK_TARGET_CM; // Visual-servo pickup distance from front US sensor (cm)
    double          baseDropRadiusMm_ = 290.0; // Papers inside base zone are ignored by camera
    bool            autoSimArm_ = true; // Default ON so missions can be tested without the arm; uncheck when the real arm is connected
    bool            standaloneVisualPick_ = false;
    bool            visualYawAligned_     = false;
    double          visualSettleStartSec_ = -1.0;
    double          visualFilteredXCm_    = RobotConstants::PICK_TARGET_CM;
    double          visualFilteredYCm_    = 0.0;
    LiveCameraPaper liveCam_{};
    std::string     visualPickStatus_ = "Idle";

    std::vector<uint8_t> inspected_;
    double               coveragePct_ = 0.0;

    std::vector<PaperItem> papers_;
    int                    nextPaperId_    = 1;
    int                    activePaperIdx_ = -1;
    int                    collectedCount_ = 0;

    std::optional<Pose2D> currentSearchTarget_;
    double                searchTargetPickedAtSec_ = 0.0;

    Vec2     clickGoal_{};
    DriveCmd manualCmd_{};

    ArmTaskInfo activeArmTask_{};
    uint32_t    nextArmTaskId_       = 1;
    double      armActionStartedSec_ = 0.0;
};

// =============================================================================
// 2. BUILT-IN 60HZ FURNISHED ROOM + LIDAR + MECANUM + CAMERA SIMULATOR
// =============================================================================
class VirtualRoomSimulator
{
public:
    struct BoxObstacle
    {
        double minX, minY, maxX, maxY;
    };

    VirtualRoomSimulator();

    void resetScenario();
    void addVirtualPaper(Vec2 pos);

    // Advances physics by dtSec; produces synthetic 360-deg LiDAR scan at 10Hz
    bool step(DriveCmd cmd, double dtSec, int16_t outWheelRpm[4], uint16_t outUsMm[3],
              std::vector<RawLidarSample>& outScanIfReady);

    // Checks if any uncollected simulated paper is currently inside unobstructed Camera FoV
    struct SimCameraSighting
    {
        double forwardMm;
        double leftMm;
    };
    std::vector<SimCameraSighting> detectVisiblePapers(const CameraFovConfig& fov) const;

    // Removes simulated paper near grab point when PICK_UP completes
    void notifyPickupAt(Vec2 grabWorldPos);

    Pose2D                          truePose() const { return pose_; }
    const std::vector<BoxObstacle>& obstacles() const { return boxes_; }
    const std::vector<BoxObstacle>& lowObstacles() const { return lowBoxes_; }

private:
    static double castRayListMm(const std::vector<BoxObstacle>& list, Vec2 origin, double worldAngleRad,
                                double maxRangeMm);
    double        castLidarRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const;
    double        castUltrasonicRayMm(Vec2 origin, double worldAngleRad, double maxRangeMm) const;

    Pose2D pose_{0.0, 0.0, 0.0};
    double vxMmS_        = 0.0;
    double vyMmS_        = 0.0;
    double omegaRadS_    = 0.0;
    double scanTimerSec_ = 0.0;

    std::vector<BoxObstacle> boxes_;
    std::vector<BoxObstacle> lowBoxes_; // Low obstacles invisible to LiDAR, seen only by Ultrasonics
    std::vector<Vec2>        simFloorPapers_;
};

} // namespace rc
