#pragma once
#include <Arduino.h>
#include <RobotProtocol.h>

/**
 * @file ServoArm.h
 * @brief Non-blocking 4-DOF Robotic Arm & Gripper controller with 2D Inverse Kinematics
 *        for the Cytron Motion 2350 Pro (RP2350).
 *
 * Ported from the verified Arduino UNO R4 WiFi prototype while preserving all critical behaviors:
 *   - Direct RP2350 hardware PWM (hardware/pwm.h) at 50Hz (20,000 us period, 1 us resolution)
 *   - Zero startup spike (all 5 channels boot at 0% duty / LOW; exact angle written on wake)
 *   - Gentle wake-up stabilization (80 ms hold) + slower wake speed from relaxed state
 *   - Quintic S-curve trajectory interpolation at 50Hz (zero velocity & acceleration at endpoints)
 *   - Per-joint auto-release (250 ms settle, then 0% duty to prevent servo heating/buzzing)
 *   - Strictly sequential one-joint-at-a-time FIFO queue with 300 ms inter-joint damping pause
 *   - 2D sagittal-plane 3-DOF Inverse Kinematics solver with configurable link geometry
 *
 * Cytron Motion 2350 Pro Servo Pin Mapping (Onboard 5V Servo Ports 1..5):
 *   - GP1 (Servo 2, PWM0-B): J1_S1   - Base Lift Left  (DFRobot SER0049)
 *   - GP0 (Servo 1, PWM0-A): J1_S2   - Base Lift Right (DFRobot SER0049, inverted 180 - angle)
 *   - GP2 (Servo 3, PWM1-A): J2      - Mid / Elbow     (DFRobot SER0049)
 *   - GP3 (Servo 4, PWM1-B): J3      - Wrist           (TowerPro MG90S)
 *   - GP4 (Servo 5, PWM2-A): J4_GRIP - Gripper         (TowerPro MG90S)
 *   (No PWM slice overlap with DC motors on GP8..GP15 / Slices 4..7!)
 */

/**
 * @brief Tunable physical geometry and Inverse Kinematics parameters for the robotic arm.
 *        All lengths are in centimeters (cm) and angles are in degrees.
 *        Edit default values here or modify at runtime via arm.config().
 */
struct ArmGeometryConfig {
    // Physical link lengths (pivot-to-pivot straight-line distances, in cm)
    float l1Cm                 = 9.8f;   // J1 pivot to J2 pivot (98 mm)
    float l2Cm                 = 7.0f;   // J2 pivot to J3 pivot (70 mm)
    float l3Cm                 = 12.0f;  // J3 pivot to gripper grasping center (120 mm)

    // Mounting offsets relative to ground and front ultrasonic sensor (in cm)
    float zBaseCm              = 7.2f;   // Height from floor up to J1 pivot axis (72 mm)
    float xOffsetCm            = 5.0f;   // Horizontal offset from J1 pivot to front US face (J1 is 5 cm behind US)
                                         // Formula: x_from_J1 = sensorDistanceCm + xOffsetCm
                                         // (+value if front US is ahead of J1, -value if behind)

    // Default grasping target parameters
    float defaultPickHeightCm  = 4.5f;   // Default object grasp height above floor (clears floor & prevents wheelie!)
    float approachFromVertDeg  = 30.0f;  // Gripper pitch angle away from vertical downward (0 = straight down)
                                         // Physical angle from +X horizontal: phi = -90 + approachFromVertDeg (-60 deg)
    float pitchSearchWindowDeg = 25.0f;  // Fallback +/- pitch search window if exact angle exceeds a joint limit
    float hoverLiftJ1Deg       = 18.0f;  // J1 upward lift (deg) above target before descending / after grasping
    float minJointClearanceCm  = 1.5f;   // Minimum allowed height of J2/J3 joints above ground during IK

    // Mechanical fine-tuning angle offsets (degrees added to IK-solved servo angles)
    // -5 deg on J2 compensates mild downward elastic/gear flex of the single 9g SER0049 under gravity
    float j1OffsetDeg          = 0.0f;
    float j2OffsetDeg          = -5.0f;
    float j3OffsetDeg          = 0.0f;

    // Carry (rest-while-holding) pose after PICK completes (matches PARK so J1..J3 auto-release)
    // J1=40, J2=170, J3=40 keeps gripper dead-level horizontal at z ≈ 10 cm (below LiDAR, above front US)
    float carryJ1Deg           = 40.0f;
    float carryJ2Deg           = 170.0f;
    float carryJ3Deg           = 40.0f;
};

/**
 * @brief Output of the 2D Inverse Kinematics solver.
 */
struct ArmIKSolution {
    bool  reachable    = false;
    float j1Deg        = 90.0f;   // Solved servo angle for J1 (Base)
    float j2Deg        = 90.0f;   // Solved servo angle for J2 (Elbow)
    float j3Deg        = 90.0f;   // Solved servo angle for J3 (Wrist)
    float usedPhiDeg   = -60.0f;  // Actual gripper pitch angle (CCW from +X horizontal)
    float targetXCm    = 0.0f;    // Resolved horizontal distance from J1 pivot (cm)
    float targetZCm    = 0.0f;    // Resolved height above floor (cm)
};

class ServoArm {
public:
    // =========================================================================
    // 1. Hardware Pin Assignments (Cytron Motion 2350 Pro Servo Ports 1..5)
    // =========================================================================
    static constexpr uint8_t PIN_J1_S1   = 1; // GP1 - Base Left  (SER0049, PWM0-B)
    static constexpr uint8_t PIN_J1_S2   = 0; // GP0 - Base Right (SER0049, PWM0-A, inverted)
    static constexpr uint8_t PIN_J2      = 2; // GP2 - Elbow      (SER0049, PWM1-A)
    static constexpr uint8_t PIN_J3      = 3; // GP3 - Wrist      (MG90S,   PWM1-B)
    static constexpr uint8_t PIN_J4_GRIP = 4; // GP4 - Gripper    (MG90S,   PWM2-A)

    // Standard 50Hz servo PWM timing (20,000 us period at 1 MHz tick)
    static constexpr uint16_t PWM_WRAP_US    = 19999; // 20,000 ticks @ 1 us/tick = 50.000 Hz
    static constexpr float    SER0049_MIN_US = 500.0f;
    static constexpr float    SER0049_MAX_US = 2500.0f;
    static constexpr float    MG90S_MIN_US   = 500.0f;
    static constexpr float    MG90S_MAX_US   = 2400.0f;

    // Gripper limits & presets (modify GRIP_OPEN here; auto-release tracks it automatically)
    static constexpr float GRIP_MIN   = 30.0f;
    static constexpr float GRIP_MAX   = 90.0f;
    static constexpr float GRIP_CLOSE = 30.0f;
    static constexpr float GRIP_OPEN  = 90.0f;

    // Ready (unfolded), Safe Transit, & Park (rest / auto-release) presets
    // READY_J2=65, READY_J3=115 keeps gripper horizontal while reducing cantilever load on J2 (SER0049)
    static constexpr float READY_J1        = 90.0f;
    static constexpr float READY_J2        = 65.0f;
    static constexpr float READY_J3        = 115.0f;
    static constexpr float SAFE_TRANSIT_J1 = 65.0f; // Safe clearance pose between rear LiDAR tower & front camera
    static constexpr float SAFE_TRANSIT_J2 = 85.0f; // Midpoint J2 angle so Link 2 never swings back into rear LiDAR
    static constexpr float CLEAR_LIDAR_J1  = 95.0f; // Forward J1 angle before opening J2 past 85 deg

    static constexpr float PARK_J1  = 40.0f;
    static constexpr float PARK_J2  = 170.0f;
    static constexpr float PARK_J3  = 40.0f;     // Horizontal forward at z ≈ 10 cm (clears LiDAR & front US)
    static constexpr float PARK_J4  = GRIP_OPEN; // Open & relaxed

    // Anti-vibration & smooth-motion timing constants
    static constexpr uint32_t UPDATE_INTERVAL_MS    = 20;   // 50Hz non-blocking update tick
    static constexpr uint32_t WAKE_STABILIZE_MS     = 100;  // Hold initial angle before ramping (5 PWM cycles; eliminates J1 shudder)
    static constexpr uint32_t RELEASE_SETTLE_MS     = 220;  // Settle time at rest angle before 0% duty
    static constexpr uint32_t SEQ_PAUSE_MS          = 150;  // Inter-joint damping pause (stops inertia without overloading J2)
    static constexpr float    RELEASE_TOLERANCE_DEG = 0.5f; // Tolerance to trigger auto-release

    static constexpr uint8_t NUM_JOINTS = 4;
    static constexpr uint8_t MAX_QUEUE  = 20;

    ServoArm();

    // =========================================================================
    // 2. Lifecycle & Main Loop Tick
    // =========================================================================

    /**
     * @brief Initializes all 5 RP2350 hardware PWM channels at 50Hz, 0% duty cycle (relaxed).
     *        Assumes the physical arm starts near the rest pose (40, 170, 40, GRIP_OPEN).
     */
    void begin();

    /**
     * @brief Non-blocking 50Hz motion scheduler. Call continuously inside loop().
     */
    void update();

    // =========================================================================
    // 3. Inverse Kinematics & Configuration Access
    // =========================================================================

    /**
     * @brief Access mutable arm geometry & IK calibration config.
     */
    ArmGeometryConfig& config() { return config_; }
    const ArmGeometryConfig& config() const { return config_; }

    /**
     * @brief Solves 2D 3-DOF Inverse Kinematics for a target object.
     * @param distanceFromSensorCm Horizontal distance from front ultrasonic sensor face (cm).
     * @param heightGroundCm       Target grasping height above ground (cm). Pass <= 0 to use defaultPickHeightCm.
     * @return ArmIKSolution containing reachability flag and solved (J1, J2, J3) servo angles.
     */
    ArmIKSolution solveIK(float distanceFromSensorCm, float heightGroundCm = -1.0f) const;

    // =========================================================================
    // 4. High-Level Arm Command API & UART Dispatcher
    // =========================================================================

    /**
     * @brief Executes an incoming ArmCommandPacket received from ESP32-S3 over UART.
     * @return true if accepted and scheduled, false if rejected (check getLastError()).
     */
    bool handleCommandPacket(const ArmCommandPacket& pkt);

    /**
     * @brief Full autonomous PICK sequence:
     *        Open -> Hover above target -> Lower onto object -> Close gripper (hold torque) ->
     *        Lift clear -> Fold J3->J2->J1 to carry/rest pose (keeping J4 closed).
     *        Final state on completion: ArmState::HOLDING.
     */
    bool cmdPick(float distanceFromSensorCm, float heightGroundCm = -1.0f);

    /**
     * @brief Full autonomous DROP/PLACE sequence:
     *        Hover above target -> Lower object -> Open gripper (auto-release) ->
     *        Lift clear -> Fold J3->J2->J1 to park pose (all joints auto-release).
     *        Final state on completion: ArmState::IDLE.
     */
    bool cmdDrop(float distanceFromSensorCm, float heightGroundCm = -1.0f);

    /** @brief Unfold bottom-up (J1 -> J2 -> J3) to READY pose (90, 90, 90). */
    void cmdReady();

    /** @brief Fold top-down (lifting J1 to 90 if leaning forward, then J4 -> J3 -> J2 -> J1) to PARK pose (40, 170, 40, OPEN) and auto-release all joints. */
    void cmdPark();

    /** @brief Open gripper to GRIP_OPEN (auto-releases J4 upon arrival). */
    void cmdOpenGripper();

    /** @brief Close gripper to GRIP_CLOSE (keeps J4 energized to hold gripping force). */
    void cmdCloseGripper();

    /** @brief Move a single joint (idx 0..3 for J1..J4) to a target angle (deg). */
    bool cmdMoveJoint(uint8_t idx, float targetDeg);

    /** @brief Stop all active/queued motion immediately while preserving energized joints. */
    void stopAllMotion();

    /** @brief Stop all motion and immediately cut PWM (0% duty) on all 5 servos. */
    void cmdRelaxAll();

    // =========================================================================
    // 5. Status & Safety Queries
    // =========================================================================
    ArmState getState() const { return state_; }
    ArmError getLastError() const { return lastError_; }

    /**
     * @brief Returns true when it is safe for the Mecanum drivetrain wheels to drive
     *        (only when arm is safely parked in IDLE or HOLDING).
     */
    bool canDriveWheels() const {
        return state_ == ArmState::IDLE || state_ == ArmState::HOLDING;
    }

    bool isBusy() const { return state_ == ArmState::BUSY; }
    float getJointAngle(uint8_t idx) const { return (idx < NUM_JOINTS) ? joints_[idx].currAngle : 0.0f; }
    bool isJointAttached(uint8_t idx) const { return (idx < NUM_JOINTS) ? joints_[idx].isAttached : false; }

private:
    struct Joint {
        float    minAngle;
        float    maxAngle;
        float    releaseAngle;      // Resting angle where PWM automatically turns off
        float    currAngle;         // Current tracked angle (no physical feedback)
        float    moveStartAngle;
        float    targetAngle;
        uint32_t normalSpeedMs;     // Normal travel speed (ms/deg)
        uint32_t wakeSpeedMs;       // Slower speed for first move out of relaxed state
        uint32_t moveStartTime;
        uint32_t moveDuration;
        bool     isAttached;
        bool     isMoving;
        bool     pendingRelease;
        bool     waitingRelease;
        uint32_t releaseStartTime;
    };

    struct QueueItem {
        uint8_t idx;
        float   target;
    };

    // RP2350 Native Hardware PWM HAL
    void halInitSlice(uint8_t slice);
    void halInitPin(uint8_t pin);
    void halInitAll();
    void halWriteJoint(uint8_t idx, float angle);
    void halEnableJoint(uint8_t idx);
    void halDisableJoint(uint8_t idx);
    static float angleToPulseUs(float angle, float minUs, float maxUs);

    // Sequential Motion Engine
    bool startJointMove(uint8_t idx, float newTarget);
    void enqueueMove(uint8_t idx, float target, bool allowCoalesce = true);
    void resetMotionQueue();
    bool solveIKForPitch(float xTipCm, float zTipGroundCm, float phiDeg, ArmIKSolution& out) const;
    ArmState inferStationaryState() const;

    ArmGeometryConfig config_{};
    Joint             joints_[NUM_JOINTS];
    QueueItem         moveQueue_[MAX_QUEUE];
    uint8_t           queueCount_       = 0;
    int8_t            activeJoint_      = -1;
    uint32_t          seqCooldownUntil_ = 0;
    uint32_t          lastUpdateTime_   = 0;

    ArmState          state_            = ArmState::IDLE;
    ArmState          postTaskState_    = ArmState::IDLE;
    ArmError          lastError_        = ArmError::NONE;
    bool              hasActiveTask_    = false;
    bool              inferStateOnDone_ = false;
};
