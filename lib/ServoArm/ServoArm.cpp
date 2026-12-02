#include "ServoArm.h"
#include <math.h>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

/**
 * @file ServoArm.cpp
 * @brief Implementation of the RP2350 native-PWM 4-DOF Robotic Arm controller
 *        and 2D 3-DOF Inverse Kinematics engine for the Cytron Motion 2350 Pro.
 */

namespace {
    constexpr float kDegToRad = 0.017453292519943295f;
    constexpr float kRadToDeg = 57.29577951308232f;
}

ServoArm::ServoArm() {
    // Initialize joint definitions:
    //   - J1 (dual SER0049): gentle wake (75 ms/deg) eliminates startup shudder; brisk already-awake (38 ms/deg)
    //     keeps J2's total extended hold time well under the SER0049 5s overload cutoff!
    //   - J2 (single 9g SER0049): balanced (26/34 ms/deg) — no inertia slam into LiDAR, no 5s timeout sag
    // All joints boot detached (0% duty) assuming physical arm rests near PARK (40, 170, 40, OPEN).
    joints_[0] = {15.0f,    165.0f,   PARK_J1, PARK_J1, PARK_J1, PARK_J1, 38, 75, 0, 0, false, false, false, false, 0}; // J1: Base (Dual SER0049)
    joints_[1] = { 5.0f,    175.0f,   PARK_J2, PARK_J2, PARK_J2, PARK_J2, 26, 34, 0, 0, false, false, false, false, 0}; // J2: Mid  (SER0049)
    joints_[2] = { 0.0f,    180.0f,   PARK_J3, PARK_J3, PARK_J3, PARK_J3, 18, 24, 0, 0, false, false, false, false, 0}; // J3: Wrist (MG90S)
    joints_[3] = {GRIP_MIN, GRIP_MAX, PARK_J4, PARK_J4, PARK_J4, PARK_J4, 14, 20, 0, 0, false, false, false, false, 0}; // J4: Gripper (MG90S)
}

// ============================================================================
// 1. RP2350 NATIVE HARDWARE PWM HAL (Zero Startup Spike, 50 Hz, 1 us Resolution)
// ============================================================================
void ServoArm::halInitPin(uint8_t pin) {
    // Drive pin solidly LOW before handing over to hardware PWM
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

void ServoArm::halInitSlice(uint8_t slice) {
    // Configure PWM slice so 1 tick = 1.0 us (1 MHz counter clock)
    // Wrap = 19999 => 20,000 us period = exact 50.000 Hz servo frame rate.
    const float clkDiv = static_cast<float>(clock_get_hz(clk_sys)) / 1000000.0f;
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, clkDiv);
    pwm_config_set_wrap(&cfg, PWM_WRAP_US);

    pwm_init(slice, &cfg, false);      // Configure while disabled
    pwm_set_both_levels(slice, 0, 0);  // 0% duty on both A and B channels (relaxed / LOW)
}

void ServoArm::halInitAll() {
    const uint8_t pins[5] = {PIN_J1_S1, PIN_J1_S2, PIN_J2, PIN_J3, PIN_J4_GRIP};

    // Step 1: Force all 5 servo signal lines LOW immediately
    for (uint8_t p : pins) {
        halInitPin(p);
    }

    // Step 2: Configure each unique PWM slice used by our 5 servo pins (Slices 0, 1, 2)
    uint8_t initializedSlices[5] = {255, 255, 255, 255, 255};
    uint8_t sliceCount = 0;
    for (uint8_t p : pins) {
        const uint8_t s = pwm_gpio_to_slice_num(p);
        bool seen = false;
        for (uint8_t i = 0; i < sliceCount; i++) {
            if (initializedSlices[i] == s) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            halInitSlice(s);
            initializedSlices[sliceCount++] = s;
        }
    }

    // Step 3: Route pins to PWM peripheral (still at 0% duty) and start slices
    for (uint8_t p : pins) {
        gpio_set_function(p, GPIO_FUNC_PWM);
    }
    for (uint8_t i = 0; i < sliceCount; i++) {
        pwm_set_enabled(initializedSlices[i], true);
    }
}

float ServoArm::angleToPulseUs(float angle, float minUs, float maxUs) {
    const float a = constrain(angle, 0.0f, 180.0f);
    return minUs + (a / 180.0f) * (maxUs - minUs);
}

void ServoArm::halWriteJoint(uint8_t idx, float angle) {
    if (idx == 0) {
        // Dual opposing SER0049 servos on shared shaft (mechanically aligned, no software offset)
        const float a1 = constrain(angle, 0.0f, 180.0f);
        const float a2 = constrain(180.0f - a1, 0.0f, 180.0f);
        const uint16_t us1 = static_cast<uint16_t>(lroundf(angleToPulseUs(a1, SER0049_MIN_US, SER0049_MAX_US)));
        const uint16_t us2 = static_cast<uint16_t>(lroundf(angleToPulseUs(a2, SER0049_MIN_US, SER0049_MAX_US)));

        const uint8_t s1 = pwm_gpio_to_slice_num(PIN_J1_S1);
        const uint8_t s2 = pwm_gpio_to_slice_num(PIN_J1_S2);
        const uint8_t c1 = pwm_gpio_to_channel(PIN_J1_S1);
        const uint8_t c2 = pwm_gpio_to_channel(PIN_J1_S2);

        if (s1 == s2 && c1 != c2) {
            // Update both opposing base servos atomically in the same hardware clock cycle
            if (c1 == PWM_CHAN_A) {
                pwm_set_both_levels(s1, us1, us2);
            } else {
                pwm_set_both_levels(s1, us2, us1);
            }
        } else {
            pwm_set_chan_level(s1, c1, us1);
            pwm_set_chan_level(s2, c2, us2);
        }
    } else if (idx == 1) {
        const uint16_t us = static_cast<uint16_t>(lroundf(angleToPulseUs(angle, SER0049_MIN_US, SER0049_MAX_US)));
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J2), pwm_gpio_to_channel(PIN_J2), us);
    } else if (idx == 2) {
        const uint16_t us = static_cast<uint16_t>(lroundf(angleToPulseUs(angle, MG90S_MIN_US, MG90S_MAX_US)));
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J3), pwm_gpio_to_channel(PIN_J3), us);
    } else if (idx == 3) {
        const float a = constrain(angle, GRIP_MIN, GRIP_MAX);
        const uint16_t us = static_cast<uint16_t>(lroundf(angleToPulseUs(a, MG90S_MIN_US, MG90S_MAX_US)));
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J4_GRIP), pwm_gpio_to_channel(PIN_J4_GRIP), us);
    }
}

void ServoArm::halEnableJoint(uint8_t idx) {
    if (idx >= NUM_JOINTS || joints_[idx].isAttached) return;
    joints_[idx].isAttached = true;
    // Output exact current angle on the very first PWM cycle to eliminate startup jerk
    halWriteJoint(idx, joints_[idx].currAngle);
}

void ServoArm::halDisableJoint(uint8_t idx) {
    if (idx >= NUM_JOINTS) return;
    // Set duty cycle to 0% synchronously to relax the servo cleanly
    if (idx == 0) {
        const uint8_t s1 = pwm_gpio_to_slice_num(PIN_J1_S1);
        const uint8_t s2 = pwm_gpio_to_slice_num(PIN_J1_S2);
        if (s1 == s2 && pwm_gpio_to_channel(PIN_J1_S1) != pwm_gpio_to_channel(PIN_J1_S2)) {
            pwm_set_both_levels(s1, 0, 0);
        } else {
            pwm_set_chan_level(s1, pwm_gpio_to_channel(PIN_J1_S1), 0);
            pwm_set_chan_level(s2, pwm_gpio_to_channel(PIN_J1_S2), 0);
        }
    } else if (idx == 1) {
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J2), pwm_gpio_to_channel(PIN_J2), 0);
    } else if (idx == 2) {
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J3), pwm_gpio_to_channel(PIN_J3), 0);
    } else if (idx == 3) {
        pwm_set_chan_level(pwm_gpio_to_slice_num(PIN_J4_GRIP), pwm_gpio_to_channel(PIN_J4_GRIP), 0);
    }

    joints_[idx].isAttached     = false;
    joints_[idx].isMoving       = false;
    joints_[idx].pendingRelease = false;
    joints_[idx].waitingRelease = false;
    joints_[idx].targetAngle    = joints_[idx].currAngle;
}

void ServoArm::begin() {
    halInitAll();
    lastUpdateTime_ = millis();
    state_          = ArmState::IDLE;
    postTaskState_  = ArmState::IDLE;
    lastError_      = ArmError::NONE;
    hasActiveTask_  = false;
}

// ============================================================================
// 2. SEQUENTIAL MOTION ENGINE (Quintic S-Curve, 50 Hz Non-Blocking)
// ============================================================================
void ServoArm::resetMotionQueue() {
    queueCount_ = 0;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        joints_[i].isMoving       = false;
        joints_[i].pendingRelease = false;
        joints_[i].waitingRelease = false;
        joints_[i].targetAngle    = joints_[i].currAngle;
    }
    activeJoint_      = -1;
    seqCooldownUntil_ = millis();
    hasActiveTask_    = false;
}

bool ServoArm::startJointMove(uint8_t idx, float newTarget) {
    if (idx >= NUM_JOINTS) return false;
    Joint& j = joints_[idx];

    const float clamped       = constrain(newTarget, j.minAngle, j.maxAngle);
    const bool  shouldRelease = (fabsf(clamped - j.releaseAngle) <= RELEASE_TOLERANCE_DEG);
    const float dist          = fabsf(clamped - j.currAngle);

    // Already at target: if it is a release angle and still energized, schedule auto-release
    if (dist < 0.1f) {
        j.targetAngle = clamped;
        j.isMoving    = false;
        if (shouldRelease && j.isAttached) {
            j.pendingRelease   = true;
            j.waitingRelease   = true;
            j.releaseStartTime = millis();
            return true;
        }
        return false;
    }

    const bool wasDetached = !j.isAttached;
    if (wasDetached) {
        halEnableJoint(idx);
    }

    j.moveStartAngle = j.currAngle;
    j.targetAngle    = clamped;
    j.pendingRelease = shouldRelease;
    j.waitingRelease = false;

    // Use slower wake speed when energizing a joint from its relaxed state
    const uint32_t speedMs = wasDetached ? j.wakeSpeedMs : j.normalSpeedMs;
    const uint32_t minDur  = (idx == 0) ? 400UL : 220UL;
    const uint32_t calcDur = static_cast<uint32_t>(dist * static_cast<float>(speedMs));
    j.moveDuration  = (calcDur > minDur) ? calcDur : minDur;
    j.moveStartTime = millis() + (wasDetached ? WAKE_STABILIZE_MS : 0UL);
    j.isMoving      = true;
    return true;
}

void ServoArm::enqueueMove(uint8_t idx, float target, bool allowCoalesce) {
    if (idx >= NUM_JOINTS) return;
    const float clamped = constrain(target, joints_[idx].minAngle, joints_[idx].maxAngle);

    if (allowCoalesce) {
        // Update immediately if this joint is already active and no other moves are queued
        if (activeJoint_ == static_cast<int8_t>(idx) && queueCount_ == 0) {
            if (!startJointMove(idx, clamped)) {
                activeJoint_ = -1;
            }
            return;
        }

        // Coalesce repeated manual commands for the same queued joint
        for (uint8_t i = 0; i < queueCount_; i++) {
            if (moveQueue_[i].idx == idx) {
                moveQueue_[i].target = clamped;
                return;
            }
        }
    }

    if (queueCount_ < MAX_QUEUE) {
        moveQueue_[queueCount_].idx    = idx;
        moveQueue_[queueCount_].target = clamped;
        queueCount_++;
    }
}

ArmState ServoArm::inferStationaryState() const {
    const bool j1AtRest = fabsf(joints_[0].currAngle - PARK_J1) <= 1.5f;
    const bool j2AtRest = fabsf(joints_[1].currAngle - PARK_J2) <= 1.5f;
    const bool j3AtRest = fabsf(joints_[2].currAngle - PARK_J3) <= 1.5f;

    const bool j1AtCarry = fabsf(joints_[0].currAngle - config_.carryJ1Deg) <= 1.5f;
    const bool j2AtCarry = fabsf(joints_[1].currAngle - config_.carryJ2Deg) <= 1.5f;
    const bool j3AtCarry = fabsf(joints_[2].currAngle - config_.carryJ3Deg) <= 1.5f;

    const bool gripOpen  = fabsf(joints_[3].currAngle - GRIP_OPEN) <= 1.5f;

    if (j1AtRest && j2AtRest && j3AtRest && gripOpen) {
        return ArmState::IDLE;
    }
    if (j1AtCarry && j2AtCarry && j3AtCarry && !gripOpen) {
        return ArmState::HOLDING;
    }
    return ArmState::DEPLOYED;
}

void ServoArm::update() {
    const uint32_t now = millis();
    if (now - lastUpdateTime_ < UPDATE_INTERVAL_MS) return;
    lastUpdateTime_ = now;

    // 1. Interpolate active joint trajectory & process auto-release timers
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        Joint& j = joints_[i];

        if (j.isMoving) {
            const int32_t elapsed = static_cast<int32_t>(now - j.moveStartTime);
            if (elapsed < 0) continue; // Waiting for WAKE_STABILIZE_MS to finish

            float t = static_cast<float>(elapsed) / static_cast<float>(j.moveDuration);
            if (t >= 1.0f) {
                t          = 1.0f;
                j.isMoving = false;
            }

            // Quintic S-curve: zero velocity & zero acceleration at both endpoints
            const float eased = t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
            j.currAngle = j.moveStartAngle + (j.targetAngle - j.moveStartAngle) * eased;
            halWriteJoint(i, j.currAngle);

            if (!j.isMoving && j.pendingRelease) {
                j.waitingRelease   = true;
                j.releaseStartTime = now;
            }
        }

        if (j.waitingRelease && (now - j.releaseStartTime >= RELEASE_SETTLE_MS)) {
            halDisableJoint(i);
        }
    }

    // 2. Check if the currently active joint has fully settled/released
    if (activeJoint_ != -1) {
        const Joint& aj = joints_[activeJoint_];
        if (!aj.isMoving && !aj.waitingRelease) {
            activeJoint_      = -1;
            seqCooldownUntil_ = now + SEQ_PAUSE_MS; // Pause to damp robot chassis vibration
        }
    }

    // 3. Dispatch next queued joint once inter-joint damping pause expires
    while (activeJoint_ == -1 && queueCount_ > 0 && static_cast<int32_t>(now - seqCooldownUntil_) >= 0) {
        const QueueItem next = moveQueue_[0];
        for (uint8_t i = 1; i < queueCount_; i++) {
            moveQueue_[i - 1] = moveQueue_[i];
        }
        queueCount_--;

        if (startJointMove(next.idx, next.target)) {
            activeJoint_ = static_cast<int8_t>(next.idx);
        }
    }

    // 4. Transition arm state once all queued moves & auto-release settles finish
    if (hasActiveTask_ && activeJoint_ == -1 && queueCount_ == 0) {
        bool anyBusy = false;
        for (uint8_t i = 0; i < NUM_JOINTS; i++) {
            if (joints_[i].isMoving || joints_[i].waitingRelease) {
                anyBusy = true;
                break;
            }
        }
        if (!anyBusy) {
            hasActiveTask_ = false;
            state_         = inferStateOnDone_ ? inferStationaryState() : postTaskState_;
            inferStateOnDone_ = false;
        }
    }
}

// ============================================================================
// 3. 2D 3-DOF INVERSE KINEMATICS SOLVER (Sagittal Plane X-Z)
// ============================================================================
bool ServoArm::solveIKForPitch(float xTipCm, float zTipGroundCm, float phiDeg, ArmIKSolution& out) const {
    const float l1 = config_.l1Cm;
    const float l2 = config_.l2Cm;
    const float l3 = config_.l3Cm;

    // 1. Shift target height into J1 pivot frame (+X forward, +Z up)
    const float zRel   = zTipGroundCm - config_.zBaseCm;
    const float phiRad = phiDeg * kDegToRad;

    // 2. Back-calculate Wrist (J3) position from Gripper tip & desired approach pitch phi
    const float xw = xTipCm - l3 * cosf(phiRad);
    const float zw = zRel   - l3 * sinf(phiRad);

    // 3. Solve 2-link triangle (L1, L2) to Wrist (xw, zw) via Law of Cosines
    const float rSq = xw * xw + zw * zw;
    const float r   = sqrtf(rSq);
    if (r < 0.01f) return false;

    const float denom = 2.0f * l1 * l2;
    if (denom < 0.0001f) return false;

    float cosS2 = (rSq - l1 * l1 - l2 * l2) / denom;
    if (cosS2 < -1.0001f || cosS2 > 1.0001f) {
        return false; // Target is beyond reach (r > L1 + L2) or too close (r < |L1 - L2|)
    }
    cosS2 = constrain(cosS2, -1.0f, 1.0f);

    // Elbow-UP configuration:
    // Servo J2 directly equals the exterior bend angle s2 in [0..180 deg]
    //   s2 =   0 deg -> L2 straight in line with L1 (max reach)
    //   s2 =  90 deg -> L2 perpendicular to L1 pointing forward
    //   s2 = 180 deg -> L2 folded back parallel to L1
    const float s2Rad = acosf(cosS2);
    const float s2Deg = s2Rad * kRadToDeg;

    // Base link physical angle theta1 (CCW from +X forward):
    //   theta1 = atan2(zw, xw) + atan2(L2 * sin(s2), L1 + L2 * cos(s2))
    const float gammaRad  = atan2f(zw, xw);
    const float psiRad    = atan2f(l2 * sinf(s2Rad), l1 + l2 * cosf(s2Rad));
    const float theta1Rad = gammaRad + psiRad;
    const float theta1Deg = theta1Rad * kRadToDeg;

    // Map physical link angles to hardware servo angles:
    //   J1: 90 deg = vertical (+90), 40 deg = tilted back (+140) => s1 = 180 - theta1
    //   J2: s2 = exterior bend angle directly
    //   J3: 90 deg = straight with L2, increasing J3 pitches gripper downward => s3 = theta12 + 90 - phi
    const float theta12Deg = theta1Deg - s2Deg;
    const float s1Deg      = 180.0f - theta1Deg;
    const float s3Deg      = theta12Deg + 90.0f - phiDeg;

    // Floor collision guard for elbow (J2) and wrist (J3) joints
    const float zJ2Ground = config_.zBaseCm + l1 * sinf(theta1Rad);
    const float zJ3Ground = config_.zBaseCm + zw;
    if (zJ2Ground < config_.minJointClearanceCm || zJ3Ground < config_.minJointClearanceCm) {
        return false;
    }

    // Apply optional fine-tuning mechanical offsets
    const float j1Cmd = s1Deg + config_.j1OffsetDeg;
    const float j2Cmd = s2Deg + config_.j2OffsetDeg;
    const float j3Cmd = s3Deg + config_.j3OffsetDeg;

    // Verify all 3 servo angles lie within safe mechanical limits
    if (j1Cmd < joints_[0].minAngle || j1Cmd > joints_[0].maxAngle) return false;
    if (j2Cmd < joints_[1].minAngle || j2Cmd > joints_[1].maxAngle) return false;
    if (j3Cmd < joints_[2].minAngle || j3Cmd > joints_[2].maxAngle) return false;

    out.reachable  = true;
    out.j1Deg      = j1Cmd;
    out.j2Deg      = j2Cmd;
    out.j3Deg      = j3Cmd;
    out.usedPhiDeg = phiDeg;
    out.targetXCm  = xTipCm;
    out.targetZCm  = zTipGroundCm;
    return true;
}

ArmIKSolution ServoArm::solveIK(float distanceFromSensorCm, float heightGroundCm) const {
    ArmIKSolution sol;
    const float xTipCm = distanceFromSensorCm + config_.xOffsetCm;
    const float zTipCm = (heightGroundCm > 0.0f) ? heightGroundCm : config_.defaultPickHeightCm;

    // Preferred gripper pitch: approachFromVertDeg away from vertical downward (-90 deg)
    // Example: approachFromVertDeg = 30 => phi = -60 deg from +X horizontal
    const float preferredPhi = -90.0f + config_.approachFromVertDeg;

    // Try exact preferred approach angle first
    if (solveIKForPitch(xTipCm, zTipCm, preferredPhi, sol)) {
        return sol;
    }

    // Fallback: search symmetrically in 5-degree steps within +/- pitchSearchWindowDeg
    const float maxWindow = fabsf(config_.pitchSearchWindowDeg);
    for (float delta = 5.0f; delta <= maxWindow + 0.01f; delta += 5.0f) {
        if (solveIKForPitch(xTipCm, zTipCm, preferredPhi + delta, sol)) {
            return sol;
        }
        if (solveIKForPitch(xTipCm, zTipCm, preferredPhi - delta, sol)) {
            return sol;
        }
    }

    sol.reachable = false;
    sol.targetXCm = xTipCm;
    sol.targetZCm = zTipCm;
    return sol;
}

// ============================================================================
// 4. HIGH-LEVEL ARM COMMAND API & UART DISPATCHER
// ============================================================================
bool ServoArm::cmdPick(float distanceFromSensorCm, float heightGroundCm) {
    if (state_ == ArmState::BUSY) {
        lastError_ = ArmError::BUSY_REJECTED;
        return false;
    }

    const ArmIKSolution sol = solveIK(distanceFromSensorCm, heightGroundCm);
    if (!sol.reachable) {
        lastError_ = ArmError::IK_UNREACHABLE;
        return false;
    }

    // Compute safe transit angles so J2 NEVER swings backward into the rear LiDAR tower
    // and NEVER grazes the front camera mount during unfold or retract.
    const float j1Hover       = constrain(sol.j1Deg - config_.hoverLiftJ1Deg,
                                          joints_[0].minAngle, joints_[0].maxAngle);
    const float j1SafeLift    = (j1Hover > SAFE_TRANSIT_J1) ? SAFE_TRANSIT_J1 : j1Hover;
    const bool  needs2StageJ2 = (sol.j2Deg < SAFE_TRANSIT_J2 - 2.0f);
    const float j1ForwardClear = (sol.j1Deg < CLEAR_LIDAR_J1) ? sol.j1Deg : CLEAR_LIDAR_J1;

    resetMotionQueue();
    // 1. Open gripper before approaching
    enqueueMove(3, GRIP_OPEN, false);
    // 2. Lift J1 to SAFE_TRANSIT_J1 (65 deg) to clear front camera mount
    enqueueMove(0, SAFE_TRANSIT_J1, false);
    if (needs2StageJ2) {
        // Stage 2a: Open J2 to SAFE_TRANSIT_J2 (85 deg, pointing forward-up, well clear of rear LiDAR!)
        enqueueMove(1, SAFE_TRANSIT_J2, false);
        // Stage 2b: Lean J1 forward to 95 deg away from LiDAR before opening J2 further
        enqueueMove(0, j1ForwardClear, false);
        enqueueMove(1, sol.j2Deg, false);
    } else {
        enqueueMove(1, sol.j2Deg, false);
    }
    enqueueMove(2, sol.j3Deg, false);
    // 3. Lower J1 smoothly onto the object in one continuous S-curve
    enqueueMove(0, sol.j1Deg, false);
    // 4. Grasp object (J4 stays energized at GRIP_CLOSE to hold torque!)
    enqueueMove(3, GRIP_CLOSE, false);
    // 5. Retract safely: keep J1 forward of LiDAR until J2 folds back to >= 85 deg!
    if (needs2StageJ2) {
        const float j1LiftClear = (j1Hover > CLEAR_LIDAR_J1) ? CLEAR_LIDAR_J1 : j1Hover;
        enqueueMove(0, j1LiftClear, false);
        enqueueMove(2, config_.carryJ3Deg, false);
        enqueueMove(1, SAFE_TRANSIT_J2, false);
        enqueueMove(0, SAFE_TRANSIT_J1, false);
    } else {
        enqueueMove(0, j1SafeLift, false);
        enqueueMove(2, config_.carryJ3Deg, false);
    }
    // 6. Finish folding to horizontal carry/rest pose WITHOUT releasing J4
    enqueueMove(1, config_.carryJ2Deg, false);
    enqueueMove(0, config_.carryJ1Deg, false);

    postTaskState_ = ArmState::HOLDING;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
    return true;
}

bool ServoArm::cmdDrop(float distanceFromSensorCm, float heightGroundCm) {
    if (state_ == ArmState::BUSY) {
        lastError_ = ArmError::BUSY_REJECTED;
        return false;
    }

    const ArmIKSolution sol = solveIK(distanceFromSensorCm, heightGroundCm);
    if (!sol.reachable) {
        lastError_ = ArmError::IK_UNREACHABLE;
        return false;
    }

    const float j1Hover        = constrain(sol.j1Deg - config_.hoverLiftJ1Deg,
                                           joints_[0].minAngle, joints_[0].maxAngle);
    const float j1SafeLift     = (j1Hover > SAFE_TRANSIT_J1) ? SAFE_TRANSIT_J1 : j1Hover;
    const bool  needs2StageJ2  = (sol.j2Deg < SAFE_TRANSIT_J2 - 2.0f);
    const float j1ForwardClear = (sol.j1Deg < CLEAR_LIDAR_J1) ? sol.j1Deg : CLEAR_LIDAR_J1;

    resetMotionQueue();
    // 1. Lift J1 to SAFE_TRANSIT_J1 (65 deg), then 2-stage unfold J2 so it never hits rear LiDAR
    enqueueMove(0, SAFE_TRANSIT_J1, false);
    if (needs2StageJ2) {
        enqueueMove(1, SAFE_TRANSIT_J2, false);
        enqueueMove(0, j1ForwardClear, false);
        enqueueMove(1, sol.j2Deg, false);
    } else {
        enqueueMove(1, sol.j2Deg, false);
    }
    enqueueMove(2, sol.j3Deg, false);
    // 2. Lower J1 smoothly to drop spot in one continuous S-curve
    enqueueMove(0, sol.j1Deg, false);
    // 3. Open gripper to release object (J4 auto-releases PWM after settling)
    enqueueMove(3, GRIP_OPEN, false);
    // 4. Retract safely clear of rear LiDAR & front camera
    if (needs2StageJ2) {
        const float j1LiftClear = (j1Hover > CLEAR_LIDAR_J1) ? CLEAR_LIDAR_J1 : j1Hover;
        enqueueMove(0, j1LiftClear, false);
        enqueueMove(2, PARK_J3, false);
        enqueueMove(1, SAFE_TRANSIT_J2, false);
        enqueueMove(0, SAFE_TRANSIT_J1, false);
    } else {
        enqueueMove(0, j1SafeLift, false);
        enqueueMove(2, PARK_J3, false);
    }
    // 5. Finish folding to horizontal PARK pose (all joints auto-release)
    enqueueMove(1, PARK_J2, false);
    enqueueMove(0, PARK_J1, false);

    postTaskState_ = ArmState::IDLE;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
    return true;
}

void ServoArm::cmdReady() {
    resetMotionQueue();
    // 2-stage unfold via J1=65 -> J2=85 -> J1=90 -> J2=65 -> J3=115 (clears both camera & rear LiDAR!)
    if (joints_[0].currAngle < SAFE_TRANSIT_J1 - 2.0f || joints_[1].currAngle > 120.0f) {
        enqueueMove(0, SAFE_TRANSIT_J1, false);
        enqueueMove(1, SAFE_TRANSIT_J2, false);
        enqueueMove(0, READY_J1, false);
        enqueueMove(1, READY_J2, false);
    } else {
        enqueueMove(0, READY_J1, false);
        enqueueMove(1, READY_J2, false);
    }
    enqueueMove(2, READY_J3, false);

    postTaskState_ = ArmState::DEPLOYED;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
}

void ServoArm::cmdPark() {
    resetMotionQueue();
    // Open gripper & orient wrist first, fold J2 to >= 85 before tilting J1 back to 65 (clears LiDAR & camera!)
    enqueueMove(3, PARK_J4, false);
    enqueueMove(2, PARK_J3, false);
    if (joints_[1].currAngle < SAFE_TRANSIT_J2 - 2.0f) {
        enqueueMove(1, SAFE_TRANSIT_J2, false);
    }
    if (joints_[0].currAngle > SAFE_TRANSIT_J1 + 2.0f) {
        enqueueMove(0, SAFE_TRANSIT_J1, false);
    }
    enqueueMove(1, PARK_J2, false);
    enqueueMove(0, PARK_J1, false);

    postTaskState_ = ArmState::IDLE;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
}

void ServoArm::cmdOpenGripper() {
    enqueueMove(3, GRIP_OPEN, true);
    postTaskState_ = (state_ == ArmState::HOLDING || state_ == ArmState::IDLE)
                         ? ArmState::IDLE
                         : ArmState::DEPLOYED;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
}

void ServoArm::cmdCloseGripper() {
    enqueueMove(3, GRIP_CLOSE, true);
    postTaskState_ = (state_ == ArmState::IDLE || state_ == ArmState::HOLDING)
                         ? ArmState::HOLDING
                         : ArmState::DEPLOYED;
    state_         = ArmState::BUSY;
    hasActiveTask_ = true;
    lastError_     = ArmError::NONE;
}

bool ServoArm::cmdMoveJoint(uint8_t idx, float targetDeg) {
    if (idx >= NUM_JOINTS) {
        lastError_ = ArmError::INVALID_PARAM;
        return false;
    }
    enqueueMove(idx, targetDeg, true);
    postTaskState_    = ArmState::DEPLOYED;
    inferStateOnDone_ = true;
    state_            = ArmState::BUSY;
    hasActiveTask_    = true;
    lastError_        = ArmError::NONE;
    return true;
}

void ServoArm::stopAllMotion() {
    resetMotionQueue();
    state_     = inferStationaryState();
    lastError_ = ArmError::NONE;
}

void ServoArm::cmdRelaxAll() {
    resetMotionQueue();
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        halDisableJoint(i);
    }
    state_     = ArmState::IDLE;
    lastError_ = ArmError::NONE;
}

bool ServoArm::handleCommandPacket(const ArmCommandPacket& pkt) {
    switch (static_cast<ArmCommandType>(pkt.cmd)) {
        case ArmCommandType::PICK:
            return cmdPick(pkt.param1, pkt.param2);
        case ArmCommandType::DROP:
            return cmdDrop(pkt.param1, pkt.param2);
        case ArmCommandType::READY:
            cmdReady();
            return true;
        case ArmCommandType::PARK:
            cmdPark();
            return true;
        case ArmCommandType::OPEN_GRIPPER:
            cmdOpenGripper();
            return true;
        case ArmCommandType::CLOSE_GRIPPER:
            cmdCloseGripper();
            return true;
        case ArmCommandType::MOVE_JOINT:
            if (pkt.joint_id < 1 || pkt.joint_id > NUM_JOINTS) {
                lastError_ = ArmError::INVALID_PARAM;
                return false;
            }
            return cmdMoveJoint(pkt.joint_id - 1, pkt.param1);
        case ArmCommandType::STOP:
            stopAllMotion();
            return true;
        case ArmCommandType::RELAX_ALL:
            cmdRelaxAll();
            return true;
        case ArmCommandType::NONE:
        default:
            lastError_ = ArmError::INVALID_PARAM;
            return false;
    }
}
