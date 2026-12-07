#pragma once

#include <Arduino.h>
#include <MecanumKinematics.h>
#include <RobotConstants.h>
#include <RobotProtocol.h>
#include <cmath>
#include <cstdint>

enum class PidControlMode : uint8_t
{
    OPEN_LOOP_RAMPED = 0, // Smooth anti-brownout ramped PWM (DEFAULT — safe without encoders)
    SMART_ESP_PID    = 1, // Closed-loop RPM equalizer on ESP32 (auto-falls back if encoders dead)
    DRIVER_HW_PID    = 2  // Onboard Motion 2350 Pro hardware PID
};

/**
 * @file WheelControl.h
 * @brief Anti-brownout Mecanum wheel controller with progressive soft-start ramping,
 *        zero-crossing H-bridge reversal protection (prevents 2x stall-current battery dips
 *        that previously reset ESP32-S3), automatic dead-encoder detection, and 4-wheel test.
 */
class SmartWheelController
{
public:
    static constexpr float   MAX_RPM      = RobotConstants::WHEEL_MAX_RPM;
    static constexpr int16_t MAX_SAFE_PWM = 185; // Protects 2S battery / 5V rail from 4-motor stall brownout
    static constexpr float   KFF          = 1.45f;
    static constexpr float   KP           = 0.85f;
    static constexpr float   KI           = 1.10f;

    void begin(Stream& serialPort);

    void setTarget(int16_t vx, int16_t vy, int16_t omega, PidControlMode mode);

    void stopImmediate();

    // Obstacle brake: sets the blocked axis to 0 PWM without ramping (no current peak, no coasting)
    // and stops the blocked axis immediately instead of coasting through a ramp
    void brakeBlockedAxes(bool blockX, bool blockY, bool blockSpin);

    void triggerBeep() { buzzerPending_ = 1; }

    void startWheelDiagnostic();

    bool isDiagnosticRunning() const { return diagActive_; }

    void update();

    bool isDriverAlive(uint32_t timeoutMs = 400) const
    {
        return lastFeedbackMs_ != 0 && (millis() - lastFeedbackMs_) < timeoutMs;
    }

    bool allEncodersHealthy() const { return encAlive_[0] && encAlive_[1] && encAlive_[2] && encAlive_[3]; }

    int16_t correctedRpm(int wheel) const
    {
        if (wheel < 0 || wheel >= 4) return 0;
        return static_cast<int16_t>(feedback_.actual_rpm[wheel] * encSign_[wheel]);
    }

    int16_t rawRpm(int wheel) const { return (wheel >= 0 && wheel < 4) ? feedback_.actual_rpm[wheel] : 0; }

    int16_t appliedPwm(int wheel) const { return (wheel >= 0 && wheel < 4) ? feedback_.actual_pwm[wheel] : 0; }

    int8_t encoderSign(int wheel) const { return (wheel >= 0 && wheel < 4) ? encSign_[wheel] : 1; }

    PidControlMode mode() const { return mode_; }

    void sendArmCommand(ArmCommandType cmd, uint8_t jointId = 0, float param1 = 0.0f, float param2 = 0.0f);

    void armPick(float distCm) { sendArmCommand(ArmCommandType::PICK, 0, distCm, -1.0f); }
    void armPickAt(float distCm, float heightCm) { sendArmCommand(ArmCommandType::PICK, 0, distCm, heightCm); }
    void armDrop(float distCm) { sendArmCommand(ArmCommandType::DROP, 0, distCm, -1.0f); }
    void armDropAt(float distCm, float heightCm) { sendArmCommand(ArmCommandType::DROP, 0, distCm, heightCm); }
    void armReady() { sendArmCommand(ArmCommandType::READY); }
    void armPark() { sendArmCommand(ArmCommandType::PARK); }
    void armOpenGripper() { sendArmCommand(ArmCommandType::OPEN_GRIPPER); }
    void armCloseGripper() { sendArmCommand(ArmCommandType::CLOSE_GRIPPER); }
    void armMoveJoint(uint8_t jointId, float angleDeg)
    {
        sendArmCommand(ArmCommandType::MOVE_JOINT, jointId, angleDeg, 0.0f);
    }
    void armStop() { sendArmCommand(ArmCommandType::STOP); }
    void armRelax() { sendArmCommand(ArmCommandType::RELAX_ALL); }

    ArmState getArmState() const { return static_cast<ArmState>(feedback_.arm_state); }
    ArmError getArmError() const { return static_cast<ArmError>(feedback_.arm_error); }

private:
    static float slewStep(float current, float target, float accelStep, float decelStep);

    void observeEncoderHealthAndPolarity();

    void runDiagnosticTick(unsigned long now);

    void transmitZero();

    Stream*        serial_ = nullptr;
    PidControlMode mode_   = PidControlMode::OPEN_LOOP_RAMPED;

    int16_t targetVx_    = 0;
    int16_t targetVy_    = 0;
    int16_t targetOmega_ = 0;
    float   rampedVx_    = 0.0f;
    float   rampedVy_    = 0.0f;
    float   rampedOmega_ = 0.0f;

    float   integral_[4]{0, 0, 0, 0};
    int16_t cmdPwm_[4]{0, 0, 0, 0};
    int8_t  encSign_[4]{1, 1, 1, 1};
    uint8_t invertVotes_[4]{0, 0, 0, 0};
    uint8_t encHealthScore_[4]{0, 0, 0, 0};
    bool    encAlive_[4]{false, false, false, false};
    uint8_t buzzerPending_ = 0;

    bool          diagActive_   = false;
    int           diagStep_     = 0;
    unsigned long diagStepAtMs_ = 0;
    int16_t       diagPeakRpm_[4]{0, 0, 0, 0};

    PacketParser<MotionFeedbackPacket, 0xBB, 0x66> feedbackParser_;
    MotionFeedbackPacket                           feedback_{};
    unsigned long                                  lastFeedbackMs_ = 0;
    unsigned long                                  lastTickMs_     = 0;
};
