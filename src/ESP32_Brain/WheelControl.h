#pragma once

#include <Arduino.h>
#include <MecanumKinematics.h>
#include <RobotProtocol.h>
#include <cmath>
#include <cstdint>

enum class PidControlMode : uint8_t
{
    OPEN_LOOP_RAMPED = 0, // Smooth anti-brownout ramped PWM (DEFAULT — safe without encoders!)
    SMART_ESP_PID    = 1, // Closed-loop RPM equalizer on ESP32 (auto-falls back if encoders dead)
    DRIVER_HW_PID    = 2  // Onboard Motion 2350 Pro hardware PID
};

/**
 * @file WheelControl.h
 * @brief Anti-brownout Mecanum wheel controller with progressive soft-start ramping,
 *        zero-crossing H-bridge reversal protection (prevents 2x stall-current battery dips
 *        that previously reset ESP32-S3!), automatic dead-encoder detection, and 4-wheel test.
 */
class SmartWheelController
{
public:
    static constexpr float MAX_RPM = 110.0f;
    static constexpr int16_t MAX_SAFE_PWM = 185; // Protects 2S battery / 5V rail from 4-motor stall brownout
    static constexpr float KFF = 1.45f;
    static constexpr float KP  = 0.85f;
    static constexpr float KI  = 1.10f;

    void begin(Stream& serialPort)
    {
        serial_ = &serialPort;
        stopImmediate();
    }

    void setTarget(int16_t vx, int16_t vy, int16_t omega, PidControlMode mode)
    {
        if (diagActive_)
        {
            return;
        }
        targetVx_ = constrain(vx, -MAX_SAFE_PWM, MAX_SAFE_PWM);
        targetVy_ = constrain(vy, -MAX_SAFE_PWM, MAX_SAFE_PWM);
        targetOmega_ = constrain(omega, -MAX_SAFE_PWM, MAX_SAFE_PWM);
        mode_ = mode;
    }

    void stopImmediate()
    {
        diagActive_ = false;
        targetVx_ = targetVy_ = targetOmega_ = 0;
        rampedVx_ = rampedVy_ = rampedOmega_ = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            integral_[i] = 0.0f;
            cmdPwm_[i] = 0;
        }
        transmitZero();
    }

    // Zero-lag obstacle brake: cutting PWM to 0 draws zero battery current (no brownout!)
    // and stops the blocked axis immediately instead of coasting through a ramp!
    void brakeBlockedAxes(bool blockX, bool blockY, bool blockSpin)
    {
        bool changed = false;
        if (blockX && rampedVx_ != 0.0f)    { rampedVx_ = 0.0f; targetVx_ = 0; changed = true; }
        if (blockY && rampedVy_ != 0.0f)    { rampedVy_ = 0.0f; targetVy_ = 0; changed = true; }
        if (blockSpin && rampedOmega_ != 0.0f) { rampedOmega_ = 0.0f; targetOmega_ = 0; changed = true; }
        if (changed && targetVx_ == 0 && targetVy_ == 0 && targetOmega_ == 0)
        {
            for (int i = 0; i < 4; ++i)
            {
                integral_[i] = 0.0f;
                cmdPwm_[i] = 0;
            }
            transmitZero();
        }
    }

    void triggerBeep()
    {
        buzzerPending_ = 1;
    }

    void startWheelDiagnostic()
    {
        diagActive_ = true;
        diagStep_ = 0;
        diagStepAtMs_ = millis();
        for (int i = 0; i < 4; ++i)
        {
            integral_[i] = 0.0f;
            diagPeakRpm_[i] = 0;
        }
    }

    bool isDiagnosticRunning() const { return diagActive_; }

    void update()
    {
        const unsigned long now = millis();

        // 1. Read 25Hz feedback packets from Motion 2350 Pro
        if (serial_ != nullptr)
        {
            while (feedbackParser_.readFrom(*serial_, feedback_))
            {
                lastFeedbackMs_ = now;
                observeEncoderHealthAndPolarity();
            }
        }

        // 2. Run 50Hz (20ms) control loop & UART stream
        if (now - lastTickMs_ < 20)
        {
            return;
        }
        const float dt = (now - lastTickMs_) * 0.001f;
        lastTickMs_ = now;

        if (diagActive_)
        {
            runDiagnosticTick(now);
            return;
        }

        // Anti-brownout progressive soft-start (+7 PWM per 20ms = ~0.28s ramp to 100 PWM)
        // + instant crisp braking (-38 PWM per 20ms) + mandatory zero-crossing pause on reversals!
        rampedVx_    = slewStep(rampedVx_,    static_cast<float>(targetVx_),    7.5f, 38.0f);
        rampedVy_    = slewStep(rampedVy_,    static_cast<float>(targetVy_),    7.5f, 38.0f);
        rampedOmega_ = slewStep(rampedOmega_, static_cast<float>(targetOmega_), 8.0f, 40.0f);

        // X-configuration Mecanum inverse kinematics
        float raw[4] = {
            rampedVx_ - rampedVy_ - rampedOmega_, // M1: Front-Left
            rampedVx_ + rampedVy_ + rampedOmega_, // M2: Front-Right
            rampedVx_ + rampedVy_ - rampedOmega_, // M3: Rear-Left
            rampedVx_ - rampedVy_ + rampedOmega_  // M4: Rear-Right
        };

        float maxMag = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            const float m = std::fabs(raw[i]);
            if (m > maxMag) maxMag = m;
        }
        if (maxMag > static_cast<float>(MAX_SAFE_PWM))
        {
            const float scale = static_cast<float>(MAX_SAFE_PWM) / maxMag;
            for (int i = 0; i < 4; ++i) raw[i] *= scale;
        }

        ControlPacket pkt{};
        if (mode_ == PidControlMode::DRIVER_HW_PID && allEncodersHealthy())
        {
            pkt.pid_enable = 1;
            for (int i = 0; i < 4; ++i)
            {
                const int16_t rpmSet = static_cast<int16_t>(std::lround((raw[i] / 255.0f) * MAX_RPM));
                pkt.target_val[i] = rpmSet;
                cmdPwm_[i] = static_cast<int16_t>(std::lround(raw[i]));
            }
        }
        else if (mode_ == PidControlMode::SMART_ESP_PID && isDriverAlive(250) && allEncodersHealthy())
        {
            pkt.pid_enable = 0;
            for (int i = 0; i < 4; ++i)
            {
                const float targetRpm = (raw[i] / 255.0f) * MAX_RPM;
                if (std::fabs(targetRpm) < 2.5f)
                {
                    integral_[i] = 0.0f;
                    cmdPwm_[i] = 0;
                }
                else
                {
                    const float measRpm = correctedRpm(i);
                    const float err = targetRpm - measRpm;
                    integral_[i] = constrain(integral_[i] + err * dt, -35.0f, 35.0f);
                    float out = KFF * targetRpm + KP * err + KI * integral_[i];
                    // Cap closed-loop correction within +/-40 PWM of open-loop demand to prevent brownout spikes
                    out = constrain(out, raw[i] - 40.0f, raw[i] + 40.0f);
                    cmdPwm_[i] = static_cast<int16_t>(constrain(std::lround(out), -MAX_SAFE_PWM, MAX_SAFE_PWM));
                }
                pkt.target_val[i] = cmdPwm_[i];
            }
        }
        else
        {
            // Pure smooth open-loop PWM (default, and automatic fallback when encoders are unplugged)
            pkt.pid_enable = 0;
            for (int i = 0; i < 4; ++i)
            {
                integral_[i] = 0.0f;
                cmdPwm_[i] = static_cast<int16_t>(constrain(std::lround(raw[i]), -MAX_SAFE_PWM, MAX_SAFE_PWM));
                pkt.target_val[i] = cmdPwm_[i];
            }
        }

        pkt.buzzer_cmd = buzzerPending_;
        buzzerPending_ = 0;
        if (serial_ != nullptr)
        {
            sendPacket(*serial_, pkt);
        }
    }

    bool isDriverAlive(uint32_t timeoutMs = 400) const
    {
        return lastFeedbackMs_ != 0 && (millis() - lastFeedbackMs_) < timeoutMs;
    }

    bool allEncodersHealthy() const
    {
        return encAlive_[0] && encAlive_[1] && encAlive_[2] && encAlive_[3];
    }

    int16_t correctedRpm(int wheel) const
    {
        if (wheel < 0 || wheel >= 4) return 0;
        return static_cast<int16_t>(feedback_.actual_rpm[wheel] * encSign_[wheel]);
    }

    int16_t rawRpm(int wheel) const
    {
        return (wheel >= 0 && wheel < 4) ? feedback_.actual_rpm[wheel] : 0;
    }

    int16_t appliedPwm(int wheel) const
    {
        return (wheel >= 0 && wheel < 4) ? feedback_.actual_pwm[wheel] : 0;
    }

    int8_t encoderSign(int wheel) const
    {
        return (wheel >= 0 && wheel < 4) ? encSign_[wheel] : 1;
    }

    PidControlMode mode() const { return mode_; }

    void sendArmCommand(ArmCommandType cmd, uint8_t jointId = 0, float param1 = 0.0f, float param2 = 0.0f)
    {
        if (serial_ == nullptr) return;
        ArmCommandPacket pkt{};
        pkt.cmd = static_cast<uint8_t>(cmd);
        pkt.joint_id = jointId;
        pkt.param1 = param1;
        pkt.param2 = param2;
        sendPacket(*serial_, pkt);
    }

    void armPick(float distCm) { sendArmCommand(ArmCommandType::PICK, 0, distCm, -1.0f); }
    void armPickAt(float distCm, float heightCm) { sendArmCommand(ArmCommandType::PICK, 0, distCm, heightCm); }
    void armDrop(float distCm) { sendArmCommand(ArmCommandType::DROP, 0, distCm, -1.0f); }
    void armDropAt(float distCm, float heightCm) { sendArmCommand(ArmCommandType::DROP, 0, distCm, heightCm); }
    void armReady() { sendArmCommand(ArmCommandType::READY); }
    void armPark() { sendArmCommand(ArmCommandType::PARK); }
    void armOpenGripper() { sendArmCommand(ArmCommandType::OPEN_GRIPPER); }
    void armCloseGripper() { sendArmCommand(ArmCommandType::CLOSE_GRIPPER); }
    void armMoveJoint(uint8_t jointId, float angleDeg) { sendArmCommand(ArmCommandType::MOVE_JOINT, jointId, angleDeg, 0.0f); }
    void armStop() { sendArmCommand(ArmCommandType::STOP); }
    void armRelax() { sendArmCommand(ArmCommandType::RELAX_ALL); }

    ArmState getArmState() const { return static_cast<ArmState>(feedback_.arm_state); }
    ArmError getArmError() const { return static_cast<ArmError>(feedback_.arm_error); }

private:
    static float slewStep(float current, float target, float accelStep, float decelStep)
    {
        // Mandatory zero-crossing pause on direction reversal prevents 2x stall-current battery sag!
        if (current != 0.0f && (target * current < 0.0f))
        {
            if (std::fabs(current) <= decelStep) return 0.0f;
            return current + (current > 0.0f ? -decelStep : decelStep);
        }

        if (target == 0.0f && std::fabs(current) <= decelStep)
        {
            return 0.0f;
        }

        const bool decelerating = std::fabs(target) < std::fabs(current);
        const float maxDelta = decelerating ? decelStep : accelStep;
        const float diff = target - current;
        if (std::fabs(diff) <= maxDelta) return target;
        return current + (diff > 0.0f ? maxDelta : -maxDelta);
    }

    void observeEncoderHealthAndPolarity()
    {
        for (int i = 0; i < 4; ++i)
        {
            const int16_t pwm = feedback_.actual_pwm[i];
            const int16_t raw = feedback_.actual_rpm[i];
            if (std::abs(pwm) >= 75)
            {
                if (std::abs(raw) >= 14)
                {
                    if (encHealthScore_[i] < 10) ++encHealthScore_[i];
                    if (encHealthScore_[i] >= 4) encAlive_[i] = true;

                    const int16_t signedRpm = raw * encSign_[i];
                    if ((pwm > 0 && signedRpm < 0) || (pwm < 0 && signedRpm > 0))
                    {
                        if (++invertVotes_[i] >= 3)
                        {
                            encSign_[i] = -encSign_[i];
                            integral_[i] = 0.0f;
                            invertVotes_[i] = 0;
                        }
                    }
                    else
                    {
                        invertVotes_[i] = 0;
                    }
                }
                else if (std::abs(raw) <= 5)
                {
                    if (encHealthScore_[i] > 0) --encHealthScore_[i];
                    if (encHealthScore_[i] == 0) encAlive_[i] = false;
                }
            }
        }
    }

    void runDiagnosticTick(unsigned long now)
    {
        const unsigned long elapsed = now - diagStepAtMs_;
        const int wheel = diagStep_ / 2;
        const bool spinning = (diagStep_ % 2) == 0;

        if (wheel >= 4)
        {
            diagActive_ = false;
            transmitZero();
            return;
        }

        ControlPacket pkt{};
        pkt.pid_enable = 0;
        if (spinning)
        {
            pkt.target_val[wheel] = 95;
            const int16_t r = std::abs(feedback_.actual_rpm[wheel]);
            if (r > diagPeakRpm_[wheel]) diagPeakRpm_[wheel] = r;
            if (elapsed >= 450)
            {
                ++diagStep_;
                diagStepAtMs_ = now;
            }
        }
        else
        {
            if (elapsed >= 250)
            {
                ++diagStep_;
                diagStepAtMs_ = now;
            }
        }
        pkt.buzzer_cmd = buzzerPending_;
        buzzerPending_ = 0;
        if (serial_ != nullptr)
        {
            sendPacket(*serial_, pkt);
        }
    }

    void transmitZero()
    {
        if (serial_ == nullptr) return;
        ControlPacket pkt{};
        pkt.pid_enable = 0;
        pkt.buzzer_cmd = buzzerPending_;
        buzzerPending_ = 0;
        sendPacket(*serial_, pkt);
    }

    Stream* serial_ = nullptr;
    PidControlMode mode_ = PidControlMode::OPEN_LOOP_RAMPED;

    int16_t targetVx_ = 0;
    int16_t targetVy_ = 0;
    int16_t targetOmega_ = 0;
    float rampedVx_ = 0.0f;
    float rampedVy_ = 0.0f;
    float rampedOmega_ = 0.0f;

    float integral_[4]{0, 0, 0, 0};
    int16_t cmdPwm_[4]{0, 0, 0, 0};
    int8_t encSign_[4]{1, 1, 1, 1};
    uint8_t invertVotes_[4]{0, 0, 0, 0};
    uint8_t encHealthScore_[4]{0, 0, 0, 0};
    bool encAlive_[4]{false, false, false, false};
    uint8_t buzzerPending_ = 0;

    bool diagActive_ = false;
    int diagStep_ = 0;
    unsigned long diagStepAtMs_ = 0;
    int16_t diagPeakRpm_[4]{0, 0, 0, 0};

    PacketParser<MotionFeedbackPacket, 0xBB, 0x66> feedbackParser_;
    MotionFeedbackPacket feedback_{};
    unsigned long lastFeedbackMs_ = 0;
    unsigned long lastTickMs_ = 0;
};
