#pragma once

#include <Arduino.h>
#include <MecanumKinematics.h>
#include <RobotProtocol.h>
#include <cmath>
#include <cstdint>

enum class PidControlMode : uint8_t
{
    OPEN_LOOP_RAMPED = 0, // Smooth slew-rate ramped raw PWM
    SMART_ESP_PID    = 1, // Closed-loop RPM equalizer on ESP32 (auto-fixes M2 encoder sign!)
    DRIVER_HW_PID    = 2  // Onboard Motion 2350 Pro hardware PID
};

/**
 * @file WheelControl.h
 * @brief High-response Mecanum controller with slew-rate acceleration smoothing,
 *        ESP32-side closed-loop RPM synchronization, automatic encoder polarity
 *        detection (fixes M2 inverted encoder even without reflashing Motion 2350 Pro!),
 *        and 1-click sequential 4-wheel diagnostics.
 */
class SmartWheelController
{
public:
    static constexpr float MAX_RPM = 120.0f;
    static constexpr float KFF = 1.65f;
    static constexpr float KP  = 1.15f;
    static constexpr float KI  = 1.80f;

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
        targetVx_ = constrain(vx, -255, 255);
        targetVy_ = constrain(vy, -255, 255);
        targetOmega_ = constrain(omega, -255, 255);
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
                observeEncoderPolarity();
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

        // Smooth slew-rate limiter: crisp braking, smooth non-slipping acceleration
        rampedVx_    = slewStep(rampedVx_,    static_cast<float>(targetVx_),    24.0f, 55.0f);
        rampedVy_    = slewStep(rampedVy_,    static_cast<float>(targetVy_),    24.0f, 55.0f);
        rampedOmega_ = slewStep(rampedOmega_, static_cast<float>(targetOmega_), 26.0f, 60.0f);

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
        if (maxMag > 255.0f)
        {
            const float scale = 255.0f / maxMag;
            for (int i = 0; i < 4; ++i) raw[i] *= scale;
        }

        ControlPacket pkt{};
        if (mode_ == PidControlMode::DRIVER_HW_PID)
        {
            pkt.pid_enable = 1;
            for (int i = 0; i < 4; ++i)
            {
                const int16_t rpmSet = static_cast<int16_t>(std::lround((raw[i] / 255.0f) * MAX_RPM));
                pkt.target_val[i] = rpmSet;
                cmdPwm_[i] = static_cast<int16_t>(std::lround(raw[i]));
            }
        }
        else if (mode_ == PidControlMode::SMART_ESP_PID && isDriverAlive(250))
        {
            pkt.pid_enable = 0; // Send direct corrected PWM to Motion 2350 Pro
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
                    // Only apply integral if encoder is actually producing pulses
                    if (std::fabs(measRpm) > 1.5f || std::abs(cmdPwm_[i]) < 85)
                    {
                        const float err = targetRpm - measRpm;
                        integral_[i] = constrain(integral_[i] + err * dt, -55.0f, 55.0f);
                        const float out = KFF * targetRpm + KP * err + KI * integral_[i];
                        cmdPwm_[i] = static_cast<int16_t>(constrain(std::lround(out), -255L, 255L));
                    }
                    else
                    {
                        // Unplugged/stalled encoder fallback -> pure smooth feed-forward
                        integral_[i] = 0.0f;
                        cmdPwm_[i] = static_cast<int16_t>(constrain(std::lround(raw[i]), -255L, 255L));
                    }
                }
                pkt.target_val[i] = cmdPwm_[i];
            }
        }
        else
        {
            pkt.pid_enable = 0;
            for (int i = 0; i < 4; ++i)
            {
                integral_[i] = 0.0f;
                cmdPwm_[i] = static_cast<int16_t>(std::lround(raw[i]));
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

private:
    static float slewStep(float current, float target, float accelStep, float decelStep)
    {
        if (target == 0.0f && std::fabs(current) <= decelStep)
        {
            return 0.0f;
        }
        const bool decelerating = (std::fabs(target) < std::fabs(current)) || (target * current < 0.0f);
        const float maxDelta = decelerating ? decelStep : accelStep;
        const float diff = target - current;
        if (std::fabs(diff) <= maxDelta) return target;
        return current + (diff > 0.0f ? maxDelta : -maxDelta);
    }

    void observeEncoderPolarity()
    {
        for (int i = 0; i < 4; ++i)
        {
            const int16_t pwm = feedback_.actual_pwm[i];
            const int16_t rpm = feedback_.actual_rpm[i] * encSign_[i];
            if (std::abs(pwm) >= 65 && std::abs(rpm) >= 8)
            {
                if ((pwm > 0 && rpm < 0) || (pwm < 0 && rpm > 0))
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
        }
    }

    void runDiagnosticTick(unsigned long now)
    {
        // 4 wheels * (400ms spin + 200ms pause)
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
            pkt.target_val[wheel] = 115;
            const int16_t r = std::abs(feedback_.actual_rpm[wheel]);
            if (r > diagPeakRpm_[wheel]) diagPeakRpm_[wheel] = r;
            if (elapsed >= 400)
            {
                ++diagStep_;
                diagStepAtMs_ = now;
            }
        }
        else
        {
            if (elapsed >= 200)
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
    PidControlMode mode_ = PidControlMode::SMART_ESP_PID;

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
