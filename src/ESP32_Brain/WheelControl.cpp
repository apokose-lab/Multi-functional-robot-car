#include "WheelControl.h"

void SmartWheelController::begin(Stream& serialPort)
{
    serial_ = &serialPort;
    stopImmediate();
}

void SmartWheelController::setTarget(int16_t vx, int16_t vy, int16_t omega, PidControlMode mode)
{
    if (diagActive_)
    {
        return;
    }
    targetVx_    = constrain(vx, -MAX_SAFE_PWM, MAX_SAFE_PWM);
    targetVy_    = constrain(vy, -MAX_SAFE_PWM, MAX_SAFE_PWM);
    targetOmega_ = constrain(omega, -MAX_SAFE_PWM, MAX_SAFE_PWM);
    mode_        = mode;
}

void SmartWheelController::stopImmediate()
{
    diagActive_ = false;
    targetVx_ = targetVy_ = targetOmega_ = 0;
    rampedVx_ = rampedVy_ = rampedOmega_ = 0.0f;
    for (int i = 0; i < 4; ++i)
    {
        integral_[i] = 0.0f;
        cmdPwm_[i]   = 0;
    }
    transmitZero();
}

void SmartWheelController::brakeBlockedAxes(bool blockX, bool blockY, bool blockSpin)
{
    bool changed = false;
    if (blockX && rampedVx_ != 0.0f)
    {
        rampedVx_ = 0.0f;
        targetVx_ = 0;
        changed   = true;
    }
    if (blockY && rampedVy_ != 0.0f)
    {
        rampedVy_ = 0.0f;
        targetVy_ = 0;
        changed   = true;
    }
    if (blockSpin && rampedOmega_ != 0.0f)
    {
        rampedOmega_ = 0.0f;
        targetOmega_ = 0;
        changed      = true;
    }
    if (changed && targetVx_ == 0 && targetVy_ == 0 && targetOmega_ == 0)
    {
        for (int i = 0; i < 4; ++i)
        {
            integral_[i] = 0.0f;
            cmdPwm_[i]   = 0;
        }
        transmitZero();
    }
}

void SmartWheelController::startWheelDiagnostic()
{
    diagActive_   = true;
    diagStep_     = 0;
    diagStepAtMs_ = millis();
    for (int i = 0; i < 4; ++i)
    {
        integral_[i]    = 0.0f;
        diagPeakRpm_[i] = 0;
    }
}

void SmartWheelController::update()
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
    lastTickMs_    = now;

    if (diagActive_)
    {
        runDiagnosticTick(now);
        return;
    }

    // Anti-brownout progressive soft-start (+7 PWM per 20ms = ~0.28s ramp to 100 PWM)
    // + instant crisp braking (-38 PWM per 20ms) + mandatory zero-crossing pause on reversals!
    rampedVx_    = slewStep(rampedVx_, static_cast<float>(targetVx_), 7.5f, 38.0f);
    rampedVy_    = slewStep(rampedVy_, static_cast<float>(targetVy_), 7.5f, 38.0f);
    rampedOmega_ = slewStep(rampedOmega_, static_cast<float>(targetOmega_), 8.0f, 40.0f);

    // X-configuration mecanum inverse kinematics, scaled so no wheel exceeds MAX_SAFE_PWM
    float raw[MecanumKinematics::NUM_WHEELS];
    MecanumKinematics::inverse(rampedVx_, rampedVy_, rampedOmega_, raw);
    MecanumKinematics::normalize(raw, static_cast<float>(MAX_SAFE_PWM));

    ControlPacket pkt{};
    if (mode_ == PidControlMode::DRIVER_HW_PID && allEncodersHealthy())
    {
        pkt.pid_enable = 1;
        for (int i = 0; i < 4; ++i)
        {
            const int16_t rpmSet = static_cast<int16_t>(std::lround((raw[i] / 255.0f) * MAX_RPM));
            pkt.target_val[i]    = rpmSet;
            cmdPwm_[i]           = static_cast<int16_t>(std::lround(raw[i]));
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
                cmdPwm_[i]   = 0;
            }
            else
            {
                const float measRpm = correctedRpm(i);
                const float err     = targetRpm - measRpm;
                integral_[i]        = constrain(integral_[i] + err * dt, -35.0f, 35.0f);
                float out           = KFF * targetRpm + KP * err + KI * integral_[i];
                // Cap closed-loop correction within +/-40 PWM of open-loop demand to prevent brownout spikes
                out        = constrain(out, raw[i] - 40.0f, raw[i] + 40.0f);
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
            integral_[i]      = 0.0f;
            cmdPwm_[i]        = static_cast<int16_t>(constrain(std::lround(raw[i]), -MAX_SAFE_PWM, MAX_SAFE_PWM));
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

void SmartWheelController::sendArmCommand(ArmCommandType cmd, uint8_t jointId, float param1, float param2)
{
    if (serial_ == nullptr) return;
    ArmCommandPacket pkt{};
    pkt.cmd      = static_cast<uint8_t>(cmd);
    pkt.joint_id = jointId;
    pkt.param1   = param1;
    pkt.param2   = param2;
    sendPacket(*serial_, pkt);
}

float SmartWheelController::slewStep(float current, float target, float accelStep, float decelStep)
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

    const bool  decelerating = std::fabs(target) < std::fabs(current);
    const float maxDelta     = decelerating ? decelStep : accelStep;
    const float diff         = target - current;
    if (std::fabs(diff) <= maxDelta) return target;
    return current + (diff > 0.0f ? maxDelta : -maxDelta);
}

void SmartWheelController::observeEncoderHealthAndPolarity()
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
                        encSign_[i]     = -encSign_[i];
                        integral_[i]    = 0.0f;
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

void SmartWheelController::runDiagnosticTick(unsigned long now)
{
    const unsigned long elapsed  = now - diagStepAtMs_;
    const int           wheel    = diagStep_ / 2;
    const bool          spinning = (diagStep_ % 2) == 0;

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
        const int16_t r       = std::abs(feedback_.actual_rpm[wheel]);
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

void SmartWheelController::transmitZero()
{
    if (serial_ == nullptr) return;
    ControlPacket pkt{};
    pkt.pid_enable = 0;
    pkt.buzzer_cmd = buzzerPending_;
    buzzerPending_ = 0;
    sendPacket(*serial_, pkt);
}
