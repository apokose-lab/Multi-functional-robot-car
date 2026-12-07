#pragma once
#include <Arduino.h>
#include <RobotProtocol.h>

/**
 * @file MotorPID.h
 * @brief 4-channel DC motor H-bridge driver, quadrature encoder reader, and
 *        closed-loop PID + Feed-Forward controller with automatic encoder
 *        polarity detection and runaway protection (Cytron Motion 2350 Pro).
 */
class MotorPID
{
public:
    static constexpr uint8_t NUM_MOTORS = 4;

    static constexpr float PULSES_PER_REV = 680.0f;
    static constexpr float KP             = 1.2f;
    static constexpr float KI             = 2.2f;
    static constexpr float KD             = 0.02f;
    static constexpr float KFF            = 1.6f;

    void                 begin();
    void                 setTargets(uint8_t mode, const int16_t targets[NUM_MOTORS]);
    void                 stopAll();
    void                 update(uint32_t intervalMs = 20);
    MotionFeedbackPacket buildFeedbackPacket(uint32_t uptimeMs);

    // Bench diagnostic for encoder wiring and polarity (USB console command "encraw").
    // Runs each motor forward in open loop for ENCRAW_RUN_MS, one at a time, and prints
    // the raw quadrature count change (before the encDir_ correction) and the phase A/B
    // pulse counts. Blocking for about 3.6 s; wheels must be off the ground.
    static constexpr int16_t  ENCRAW_PWM      = 80;
    static constexpr uint32_t ENCRAW_RUN_MS   = 600;
    static constexpr uint32_t ENCRAW_PAUSE_MS = 300;
    void                      runEncoderRawDiagnostic(Print& out);

private:
    void setMotorHardware(uint8_t i, int16_t pwm);

    uint8_t pidMode_                 = 1;
    int16_t targetVal_[NUM_MOTORS]   = {0, 0, 0, 0};
    int16_t appliedPWM_[NUM_MOTORS]  = {0, 0, 0, 0};
    int16_t measuredRPM_[NUM_MOTORS] = {0, 0, 0, 0};
    float   filteredRPM_[NUM_MOTORS] = {0, 0, 0, 0};

    int8_t  encDir_[NUM_MOTORS]         = {1, 1, 1, -1};
    uint8_t wrongSignTicks_[NUM_MOTORS] = {0, 0, 0, 0};
    uint8_t zeroPulseTicks_[NUM_MOTORS] = {0, 0, 0, 0};

    long     prevEncCount_[NUM_MOTORS] = {0, 0, 0, 0};
    uint32_t prevPulseA_[NUM_MOTORS]   = {0, 0, 0, 0};
    uint32_t prevPulseB_[NUM_MOTORS]   = {0, 0, 0, 0};

    float integralErr_[NUM_MOTORS] = {0, 0, 0, 0};
    float prevErr_[NUM_MOTORS]     = {0, 0, 0, 0};

    unsigned long lastPIDTime_ = 0;
};
