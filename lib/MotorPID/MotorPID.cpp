#include "MotorPID.h"

namespace {
    const uint8_t M_PINS[MotorPID::NUM_MOTORS][2] = {
        {14, 15}, // M1: Front-Left
        {13, 12}, // M2: Front-Right
        {10, 11}, // M3: Rear-Left
        {8, 9}    // M4: Rear-Right
    };

    // M1 encoder is wired to Maker Port GP28/GP29 so GP4 (Servo 5) stays free for J4 Gripper
    const uint8_t ENC_A[MotorPID::NUM_MOTORS] = {28, 6, 18, 26};
    const uint8_t ENC_B[MotorPID::NUM_MOTORS] = {29, 7, 19, 27};

    const int8_t MOTOR_DIR[MotorPID::NUM_MOTORS] = {1, 1, 1, 1};

    volatile long s_encCount[MotorPID::NUM_MOTORS]   = {0, 0, 0, 0};
    volatile uint32_t s_pulseA[MotorPID::NUM_MOTORS] = {0, 0, 0, 0};
    volatile uint32_t s_pulseB[MotorPID::NUM_MOTORS] = {0, 0, 0, 0};

    inline void handleEncA(uint8_t i) {
        s_pulseA[i]++;
        s_encCount[i] += digitalReadFast(ENC_B[i]) ? -1 : 1;
    }

    inline void handleEncB(uint8_t i) {
        s_pulseB[i]++;
    }

    void isrA0() { handleEncA(0); } void isrB0() { handleEncB(0); }
    void isrA1() { handleEncA(1); } void isrB1() { handleEncB(1); }
    void isrA2() { handleEncA(2); } void isrB2() { handleEncB(2); }
    void isrA3() { handleEncA(3); } void isrB3() { handleEncB(3); }
}

void MotorPID::begin() {
    analogWriteFreq(20000);
    analogWriteRange(255);

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        pinMode(M_PINS[i][0], OUTPUT);
        pinMode(M_PINS[i][1], OUTPUT);
        pinMode(ENC_A[i], INPUT_PULLUP);
        pinMode(ENC_B[i], INPUT_PULLUP);
    }

    attachInterrupt(digitalPinToInterrupt(ENC_A[0]), isrA0, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_B[0]), isrB0, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_A[1]), isrA1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_B[1]), isrB1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_A[2]), isrA2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_B[2]), isrB2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_A[3]), isrA3, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_B[3]), isrB3, RISING);

    stopAll();
    lastPIDTime_ = millis();
}

void MotorPID::setMotorHardware(uint8_t i, int16_t pwm) {
    pwm = constrain(pwm, -255, 255);
    appliedPWM_[i] = pwm;

    int16_t hwPwm = pwm * MOTOR_DIR[i];
    if (hwPwm > 0) {
        analogWrite(M_PINS[i][0], hwPwm);
        analogWrite(M_PINS[i][1], 0);
    } else if (hwPwm < 0) {
        analogWrite(M_PINS[i][0], 0);
        analogWrite(M_PINS[i][1], -hwPwm);
    } else {
        analogWrite(M_PINS[i][0], 0);
        analogWrite(M_PINS[i][1], 0);
    }
}

void MotorPID::stopAll() {
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        integralErr_[i]    = 0;
        prevErr_[i]        = 0;
        targetVal_[i]      = 0;
        wrongSignTicks_[i] = 0;
        zeroPulseTicks_[i] = 0;
        setMotorHardware(i, 0);
    }
}

void MotorPID::setTargets(uint8_t mode, const int16_t targets[NUM_MOTORS]) {
    if (mode != pidMode_) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            integralErr_[i] = 0;
            prevErr_[i]     = 0;
        }
        pidMode_ = mode;
    }

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        targetVal_[i] = targets[i];
    }
}

void MotorPID::update(uint32_t intervalMs) {
    unsigned long now = millis();
    if (now - lastPIDTime_ < intervalMs) {
        return;
    }

    float dt = (now - lastPIDTime_) / 1000.0f;
    if (dt <= 0.0f) {
        dt = intervalMs / 1000.0f;
    }
    lastPIDTime_ = now;

    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        noInterrupts();
        long count  = s_encCount[i];
        uint32_t pA = s_pulseA[i];
        uint32_t pB = s_pulseB[i];
        interrupts();

        long delta  = (count - prevEncCount_[i]) * encDir_[i];
        uint32_t dA = pA - prevPulseA_[i];
        uint32_t dB = pB - prevPulseB_[i];
        prevEncCount_[i] = count;
        prevPulseA_[i]   = pA;
        prevPulseB_[i]   = pB;

        const int8_t cmdSign = (appliedPWM_[i] >= 0) ? 1 : -1;
        float pulses = (dA > 0) ? (float)delta : ((float)dB * cmdSign);
        float rawRPM = (pulses / PULSES_PER_REV) * (60.0f / dt);

        // Auto-detect inverted quadrature Phase A/B wiring (prevents M2 PID runaway!)
        if (abs(appliedPWM_[i]) >= 55 && fabsf(rawRPM) >= 8.0f &&
            ((appliedPWM_[i] > 0 && rawRPM < 0.0f) || (appliedPWM_[i] < 0 && rawRPM > 0.0f))) {
            if (++wrongSignTicks_[i] >= 4) {
                encDir_[i] = -encDir_[i];
                rawRPM = -rawRPM;
                filteredRPM_[i] = -filteredRPM_[i];
                integralErr_[i] = 0.0f;
                wrongSignTicks_[i] = 0;
            }
        } else {
            wrongSignTicks_[i] = 0;
        }

        filteredRPM_[i] = 0.55f * filteredRPM_[i] + 0.45f * rawRPM;
        measuredRPM_[i] = (int16_t)roundf(filteredRPM_[i]);

        if (pidMode_ == 1) {
            float targetRPM = (float)targetVal_[i];
            if (fabsf(targetRPM) < 3.0f) {
                integralErr_[i] = 0;
                prevErr_[i]     = 0;
                zeroPulseTicks_[i] = 0;
                setMotorHardware(i, 0);
            } else {
                // Guard against disconnected encoder wire so wheel never runs away to 255 PWM
                if (dA == 0 && dB == 0 && abs(appliedPWM_[i]) >= 80) {
                    if (zeroPulseTicks_[i] < 50) zeroPulseTicks_[i]++;
                } else {
                    zeroPulseTicks_[i] = 0;
                }

                if (zeroPulseTicks_[i] >= 12) {
                    integralErr_[i] = 0;
                    float safeFF = KFF * targetRPM;
                    setMotorHardware(i, (int16_t)constrain(safeFF, -220.0f, 220.0f));
                } else {
                    float err = targetRPM - filteredRPM_[i];
                    integralErr_[i] = constrain(integralErr_[i] + err * dt, -70.0f, 70.0f);
                    float deriv = (err - prevErr_[i]) / dt;
                    prevErr_[i] = err;

                    float outPWM = (KFF * targetRPM) + (KP * err) + (KI * integralErr_[i]) + (KD * deriv);
                    setMotorHardware(i, (int16_t)constrain(outPWM, -255.0f, 255.0f));
                }
            }
        } else {
            integralErr_[i] = 0;
            prevErr_[i]     = 0;
            zeroPulseTicks_[i] = 0;
            setMotorHardware(i, targetVal_[i]);
        }
    }
}

MotionFeedbackPacket MotorPID::buildFeedbackPacket(uint32_t uptimeMs) {
    MotionFeedbackPacket fb;
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        fb.actual_pwm[i] = appliedPWM_[i];
        fb.actual_rpm[i] = measuredRPM_[i];
    }
    fb.uptime_ms = uptimeMs;
    fb.checksum  = calculateChecksum(fb);
    return fb;
}
