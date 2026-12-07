#include "MotorPID.h"
#include "MotionPins.h"

namespace
{
static_assert(MotionPins::NUM_MOTORS == MotorPID::NUM_MOTORS, "Pin table and driver disagree on motor count");
const auto& M_PINS = MotionPins::MOTOR;
const auto& ENC_A  = MotionPins::ENC_A;
const auto& ENC_B  = MotionPins::ENC_B;

const int8_t MOTOR_DIR[MotorPID::NUM_MOTORS] = {1, 1, 1, 1};

volatile long     s_encCount[MotorPID::NUM_MOTORS] = {0, 0, 0, 0};
volatile uint32_t s_pulseA[MotorPID::NUM_MOTORS]   = {0, 0, 0, 0};
volatile uint32_t s_pulseB[MotorPID::NUM_MOTORS]   = {0, 0, 0, 0};

inline void handleEncA(uint8_t i)
{
    s_pulseA[i]++;
    s_encCount[i] += digitalReadFast(ENC_B[i]) ? -1 : 1;
}

inline void handleEncB(uint8_t i)
{
    s_pulseB[i]++;
}

void isrA0()
{
    handleEncA(0);
}
void isrB0()
{
    handleEncB(0);
}
void isrA1()
{
    handleEncA(1);
}
void isrB1()
{
    handleEncB(1);
}
void isrA2()
{
    handleEncA(2);
}
void isrB2()
{
    handleEncB(2);
}
void isrA3()
{
    handleEncA(3);
}
void isrB3()
{
    handleEncB(3);
}
} // namespace

void MotorPID::begin()
{
    analogWriteFreq(20000);
    analogWriteRange(255);

    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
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

void MotorPID::setMotorHardware(uint8_t i, int16_t pwm)
{
    pwm            = constrain(pwm, -255, 255);
    appliedPWM_[i] = pwm;

    int16_t hwPwm = pwm * MOTOR_DIR[i];
    if (hwPwm > 0)
    {
        analogWrite(M_PINS[i][0], hwPwm);
        analogWrite(M_PINS[i][1], 0);
    }
    else if (hwPwm < 0)
    {
        analogWrite(M_PINS[i][0], 0);
        analogWrite(M_PINS[i][1], -hwPwm);
    }
    else
    {
        analogWrite(M_PINS[i][0], 0);
        analogWrite(M_PINS[i][1], 0);
    }
}

void MotorPID::stopAll()
{
    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        integralErr_[i]    = 0;
        prevErr_[i]        = 0;
        targetVal_[i]      = 0;
        wrongSignTicks_[i] = 0;
        zeroPulseTicks_[i] = 0;
        setMotorHardware(i, 0);
    }
}

void MotorPID::runEncoderRawDiagnostic(Print& out)
{
    static const char* const NAMES[NUM_MOTORS] = {"M1 FL", "M2 FR", "M3 RL", "M4 RR"};
    stopAll();
    out.printf("[ENCRAW] pwm=%d run=%lums per motor\n", ENCRAW_PWM, (unsigned long)ENCRAW_RUN_MS);

    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        noInterrupts();
        const long     count0 = s_encCount[i];
        const uint32_t a0     = s_pulseA[i];
        const uint32_t b0     = s_pulseB[i];
        interrupts();

        setMotorHardware(i, ENCRAW_PWM);
        delay(ENCRAW_RUN_MS);
        setMotorHardware(i, 0);
        delay(ENCRAW_PAUSE_MS); // let the wheel coast down so trailing pulses are counted

        noInterrupts();
        const long     count1 = s_encCount[i];
        const uint32_t a1     = s_pulseA[i];
        const uint32_t b1     = s_pulseB[i];
        interrupts();

        out.printf("[ENCRAW] %s rawCount=%+ld pulsesA=%lu pulsesB=%lu encDir=%d\n", NAMES[i], count1 - count0,
                   (unsigned long)(a1 - a0), (unsigned long)(b1 - b0), encDir_[i]);
    }

    // Re-baseline the PID measurement so the counts taken here do not show up as one
    // large speed sample on the next update().
    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        noInterrupts();
        prevEncCount_[i] = s_encCount[i];
        prevPulseA_[i]   = s_pulseA[i];
        prevPulseB_[i]   = s_pulseB[i];
        interrupts();
        filteredRPM_[i] = 0.0f;
        measuredRPM_[i] = 0;
    }
    stopAll();
    lastPIDTime_ = millis();
    out.println("[ENCRAW] done (rawCount > 0 means the encoder counts up when driven forward)");
}

void MotorPID::setTargets(uint8_t mode, const int16_t targets[NUM_MOTORS])
{
    if (mode != pidMode_)
    {
        for (uint8_t i = 0; i < NUM_MOTORS; i++)
        {
            integralErr_[i] = 0;
            prevErr_[i]     = 0;
        }
        pidMode_ = mode;
    }

    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        targetVal_[i] = targets[i];
    }
}

void MotorPID::update(uint32_t intervalMs)
{
    unsigned long now = millis();
    if (now - lastPIDTime_ < intervalMs)
    {
        return;
    }

    float dt = (now - lastPIDTime_) / 1000.0f;
    if (dt <= 0.0f)
    {
        dt = intervalMs / 1000.0f;
    }
    lastPIDTime_ = now;

    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        noInterrupts();
        long     count = s_encCount[i];
        uint32_t pA    = s_pulseA[i];
        uint32_t pB    = s_pulseB[i];
        interrupts();

        long     delta   = (count - prevEncCount_[i]) * encDir_[i];
        uint32_t dA      = pA - prevPulseA_[i];
        uint32_t dB      = pB - prevPulseB_[i];
        prevEncCount_[i] = count;
        prevPulseA_[i]   = pA;
        prevPulseB_[i]   = pB;

        const int8_t cmdSign = (appliedPWM_[i] >= 0) ? 1 : -1;
        float        pulses  = (dA > 0) ? (float)delta : ((float)dB * cmdSign);
        float        rawRPM  = (pulses / PULSES_PER_REV) * (60.0f / dt);

        // Auto-detect inverted quadrature Phase A/B wiring (prevents M2 PID runaway!)
        if (abs(appliedPWM_[i]) >= 55 && fabsf(rawRPM) >= 8.0f &&
            ((appliedPWM_[i] > 0 && rawRPM < 0.0f) || (appliedPWM_[i] < 0 && rawRPM > 0.0f)))
        {
            if (++wrongSignTicks_[i] >= 4)
            {
                encDir_[i]         = -encDir_[i];
                rawRPM             = -rawRPM;
                filteredRPM_[i]    = -filteredRPM_[i];
                integralErr_[i]    = 0.0f;
                wrongSignTicks_[i] = 0;
            }
        }
        else
        {
            wrongSignTicks_[i] = 0;
        }

        filteredRPM_[i] = 0.55f * filteredRPM_[i] + 0.45f * rawRPM;
        measuredRPM_[i] = (int16_t)roundf(filteredRPM_[i]);

        if (pidMode_ == 1)
        {
            float targetRPM = (float)targetVal_[i];
            if (fabsf(targetRPM) < 3.0f)
            {
                integralErr_[i]    = 0;
                prevErr_[i]        = 0;
                zeroPulseTicks_[i] = 0;
                setMotorHardware(i, 0);
            }
            else
            {
                // Guard against disconnected encoder wire so wheel never runs away to 255 PWM
                if (dA == 0 && dB == 0 && abs(appliedPWM_[i]) >= 80)
                {
                    if (zeroPulseTicks_[i] < 50) zeroPulseTicks_[i]++;
                }
                else
                {
                    zeroPulseTicks_[i] = 0;
                }

                if (zeroPulseTicks_[i] >= 12)
                {
                    integralErr_[i] = 0;
                    float safeFF    = KFF * targetRPM;
                    setMotorHardware(i, (int16_t)constrain(safeFF, -220.0f, 220.0f));
                }
                else
                {
                    float err       = targetRPM - filteredRPM_[i];
                    integralErr_[i] = constrain(integralErr_[i] + err * dt, -70.0f, 70.0f);
                    float deriv     = (err - prevErr_[i]) / dt;
                    prevErr_[i]     = err;

                    float outPWM = (KFF * targetRPM) + (KP * err) + (KI * integralErr_[i]) + (KD * deriv);
                    setMotorHardware(i, (int16_t)constrain(outPWM, -255.0f, 255.0f));
                }
            }
        }
        else
        {
            integralErr_[i]    = 0;
            prevErr_[i]        = 0;
            zeroPulseTicks_[i] = 0;
            setMotorHardware(i, targetVal_[i]);
        }
    }
}

MotionFeedbackPacket MotorPID::buildFeedbackPacket(uint32_t uptimeMs)
{
    MotionFeedbackPacket fb;
    for (uint8_t i = 0; i < NUM_MOTORS; i++)
    {
        fb.actual_pwm[i] = appliedPWM_[i];
        fb.actual_rpm[i] = measuredRPM_[i];
    }
    fb.uptime_ms = uptimeMs;
    fb.checksum  = calculateChecksum(fb);
    return fb;
}
