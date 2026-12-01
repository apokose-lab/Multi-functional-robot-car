#include "AsyncUltrasonic.h"
#include <esp_timer.h>
#include <cmath>

#ifndef ARDUINO_ISR_ATTR
#define ARDUINO_ISR_ATTR
#endif

AsyncUltrasonicArray* AsyncUltrasonicArray::s_instance = nullptr;

void AsyncUltrasonicArray::begin()
{
    s_instance = this;
    for (uint8_t i = 0; i < COUNT; ++i)
    {
        pinMode(channels_[i].trigPin, OUTPUT);
        digitalWrite(channels_[i].trigPin, LOW);
        pinMode(channels_[i].echoPin, INPUT_PULLDOWN);
    }
    attachInterrupt(digitalPinToInterrupt(channels_[0].echoPin), isr0, CHANGE);
    attachInterrupt(digitalPinToInterrupt(channels_[1].echoPin), isr1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(channels_[2].echoPin), isr2, CHANGE);
}

void AsyncUltrasonicArray::pushSample(Channel& ch, float mm)
{
    const float prevMm = ch.lastRawMm;
    ch.lastRawMm = mm;
    ch.lastSampleMs = millis();
    ch.newSample = true;

    ch.samplesMm[ch.sampleIdx] = mm;
    ch.sampleIdx = (ch.sampleIdx + 1) % 3;
    if (ch.sampleCount < 3) ++ch.sampleCount;

    if (ch.sampleCount == 1)
    {
        ch.filteredMm = mm;
        return;
    }
    if (ch.sampleCount == 2)
    {
        ch.filteredMm = (mm < prevMm) ? mm : (0.5f * (mm + prevMm));
        return;
    }

    const float med = median3(ch.samplesMm[0], ch.samplesMm[1], ch.samplesMm[2]);

    // Fast-attack obstacle rule:
    // If both the new ping and the previous ping see an object (< 850 mm), react IMMEDIATELY
    // to the closer distance without waiting an extra cycle for a 3-sample median!
    // Conversely, a single isolated EMI glitch in open space (prev == 2000 -> 50 -> 2000) is still rejected!
    if (mm < 550.0f && prevMm < 850.0f)
    {
        ch.filteredMm = (mm < med) ? mm : med;
    }
    else
    {
        ch.filteredMm = med;
    }
}

void AsyncUltrasonicArray::update()
{
    const unsigned long nowMs = millis();
    const uint32_t nowUs = static_cast<uint32_t>(esp_timer_get_time());

    if (activeIdx_ < COUNT)
    {
        const uint8_t idx = activeIdx_;
        Channel& ch = channels_[idx];
        const bool done = ch.echoDone;
        const bool timedOut = (nowUs - triggerSentUs_) >= ECHO_WINDOW_US;

        if (done || timedOut)
        {
            activeIdx_ = 255;
            ch.waitingFall = false;

            if (done)
            {
                const uint32_t dur = ch.pulseUs;
                // Ignore < 35 us sub-6mm electrical switching spikes on motor PWM wires
                if (dur >= 35 && dur <= ECHO_WINDOW_US)
                {
                    // Speed of sound = 0.343 mm/us -> one-way distance = dur * 0.1715 mm
                    const float distMm = dur * 0.1715f;
                    if (distMm < 25.0f)
                    {
                        // Object pressed right against sensor (< 2.5 cm) -> 0 mm BLOCKED (never 2000 mm!)
                        pushSample(ch, 0.0f);
                    }
                    else if (distMm <= 2300.0f)
                    {
                        const float gap = distMm - ch.insetMm;
                        const float clamped = gap <= 0.0f ? 0.0f : (gap > OPEN_SPACE_MM ? OPEN_SPACE_MM : gap);
                        pushSample(ch, clamped);
                    }
                    else
                    {
                        pushSample(ch, OPEN_SPACE_MM);
                    }
                }
            }
            else
            {
                // No measurable return. The mapper must never clear glass from this value.
                if (digitalRead(ch.echoPin) == LOW)
                {
                    pushSample(ch, OPEN_SPACE_MM);
                }
            }
        }
        return;
    }

    if (nowMs - lastTriggerMs_ < PING_INTERVAL_MS)
    {
        return;
    }

    const uint8_t candIdx = SCHEDULE[schedPos_];
    schedPos_ = (schedPos_ + 1) & 0x03;
    Channel& ch = channels_[candIdx];

    // If an HC-SR04 clone still holds ECHO HIGH from a previous long echo, wait one slot
    if (digitalRead(ch.echoPin) == HIGH)
    {
        lastTriggerMs_ = nowMs;
        return;
    }

    lastTriggerMs_ = nowMs;
    ch.echoDone = false;
    ch.waitingFall = false;
    ch.pulseUs = 0;
    activeIdx_ = candIdx;

    digitalWrite(ch.trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(ch.trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(ch.trigPin, LOW);
    triggerSentUs_ = static_cast<uint32_t>(esp_timer_get_time());
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::handleEdge(uint8_t idx)
{
    if (idx != activeIdx_)
    {
        return; // Ignore crosstalk or bounce on inactive channels!
    }
    Channel& ch = channels_[idx];
    if (ch.echoDone) return;
    const uint32_t t = static_cast<uint32_t>(esp_timer_get_time());
    if (digitalRead(ch.echoPin) == HIGH)
    {
        ch.riseUs = t;
        ch.waitingFall = true;
    }
    else if (ch.waitingFall)
    {
        ch.pulseUs = t - ch.riseUs;
        ch.waitingFall = false;
        ch.echoDone = true;
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr0()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(0);
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr1()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(1);
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr2()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(2);
    }
}
