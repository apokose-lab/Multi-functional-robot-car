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
        channels_[i].filteredMm = OPEN_SPACE_MM;
        channels_[i].lastRawMm  = OPEN_SPACE_MM;
    }
    attachInterrupt(digitalPinToInterrupt(channels_[0].echoPin), isr0, CHANGE);
    attachInterrupt(digitalPinToInterrupt(channels_[1].echoPin), isr1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(channels_[2].echoPin), isr2, CHANGE);
}

void AsyncUltrasonicArray::pushSample(Channel& ch, float mm)
{
    const float prevMm = ch.lastRawMm;
    ch.lastRawMm       = mm;
    ch.stuckHighCount  = 0;

    ch.samplesMm[ch.sampleIdx] = mm;
    ch.sampleIdx               = (ch.sampleIdx + 1) % 3;
    if (ch.sampleCount < 3) ++ch.sampleCount;

    // Immediate bumper-contact protection
    if (mm <= 45.0f)
    {
        ch.filteredMm = mm;
        return;
    }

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

    // Fast-attack approaching obstacle rule:
    // If both the new ping and the previous ping see an object (< 950 mm), react IMMEDIATELY
    // to the closer distance without waiting for a 3-sample median!
    if (mm < 650.0f && prevMm < 950.0f)
    {
        ch.filteredMm = std::min(mm, med);
    }
    else
    {
        // Otherwise median-3 rejects isolated 1-ping EMI spikes in open space
        ch.filteredMm = med;
    }
}

void AsyncUltrasonicArray::update()
{
    const unsigned long nowMs = millis();
    const uint32_t      nowUs = static_cast<uint32_t>(esp_timer_get_time());

    if (activeIdx_ < COUNT)
    {
        const uint8_t idx      = activeIdx_;
        Channel&      ch       = channels_[idx];
        const bool    done     = ch.echoDone;
        const bool    timedOut = (nowUs - triggerSentUs_) >= ECHO_WINDOW_US;

        if (done || timedOut)
        {
            activeIdx_     = 255;
            ch.waitingFall = false;
            lastFinishMs_  = nowMs;

            if (done)
            {
                const uint32_t dur = ch.pulseUs;
                if (dur >= 35 && dur <= 13500) // ~6 mm .. 2315 mm
                {
                    // Speed of sound = 0.343 mm/us -> one-way distance = dur * 0.1715 mm
                    const float distMm = dur * 0.1715f;
                    if (distMm < 25.0f)
                    {
                        pushSample(ch, 0.0f);
                    }
                    else
                    {
                        const float gap     = distMm - ch.insetMm;
                        const float clamped = gap <= 0.0f ? 0.0f : (gap > OPEN_SPACE_MM ? OPEN_SPACE_MM : gap);
                        pushSample(ch, clamped);
                    }
                }
                else if (dur > 13500)
                {
                    // Distant echo or 37 ms HC-SR04 hardware no-echo pulse -> valid open space
                    pushSample(ch, OPEN_SPACE_MM);
                }
                // < 35 us switching glitch is ignored cleanly
            }
            else
            {
                // 42 ms timeout reached -> treat open space / no-return as OPEN_SPACE_MM, never 0 mm
                pushSample(ch, OPEN_SPACE_MM);
            }
        }
        return;
    }

    if (nowMs - lastFinishMs_ < POST_ECHO_SETTLE_MS)
    {
        return;
    }

    const uint8_t candIdx = SCHEDULE[schedPos_];
    Channel&      ch      = channels_[candIdx];

    // If an HC-SR04 clone still holds ECHO HIGH, wait 12 ms (and recover if unplugged/stuck > 3 checks)
    if (digitalRead(ch.echoPin) == HIGH)
    {
        if (nowMs - lastStuckCheckMs_ >= 12)
        {
            lastStuckCheckMs_ = nowMs;
            if (++ch.stuckHighCount > 3)
            {
                pushSample(ch, OPEN_SPACE_MM);
                schedPos_ = (schedPos_ + 1) & 0x03;
            }
        }
        return;
    }

    schedPos_      = (schedPos_ + 1) & 0x03;
    ch.echoDone    = false;
    ch.waitingFall = false;
    ch.pulseUs     = 0;
    activeIdx_     = candIdx;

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
        ch.riseUs      = t;
        ch.waitingFall = true;
    }
    else if (ch.waitingFall)
    {
        ch.pulseUs     = t - ch.riseUs;
        ch.waitingFall = false;
        ch.echoDone    = true;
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
