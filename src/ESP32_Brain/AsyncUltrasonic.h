#pragma once

#include <Arduino.h>
#include <cstdint>

/**
 * @file AsyncUltrasonic.h
 * @brief Zero-blocking hardware-interrupt HC-SR04 ultrasonic array for ESP32-S3.
 *
 * Replaces blocking pulseIn(..., 30000) (which froze loop() for up to 30 ms per ping
 * and starved the 460800-baud RPLIDAR C1 UART) with microsecond GPIO CHANGE interrupts.
 * Also treats "no echo within 200 cm" as OPEN_SPACE_MM (2000 mm), NEVER as an error!
 */
class AsyncUltrasonicArray
{
public:
    static constexpr uint8_t COUNT = 3;
    static constexpr float OPEN_SPACE_MM = 2000.0f;
    static constexpr unsigned long PING_INTERVAL_MS = 45;     // 45ms between sequential triggers
    static constexpr unsigned long ECHO_WINDOW_US   = 13500;  // ~230 cm max round-trip

    struct Channel
    {
        uint8_t trigPin;
        uint8_t echoPin;
        float insetMm;
        volatile uint32_t riseUs = 0;
        volatile uint32_t pulseUs = 0;
        volatile bool echoDone = false;
        volatile bool waitingFall = false;

        float samplesMm[3]{OPEN_SPACE_MM, OPEN_SPACE_MM, OPEN_SPACE_MM};
        uint8_t sampleIdx = 0;
        uint8_t sampleCount = 0;
        float filteredMm = OPEN_SPACE_MM;
        float lastRawMm = -1.0f;
    };

    AsyncUltrasonicArray(Channel c0, Channel c1, Channel c2)
        : channels_{c0, c1, c2}
    {
    }

    void begin()
    {
        s_instance = this;
        for (uint8_t i = 0; i < COUNT; ++i)
        {
            pinMode(channels_[i].trigPin, OUTPUT);
            digitalWrite(channels_[i].trigPin, LOW);
            pinMode(channels_[i].echoPin, INPUT);
        }
        attachInterrupt(digitalPinToInterrupt(channels_[0].echoPin), isr0, CHANGE);
        attachInterrupt(digitalPinToInterrupt(channels_[1].echoPin), isr1, CHANGE);
        attachInterrupt(digitalPinToInterrupt(channels_[2].echoPin), isr2, CHANGE);
    }

    void update()
    {
        const unsigned long nowMs = millis();
        const uint32_t nowUs = micros();

        if (activeIdx_ < COUNT)
        {
            Channel& ch = channels_[activeIdx_];
            const bool done = ch.echoDone;
            const bool timedOut = (nowUs - triggerSentUs_) >= ECHO_WINDOW_US;
            if (done || timedOut)
            {
                float measuredMm = OPEN_SPACE_MM;
                float rawMm = -1.0f;
                if (done)
                {
                    const uint32_t dur = ch.pulseUs;
                    // Speed of sound = 0.343 mm/us -> round-trip = dur * 0.1715 mm
                    const float distMm = dur * 0.1715f;
                    if (distMm >= 20.0f && distMm <= OPEN_SPACE_MM)
                    {
                        rawMm = distMm;
                        const float gap = distMm - ch.insetMm;
                        measuredMm = gap > 0.0f ? gap : 0.0f;
                    }
                }
                ch.waitingFall = false;
                ch.lastRawMm = rawMm;
                pushSample(ch, measuredMm);
                activeIdx_ = 255;
            }
            return;
        }

        if (nowMs - lastTriggerMs_ < PING_INTERVAL_MS)
        {
            return;
        }

        lastTriggerMs_ = nowMs;
        activeIdx_ = nextIdx_;
        nextIdx_ = (nextIdx_ + 1) % COUNT;

        Channel& ch = channels_[activeIdx_];
        ch.echoDone = false;
        ch.waitingFall = false;
        ch.pulseUs = 0;

        digitalWrite(ch.trigPin, LOW);
        delayMicroseconds(2);
        digitalWrite(ch.trigPin, HIGH);
        delayMicroseconds(10);
        digitalWrite(ch.trigPin, LOW);
        triggerSentUs_ = micros();
    }

    float clearanceMm(uint8_t idx) const
    {
        return idx < COUNT ? channels_[idx].filteredMm : OPEN_SPACE_MM;
    }

    float lastRawMm(uint8_t idx) const
    {
        return idx < COUNT ? channels_[idx].lastRawMm : -1.0f;
    }

    bool allReady() const
    {
        return channels_[0].sampleCount >= 2 &&
               channels_[1].sampleCount >= 2 &&
               channels_[2].sampleCount >= 2;
    }

private:
    static float median3(float a, float b, float c)
    {
        if (a > b) { float t = a; a = b; b = t; }
        if (b > c) { b = c; }
        if (a > b) { b = a; }
        return b;
    }

    static void pushSample(Channel& ch, float mm)
    {
        ch.samplesMm[ch.sampleIdx] = mm;
        ch.sampleIdx = (ch.sampleIdx + 1) % 3;
        if (ch.sampleCount < 3) ++ch.sampleCount;
        if (ch.sampleCount == 1) ch.filteredMm = ch.samplesMm[0];
        else if (ch.sampleCount == 2) ch.filteredMm = 0.5f * (ch.samplesMm[0] + ch.samplesMm[1]);
        else ch.filteredMm = median3(ch.samplesMm[0], ch.samplesMm[1], ch.samplesMm[2]);
    }

    void IRAM_ATTR handleEdge(uint8_t idx)
    {
        Channel& ch = channels_[idx];
        const uint32_t t = micros();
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

    static void IRAM_ATTR isr0() { if (s_instance) s_instance->handleEdge(0); }
    static void IRAM_ATTR isr1() { if (s_instance) s_instance->handleEdge(1); }
    static void IRAM_ATTR isr2() { if (s_instance) s_instance->handleEdge(2); }

    inline static AsyncUltrasonicArray* s_instance = nullptr;
    Channel channels_[COUNT];
    uint8_t nextIdx_ = 0;
    uint8_t activeIdx_ = 255;
    unsigned long lastTriggerMs_ = 0;
    uint32_t triggerSentUs_ = 0;
};
