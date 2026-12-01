#pragma once

#include <Arduino.h>
#include <cstdint>

/**
 * @file AsyncUltrasonic.h
 * @brief High-reliability hardware-interrupt HC-SR04 ultrasonic array for ESP32-S3.
 *
 * Key engineering features:
 *  1. Priority Front schedule (Front -> Left -> Front -> Right) for 2x faster front obstacle response (~76 ms).
 *  2. Full 25 ms hardware echo window + INPUT_PULLDOWN + active-channel ISR gating (eliminates crosstalk & EMI).
 *  3. Ultra-close bumper guard: echoes < 25 mm report 0 mm (BLOCKED), NEVER open space!
 *  4. Fast-attack / anti-spike filter: reacts immediately on 2nd close reading without 3-sample median lag.
 */
class AsyncUltrasonicArray
{
public:
    static constexpr uint8_t COUNT = 3;
    static constexpr float OPEN_SPACE_MM = 2000.0f;
    static constexpr unsigned long PING_INTERVAL_MS = 38;    // 38 ms spacing -> Front sampled every ~76 ms!
    static constexpr uint32_t ECHO_WINDOW_US        = 25000; // Full 25 ms HC-SR04 echo window (~4.2 m)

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
        float lastRawMm = OPEN_SPACE_MM;
    };

    AsyncUltrasonicArray(Channel c0, Channel c1, Channel c2)
        : channels_{c0, c1, c2}
    {
    }

    void begin();
    void update();

    float clearanceMm(uint8_t idx) const
    {
        return idx < COUNT ? channels_[idx].filteredMm : OPEN_SPACE_MM;
    }

    float lastRawMm(uint8_t idx) const
    {
        return idx < COUNT ? channels_[idx].lastRawMm : OPEN_SPACE_MM;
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
        if (a > b) { a = b; }
        return b;
    }

    static void pushSample(Channel& ch, float mm);

    void handleEdge(uint8_t idx);

    static void isr0();
    static void isr1();
    static void isr2();

    static AsyncUltrasonicArray* s_instance;
    Channel channels_[COUNT];
    // Priority schedule: Front (0) -> Left (1) -> Front (0) -> Right (2)
    static constexpr uint8_t SCHEDULE[4] = {0, 1, 0, 2};
    uint8_t schedPos_ = 0;
    volatile uint8_t activeIdx_ = 255;
    unsigned long lastTriggerMs_ = 0;
    uint32_t triggerSentUs_ = 0;
};
