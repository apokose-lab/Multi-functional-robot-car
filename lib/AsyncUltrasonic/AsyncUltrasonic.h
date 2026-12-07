#pragma once

#include <Arduino.h>
#include <algorithm>
#include <cstdint>
#include "Median3.h"

/**
 * @file AsyncUltrasonic.h
 * @brief High-reliability hardware-interrupt HC-SR04 ultrasonic array for ESP32-S3.
 *
 * Key engineering features:
 *  1. Priority Front schedule (Front -> Left -> Front -> Right) with adaptive post-echo ring-down (~18 ms),
 *     updating Front every ~48-55 ms (~18-20 Hz) inside 1.5 m without crosstalk.
 *  2. 42 ms hardware echo window (> 38 ms HC-SR04 no-echo pulse) so open corridors and specular glass
 *     cleanly report OPEN_SPACE_MM (2000 mm) and never lock up as stale / 0 mm.
 *  3. Ultra-close bumper guard: echoes < 25 mm report 0 mm (BLOCKED), NEVER open space.
 *  4. Fast-attack / anti-spike filter: reacts immediately on bumper contact or 2nd close reading.
 */
class AsyncUltrasonicArray
{
public:
    static constexpr uint8_t       COUNT               = 3;
    static constexpr float         OPEN_SPACE_MM       = 2000.0f;
    static constexpr unsigned long POST_ECHO_SETTLE_MS = 18;    // Acoustic ring-down between channels
    static constexpr uint32_t      ECHO_WINDOW_US      = 42000; // > 38 ms HC-SR04 hardware no-echo pulse

    struct Channel
    {
        uint8_t           trigPin;
        uint8_t           echoPin;
        float             insetMm;
        volatile uint32_t riseUs      = 0;
        volatile uint32_t pulseUs     = 0;
        volatile bool     echoDone    = false;
        volatile bool     waitingFall = false;

        float   samplesMm[3]{OPEN_SPACE_MM, OPEN_SPACE_MM, OPEN_SPACE_MM};
        uint8_t sampleIdx      = 0;
        uint8_t sampleCount    = 0;
        uint8_t stuckHighCount = 0;
        float   filteredMm     = OPEN_SPACE_MM;
        float   lastRawMm      = OPEN_SPACE_MM;
    };

    AsyncUltrasonicArray(Channel c0, Channel c1, Channel c2) : channels_{c0, c1, c2} {}

    void begin();
    void update();

    float clearanceMm(uint8_t idx) const { return idx < COUNT ? channels_[idx].filteredMm : OPEN_SPACE_MM; }

private:
    static float median3(float a, float b, float c) { return ::median3(a, b, c); }

    static void pushSample(Channel& ch, float mm);

    void handleEdge(uint8_t idx);

    static void isr0();
    static void isr1();
    static void isr2();

    static AsyncUltrasonicArray* s_instance;
    Channel                      channels_[COUNT];
    // Priority schedule: Front (0) -> Left (1) -> Front (0) -> Right (2)
    static constexpr uint8_t SCHEDULE[4]       = {0, 1, 0, 2};
    uint8_t                  schedPos_         = 0;
    volatile uint8_t         activeIdx_        = 255;
    unsigned long            lastFinishMs_     = 0;
    unsigned long            lastStuckCheckMs_ = 0;
    uint32_t                 triggerSentUs_    = 0;
};
