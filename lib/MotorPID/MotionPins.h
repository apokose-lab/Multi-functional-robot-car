#pragma once
#include <cstddef>
#include <cstdint>

/**
 * @file MotionPins.h
 * @brief All GPIO assignments of the Cytron Motion 2350 Pro (RP2350) in one place.
 *
 * Values follow the physical wiring confirmed by the human on 2026-12-07
 * (see "Answers (2026-12-07)" in REVIEW_TASKS.md). A compile-time check below
 * rejects any pin that is assigned twice.
 */
namespace MotionPins
{
constexpr uint8_t NUM_MOTORS = 4;

// Motor H-bridge inputs {forward, reverse}. Order: M1 FL, M2 FR, M3 RL, M4 RR.
constexpr uint8_t MOTOR[NUM_MOTORS][2] = {
    {14, 15}, // M1: Front-Left
    {13, 12}, // M2: Front-Right
    {10, 11}, // M3: Rear-Left
    {8, 9}    // M4: Rear-Right
};

// Quadrature encoder phases. Order: M1 FL, M2 FR, M3 RL, M4 RR.
// GP29 (M1 phase B) is also connected to the board's VIN measurement divider, so
// M1 phase B may not read reliably. Phase A on GP28 is the primary signal.
constexpr uint8_t ENC_A[NUM_MOTORS] = {28, 6, 18, 26};
constexpr uint8_t ENC_B[NUM_MOTORS] = {29, 7, 19, 27};

// Servo ports 1..5 (50 Hz hardware PWM).
constexpr uint8_t SERVO_J1_S1   = 0; // Base left  (SER0049, PWM0-A)
constexpr uint8_t SERVO_J1_S2   = 1; // Base right (SER0049, PWM0-B, mounted mirrored: 180 - angle)
constexpr uint8_t SERVO_J2      = 2; // Elbow      (SER0049, PWM1-A)
constexpr uint8_t SERVO_J3      = 3; // Wrist      (MG90S,   PWM1-B)
constexpr uint8_t SERVO_J4_GRIP = 4; // Gripper    (MG90S,   PWM2-A)

// UART1 to the ESP32-S3 Brain, 115200 baud.
constexpr uint8_t UART_TX = 16; // GP16 TX -> Brain GPIO44 RX
constexpr uint8_t UART_RX = 17; // GP17 RX <- Brain GPIO43 TX

constexpr uint8_t BUZZER = 22; // Onboard piezo buzzer

constexpr uint8_t ALL_PINS[] = {MOTOR[0][0], MOTOR[0][1], MOTOR[1][0],   MOTOR[1][1], MOTOR[2][0], MOTOR[2][1],
                                MOTOR[3][0], MOTOR[3][1], ENC_A[0],      ENC_A[1],    ENC_A[2],    ENC_A[3],
                                ENC_B[0],    ENC_B[1],    ENC_B[2],      ENC_B[3],    SERVO_J1_S1, SERVO_J1_S2,
                                SERVO_J2,    SERVO_J3,    SERVO_J4_GRIP, UART_TX,     UART_RX,     BUZZER};

constexpr bool allPinsUnique()
{
    constexpr size_t count = sizeof(ALL_PINS) / sizeof(ALL_PINS[0]);
    for (size_t i = 0; i < count; ++i)
    {
        for (size_t j = i + 1; j < count; ++j)
        {
            if (ALL_PINS[i] == ALL_PINS[j])
            {
                return false;
            }
        }
    }
    return true;
}

static_assert(allPinsUnique(), "A Motion 2350 Pro GPIO is assigned to more than one function");
} // namespace MotionPins
