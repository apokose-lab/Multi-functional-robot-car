#pragma once

/**
 * @file MecanumKinematics.h
 * @brief Inverse kinematics and wheel normalisation for the X-configuration mecanum chassis.
 *
 * Pure functions without Arduino dependencies, used by SmartWheelController
 * (src/ESP32_Brain/WheelControl.h). Sign conventions: +vx forward, +vy left,
 * +omega counter-clockwise. Wheel order: M1 front-left, M2 front-right,
 * M3 rear-left, M4 rear-right.
 */
namespace MecanumKinematics
{
constexpr int NUM_WHEELS = 4;

// Wheel commands in the same units as the inputs (the Brain uses 0..255 PWM-scale commands).
void inverse(float vx, float vy, float omega, float wheels[NUM_WHEELS]);

// If any wheel exceeds maxMagnitude, scales all four by the same factor so the
// direction of travel and the turn ratio are kept instead of clipping single wheels.
void normalize(float wheels[NUM_WHEELS], float maxMagnitude);
} // namespace MecanumKinematics
