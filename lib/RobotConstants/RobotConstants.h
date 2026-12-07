#pragma once

/**
 * @file RobotConstants.h
 * @brief Physical robot dimensions and safety distances shared by the firmware and the PC.
 *
 * Host-compilable (no Arduino headers). Used by src/ESP32_Brain, lib/LIDAR-C1 and
 * pc-controller. Values are copied from the code that used them as literals; changing
 * one here changes the robot's behaviour on both sides.
 */
namespace RobotConstants
{
// Chassis footprint.
constexpr float CHASSIS_LENGTH_MM = 250.0f; // front to back
constexpr float CHASSIS_WIDTH_MM  = 200.0f; // left to right

// Robot centre to the front ultrasonic sensor; camera distances are reported from this sensor.
constexpr float CENTER_TO_FRONT_US_MM = 125.0f;
constexpr float CENTER_TO_FRONT_US_CM = CENTER_TO_FRONT_US_MM / 10.0f;

// Arm pick-up reach, measured from the front ultrasonic sensor.
constexpr float ARM_REACH_MIN_CM = 10.0f;
constexpr float ARM_REACH_MAX_CM = 21.0f;

// Wheel RPM that corresponds to a full-scale (255) drive command in the PID modes.
constexpr float WHEEL_MAX_RPM = 110.0f;

// Directional safety (lib/Safety/ObstacleAvoidance.h). Clearances are measured from the chassis edge.
constexpr float SAFETY_FRONT_STOP_MM               = 220.0f;
constexpr float SAFETY_BACK_STOP_MM                = 180.0f;
constexpr float SAFETY_SIDE_STOP_MM                = 190.0f;
constexpr float SAFETY_FRONT_STOP_CLOSE_MM         = 105.0f; // close-approach mode (paper pick-up)
constexpr float SAFETY_SIDE_STOP_CLOSE_MM          = 115.0f; // close-approach mode
constexpr float SAFETY_SPIN_STOP_MM                = 20.0f;
constexpr float SAFETY_FRONT_SLOWDOWN_START_MM     = 580.0f; // linear slowdown from here down to the stop distance
constexpr float SAFETY_REAR_SIDE_SLOWDOWN_START_MM = 420.0f;
constexpr float SAFETY_SIDE_GRAZE_MM               = 180.0f; // limit forward speed when a side obstacle is this close
} // namespace RobotConstants
