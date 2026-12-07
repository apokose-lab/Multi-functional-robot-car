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

// Arm pick-up reach, measured from the front ultrasonic sensor. No longer read by the
// pick path; PICK_MIN_CM / PICK_MAX_CM below are the limits in use.
constexpr float ARM_REACH_MIN_CM = 10.0f;
constexpr float ARM_REACH_MAX_CM = 21.0f;

// ---------------------------------------------------------------------------
// Pick geometry. One source for ServoArm (Motion), the Brain arm hook, the PC
// mission and python_vision/robot_constants.py (mirrored; a unittest checks it).
// Lengths in cm. Measured values recorded in REVIEW_TASKS.md, Answers -> T-P0.
// ---------------------------------------------------------------------------

// Arm links, pivot to pivot.
constexpr float ARM_L1_CM = 9.8f;  // J1 -> J2
constexpr float ARM_L2_CM = 7.0f;  // J2 -> J3
constexpr float ARM_L3_CM = 12.0f; // J3 -> gripper grasp centre

constexpr float ARM_BASE_HEIGHT_CM = 7.2f; // floor -> J1 axis
// Horizontal J1 axis -> front US sensor face; J1 is behind the sensor, so
// x_from_J1 = distanceFromSensorCm + ARM_X_OFFSET_FROM_US_CM.
constexpr float ARM_X_OFFSET_FROM_US_CM = 5.0f;
// Servo zero errors, added to the IK servo angles. Fitted on the bench with the Motion
// console (ikgo / armcal, see README "Arm calibration"); 0 until measured.
constexpr float ARM_J1_OFFSET_DEG = 0.0f;
constexpr float ARM_J2_OFFSET_DEG = 0.0f;
constexpr float ARM_J3_OFFSET_DEG = 0.0f;
// J1 axis from the robot centreline, +right. Not measured; the code assumes the
// arm is on the centreline.
constexpr float ARM_LATERAL_OFFSET_CM = 0.0f;

// Robot centre -> front US sensor (same value as CENTER_TO_FRONT_US_CM).
constexpr float US_OFFSET_FROM_CENTER_CM = CENTER_TO_FRONT_US_CM;

// Typical crumpled paper-ball diameter (given by the human).
constexpr float PAPER_BALL_DIAMETER_CM = 6.0f;

// Grasp height above the floor used when a pick command carries no height: the
// ball's centre, so the fingers close across its widest part.
constexpr float PICK_HEIGHT_CM = PAPER_BALL_DIAMETER_CM / 2.0f;

// Pick distance from the front US sensor: the alignment target and the range a
// pick command may use. At 14 cm the preferred -60 deg gripper pitch solves directly
// (it solves up to about 16.6 cm at z = 3 cm). 8..19 cm keeps at least 1.5 cm inside
// the IK reach at z = 2..4 cm (about -4..21.2 cm); test/test_arm_kinematics checks it.
constexpr float PICK_TARGET_CM = 14.0f;
constexpr float PICK_MIN_CM    = 8.0f;
constexpr float PICK_MAX_CM    = 19.0f;

// Pick distances outside this range are rejected (not clamped) by the PC and the Brain.
constexpr bool isPickDistanceInRange(float distanceCm)
{
    return distanceCm >= PICK_MIN_CM && distanceCm <= PICK_MAX_CM;
}

// Robot centre -> paper when the robot stands at the pick target; the map-based
// approach stops this far from the paper.
constexpr float PICK_STAND_OFF_MM = (PICK_TARGET_CM + US_OFFSET_FROM_CENTER_CM) * 10.0f;

// python_vision overlay only: detections within this radius of the sensor are
// drawn as "in grab zone".
constexpr float VISION_GRAB_RADIUS_CM = 25.0f;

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
