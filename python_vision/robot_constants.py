"""Robot dimensions used by the vision client.

Mirror of lib/RobotConstants/RobotConstants.h (the single source). Edit the header
first, then copy the value here; test_robot_constants.py fails if they differ.
All values in cm, measured from the front ultrasonic sensor unless noted.
"""

# Robot centre -> front ultrasonic sensor.
US_OFFSET_FROM_CENTER_CM = 12.5

# Pick distance from the front ultrasonic sensor.
PICK_TARGET_CM = 14.0
PICK_MIN_CM = 8.0
PICK_MAX_CM = 19.0

# Overlay only: detections within this radius are drawn as "in grab zone".
VISION_GRAB_RADIUS_CM = 25.0
