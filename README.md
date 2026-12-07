# Multi-Functional Autonomous Mecanum Robot

An autonomous mobile robotics platform combining mecanum drive, multi-sensor perception, AI-based object detection, LiDAR, navigation, and robotic manipulation.

The project uses three microcontrollers (ESP32-S3 Brain, Cytron Motion 2350 Pro, ESP32-S3 AI Camera) and an external Windows PC to distribute real-time hardware control and computationally intensive tasks. The Windows PC is the only supported host for Mission Control, SLAM and the vision client.

## Features

- 4-wheel mecanum drive with omnidirectional movement.
- Encoder-based motor feedback and PID control.
- Three HC-SR04 ultrasonic sensors.
- RPLIDAR C1 environmental scanning.
- Directional obstacle detection and avoidance.
- ESP32-S3 AI Camera with OV3660 sensor.
- Real-time object detection using custom-trained YOLO.
- SLAM and mapping integration on an external Windows PC.
- 4-DOF servo-based robotic arm.

## System Architecture

![System architecture](Flowcharts/system_architecture.drawio.svg)

The system consists of four computing units:

| Controller | Responsibilities |
|---|---|
| ESP32-S3 Brain | Sensor acquisition, LiDAR processing, obstacle evaluation, safety and communication |
| Motion 2350 Pro (RP2350) | Motor control, encoder processing, PID and arm actuation |
| ESP32-S3 AI Camera | JPEG capture and MJPEG streaming over HTTP |
| External Windows PC | Mission Control (SLAM, navigation, dashboard), OpenCV and YOLO object detection |

The ESP32-S3 Brain communicates with the Motion 2350 Pro through UART. The Windows PC communicates with the robot over Wi-Fi using UDP, while camera images are transmitted separately through HTTP streaming.

## Hardware

| Component | Model |
|---|---|
| Main controller | ESP32-S3 |
| Motor controller | Cytron Motion 2350 Pro |
| Camera controller | ESP32-S3 AI Camera v1.1 |
| Camera sensor | OV3660 |
| LiDAR | RPLIDAR C1 |
| Distance sensors | 3 × HC-SR04 |
| Motors | 4 × DFRobot FIT0450 |
| Drive system | 4WD Mecanum |
| Robotic arm | 4-DOF servo-based arm |
| Voltage regulator | LM2596 |

## Wiring

Pin assignments as wired on the robot (confirmed 2026-12-07). In code: Brain pins at the top of `src/ESP32_Brain/main.cpp`, Motion 2350 pins in `lib/MotorPID/MotionPins.h`.

### ESP32-S3 Brain

| Function | ESP32-S3 GPIO | Connected to |
|---|---|---|
| UART1 TX (115200 baud) | 43 | Motion 2350 GP17 (RX) |
| UART1 RX (115200 baud) | 44 | Motion 2350 GP16 (TX) |
| LiDAR UART RX (460800 baud) | 16 | RPLIDAR C1 TX |
| LiDAR UART TX (460800 baud) | 15 | RPLIDAR C1 RX |
| Ultrasonic front TRIG / ECHO | 9 / 6 | HC-SR04 front |
| Ultrasonic left TRIG / ECHO | 4 / 5 | HC-SR04 left |
| Ultrasonic right TRIG / ECHO | 8 / 10 | HC-SR04 right |
| Buzzer | 11 | Piezo buzzer |
| USB-CDC D- / D+ | 19 / 20 | USB serial console |

The Brain and the Motion 2350 Pro share a common GND.

### Cytron Motion 2350 Pro

| Function | GP pins | Notes |
|---|---|---|
| M1 front-left motor {forward, reverse} | 14, 15 | |
| M2 front-right motor {forward, reverse} | 13, 12 | |
| M3 rear-left motor {forward, reverse} | 10, 11 | |
| M4 rear-right motor {forward, reverse} | 8, 9 | |
| M1 encoder {A, B} | 28, 29 | GP29 shared with the VIN divider (see Known Issues) |
| M2 encoder {A, B} | 6, 7 | |
| M3 encoder {A, B} | 18, 19 | |
| M4 encoder {A, B} | 26, 27 | Count sign inverted in firmware |
| Servo J1_S1, base left | 0 | SER0049 |
| Servo J1_S2, base right | 1 | SER0049, mounted mirrored (180 - angle) |
| Servo J2, elbow | 2 | SER0049 |
| Servo J3, wrist | 3 | MG90S |
| Servo J4, gripper | 4 | MG90S |
| UART1 TX / RX to Brain | 16 / 17 | |
| Buzzer | 22 | On-board piezo |

### Power

To be filled in.

| Item | Value |
|---|---|
| Battery (type, cells, capacity) | |
| Main fuse / switch | |
| LM2596 input / output voltage | |
| Loads on the LM2596 output | |
| Motion 2350 Pro supply (VIN) | |
| Servo supply | |
| ESP32-S3 Brain supply | |
| ESP32-S3 AI Camera supply | |
| RPLIDAR C1 supply | |
| Ground connections | |

Power distribution diagram: to be added.

## Sensor Processing and Obstacle Avoidance

The robot combines ultrasonic measurements and LiDAR data to evaluate its surroundings.

**Ultrasonic sensors**
- Non-blocking, interrupt-based echo measurement.
- Sequential sensor scheduling.
- Median-of-three filtering and fast obstacle response.
- Invalid measurement and timeout handling.

**LiDAR**
- UART-based RPLIDAR C1 acquisition.
- Scan parsing and sector processing.
- Front, back, left, right and rotational clearance estimation.
- UDP transmission of scan data to the Windows PC.

The Brain evaluates directional clearances, applies proximity-based speed reduction and blocks unsafe movement directions.

A basic local demonstration mode is also available for reactive obstacle avoidance.

## Computer Vision and AI

The ESP32-S3 AI Camera captures JPEG frames and streams them over Wi-Fi to an external Windows PC.

The Windows PC runs:
- OpenCV for camera reception and image processing.
- Ultralytics YOLO11n for object detection.
- SLAM for LiDAR-based mapping and localization.

YOLO and SLAM operate as separate perception pipelines. Their outputs can be combined for higher-level navigation and object interaction.

### Dataset and Model

The custom object detection model is trained using the [Crumpled Paper dataset on Roboflow](https://universe.roboflow.com/papersaur-fruity/crumpledpaper).

Reported validation results:

| Metric | Result |
|---|---:|
| Precision | 0.983 |
| Recall | 0.978 |
| mAP@50 | 0.986 |
| mAP@50-95 | 0.770 |

The trained `best.pt` weights are published as a GitHub Release asset (`<RELEASE_URL>`, placeholder) and are not stored in the repository; see [`python_vision/README.md`](python_vision/README.md) for the download step. The dataset is stored separately.

## Mecanum Drive and Motor Control

The robot uses X-configuration mecanum inverse kinematics to calculate individual wheel commands from forward velocity, lateral velocity and rotational velocity.

Three control modes are available:

- `OPEN_LOOP_RAMPED`
- `SMART_ESP_PID`
- `DRIVER_HW_PID`

The motor controller also includes acceleration and deceleration limits, encoder feedback monitoring and communication watchdogs.

## Robotic Arm

The robot includes a 4-DOF servo-based robotic arm designed for basic object manipulation.

The intended workflow is to detect an object, estimate its position, align the robot and perform an arm action. Full autonomous pick-and-place integration is still under development.

### Arm calibration

The arm's inverse kinematics uses the geometry in `lib/RobotConstants/RobotConstants.h`. Two of its values cannot be measured accurately with a ruler: the horizontal distance from J1 to the front ultrasonic face (`ARM_X_OFFSET_FROM_US_CM`) and the servo zero errors (`ARM_J1/J2/J3_OFFSET_DEG`). They are fitted from bench measurements with the Motion 2350 USB console (115200 baud):

1. Put the robot on a flat floor or bench with the Motion 2350 Pro connected over USB. Mark the front ultrasonic sensor face on the floor.
2. For each of `10`, `12`, `14`, `16`, `18`:
   1. Send `ikgo <d>`, e.g. `ikgo 10`. The arm moves to the IK pose for a target `d` cm in front of the sensor at the default pick height and stays there.
   2. Measure where the gripper's grasp centre is: forward distance from the sensor face (cm) and height above the floor (cm).
   3. Send `armcal <d> <measured_distance> <measured_height>`, e.g. `armcal 10 10.8 2.4`.
3. From the fifth sample on, the console prints the fitted `ARM_X_OFFSET_FROM_US_CM` and `ARM_J1/J2/J3_OFFSET_DEG` and the RMS tip error after the fit. An RMS error above about 0.5 cm usually means a misread measurement; `armcal reset` starts over.
4. Copy the four values into `RobotConstants.h`, rebuild and reflash the Motion 2350 Pro (`pio run -e motion2350_pro -t upload`).
5. Check with `ikgo 14`: the grasp centre should be 14 cm in front of the sensor at the pick height.

The fit assumes the link lengths (`ARM_L1/L2/L3_CM`) and the J1 height (`ARM_BASE_HEIGHT_CM`) are correct. `ik <d> [h]` prints the solved angles without moving.

## Pick pipeline

How a paper ball seen by the camera becomes servo angles. "US face" is the front face of the front ultrasonic sensor; x is forward, y is to the right (camera frame) and z is up.

| # | Where | Quantity | Frame and units |
|---|---|---|---|
| 1 | ESP32-S3 camera | JPEG frame with `X-Timestamp` (capture time, ms since camera boot; `GET /status` reads the same clock, so `yolo_camera.py` converts it to PC time) | pixels |
| 2 | `yolo_camera.py` | YOLO box; bottom-centre pixel scaled to 640 × 480 | calibration pixels |
| 3 | `yolo_camera.py` | homography + poly2 calibration → `x_cm`, `y_cm`; `in_calibrated_region` from the convex hull of the calibration points | cm from the US face, +y right |
| 4 | POST `/api/vision/paper` | `cam_x_cm`, `cam_y_cm`, `is_nearest`, `capture_ms`; for the map also `forward_mm = (x_cm + US_OFFSET_FROM_CENTER_CM) × 10`, `left_mm = −y_cm × 10` | cm from the US face / mm from the robot centre, +left |
| 5 | Mission Control map | `reportPaperRelative()` → world position; merged within `PAPER_MERGE_RADIUS_MM`; skipped while \|omega\| > `SPINNING_FAST_OMEGA` | mm, world frame |
| 6 | Mission Control visual alignment | median of ≥ 3 detections after stop + settle; stop-and-look steps until x = `PICK_TARGET_CM` and y = `ARM_LATERAL_OFFSET_CM` within 1.5 cm | cm from the US face |
| 7 | Arm task | `targetDistFromUsCm` (rejected outside `PICK_MIN_CM`..`PICK_MAX_CM`) → UDP `distMm` | mm (int16) |
| 8 | ESP32-S3 Brain | `armDistanceMm × 0.1` → range check → UART `ArmCommandPacket.param1` | cm (float) |
| 9 | Motion 2350 `ServoArm` | `xTip = d + ARM_X_OFFSET_FROM_US_CM`, `z = PICK_HEIGHT_CM`; 2D IK at pitch −60° (±5° steps up to ±25°) | cm from the J1 axis / floor |
| 10 | Servos | IK angles + `ARM_J1/J2/J3_OFFSET_DEG` | degrees |
| 11 | Grasp check | after HOLDING, a paper still within `GRASP_VERIFY_RADIUS_CM` of the pick position → open, park, re-align once | cm |

Constants (all in `lib/RobotConstants/RobotConstants.h` unless noted; the Python values are mirrored in `python_vision/robot_constants.py` and checked by a unittest):

| Constant | Value | Meaning |
|---|---|---|
| `ARM_L1_CM`, `ARM_L2_CM`, `ARM_L3_CM` | 9.8, 7.0, 12.0 | J1–J2, J2–J3, J3–grasp centre |
| `ARM_BASE_HEIGHT_CM` | 7.2 | floor → J1 axis |
| `ARM_X_OFFSET_FROM_US_CM` | 5.0 | J1 axis → US face, horizontal (fitted by `armcal`) |
| `ARM_J1/J2/J3_OFFSET_DEG` | 0 | servo zero errors (fitted by `armcal`) |
| `ARM_LATERAL_OFFSET_CM` | 0 | J1 axis from the centreline, +right (alignment y target) |
| `US_OFFSET_FROM_CENTER_CM` | 12.5 | robot centre → US face |
| `PAPER_BALL_DIAMETER_CM` | 6 | typical paper ball |
| `PICK_HEIGHT_CM` | 3 | grasp height above the floor: `PAPER_BALL_DIAMETER_CM / 2` |
| `PICK_TARGET_CM` / `PICK_MIN_CM` / `PICK_MAX_CM` | 14 / 8 / 19 | alignment target and accepted pick range, from the US face |
| `PICK_STAND_OFF_MM` | 265 | `(PICK_TARGET_CM + US_OFFSET_FROM_CENTER_CM) × 10`, robot centre → paper |
| `VISION_GRAB_RADIUS_CM` | 25 | Python overlay radius |
| `GRASP_VERIFY_TIMEOUT_SEC`, `GRASP_VERIFY_RADIUS_CM` (`pc-controller/RoomMissionAndSim.h`) | 1.5 s, 3 cm | grasp check |
| `PAPER_MERGE_RADIUS_MM`, `SPINNING_FAST_OMEGA` (`pc-controller/RoomMissionAndSim.h`) | 100 mm, 75 | map merge, spin gate |

Calibration, in this order:

1. Arm (bench): `ikgo` / `armcal` on the Motion USB console; see [Arm calibration](#arm-calibration). Copy the four fitted values into `RobotConstants.h` and reflash the Motion 2350 Pro.
2. Camera: `python yolo_camera.py --calibrate-ball` with real paper balls out to 45 cm forward and ±25 cm sideways; see `python_vision/README.md`.

Simulated checks: `robot_cleaner_pc --align-test` (alignment, look-around, grasp check, merge radius) and `pio test -e native` (IK table, reach, calibration fit).

## Communication

| Connection | Protocol | Purpose |
|---|---|---|
| ESP32 Brain ↔ Motion 2350 Pro | UART, 115200 baud | Motor commands and feedback |
| Brain ↔ Windows PC | Wi-Fi, UDP port 8888 | Commands, telemetry and LiDAR data |
| AI Camera ↔ Windows PC | Wi-Fi, HTTP | Live camera streaming |

Wi-Fi credentials are configured locally in `lib/RobotSecrets/RobotSecrets.h`, which is ignored by git (see [Installation and Build](#installation-and-build)).

## Software and Tools

- C++ and Arduino Framework
- PlatformIO
- C++17 and CMake (Windows PC Mission Control)
- Python
- PyTorch
- Ultralytics YOLO
- OpenCV and NumPy
- Git and GitHub
- Roboflow
- Onshape

## Repository Structure

```text
Multi-functional-robot-car/
├── src/
│   ├── ESP32_Brain/          ESP32-S3 Brain firmware
│   ├── ESP32_Camera/         ESP32-S3 AI Camera firmware
│   └── Motion2350_Driver/    Motion 2350 Pro (RP2350) firmware
├── lib/                      PlatformIO libraries shared by the firmware targets
├── test/                     PlatformIO native unit tests (pio test -e native)
├── pc-controller/            Windows C++17 Mission Control (SLAM, navigation, REST API)
├── python_vision/            YOLO11n paper detection client
├── hardware/
│   └── CAD/
│       └── STL/              3D-printable parts
├── Flowcharts/               draw.io SVG diagrams
├── DRIVETRAIN_GUIDE.md       Drive train and UART protocol notes
├── platformio.ini
└── README.md
```

## Installation and Build

Clone the repository:

```bash
git clone https://github.com/apokose-lab/Multi-functional-robot-car.git
cd Multi-functional-robot-car
```

Create the local Wi-Fi credentials file (used by the Brain and Camera firmware) and fill in your values:

```bash
cp lib/RobotSecrets/RobotSecrets.example.h lib/RobotSecrets/RobotSecrets.h
```

`RobotSecrets.h` is listed in `.gitignore`. Without it the Brain and Camera builds stop with an `#error` that names the missing file.

Build the embedded firmware:

```bash
pio run -e esp32s3_brain
pio run -e motion2350_pro
pio run -e esp32s3_camera
```

Upload camera firmware:

```bash
pio run -e esp32s3_camera -t upload
```

Run the firmware unit tests on the development machine:

```bash
pio test -e native
```

Build and test PC Mission Control on the Windows PC (CMake and a C++17 compiler, e.g. Visual Studio 2022; see [`pc-controller/README.md`](pc-controller/README.md) for the run options):

```bash
cmake -S pc-controller -B pc-controller/build
cmake --build pc-controller/build --config Release
ctest --test-dir pc-controller/build -C Release
```

The vision client needs Python, PyTorch, Ultralytics, OpenCV and the trained `best.pt` model; see [`python_vision/README.md`](python_vision/README.md).

## Development Status

| Module | Status |
|---|---|
| Mecanum chassis and motor control | Implemented |
| Encoder feedback and PID | Implemented |
| Ultrasonic acquisition and filtering | Implemented |
| LiDAR acquisition and sector processing | Implemented |
| Directional obstacle avoidance | Implemented |
| Camera acquisition and HTTP streaming | Completed |
| Custom YOLO model training | Completed |
| Real-time YOLO integration | Completed  |
| SLAM mapping and localization | Completed |
| 4-DOF robotic arm | Developed |
| Autonomous pick-and-place | In development |

## Known Issues

- Motion 2350 Pro GP29 (M1 front-left encoder, phase B) is also connected to the board's VIN measurement divider. M1 phase B may not read reliably; phase A on GP28 is the primary signal. Pin assignments are in `lib/MotorPID/MotionPins.h`.

## Future Improvements

- Improve camera streaming and real-time detection performance.
- Improve object localization using camera and LiDAR data.
- Develop more advanced autonomous navigation.
- Complete robotic arm integration and autonomous pick-and-place.

## Contributors

Collaborative robotics engineering project.

**GitHub:** https://github.com/apokose-lab/Multi-functional-robot-car

---

**Project Goal:** To build a modular autonomous robot combining embedded control, multi-sensor perception, AI object detection, mapping, navigation and robotic manipulation.
