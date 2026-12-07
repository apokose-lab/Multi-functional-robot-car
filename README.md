# Multi-Functional Autonomous Mecanum Robot

An autonomous mobile robotics platform combining mecanum drive, multi-sensor perception, AI-based object detection, LiDAR, navigation, and robotic manipulation.

The project uses two embedded controllers and an external Windows PC to distribute real-time hardware control and computationally intensive tasks.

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

The system consists of three main computing units:

| Controller | Responsibilities |
|---|---|
| ESP32-S3 Brain | Sensor acquisition, LiDAR processing, obstacle evaluation, safety and communication |
| Motion 2350 Pro (RP2350) | Motor control, encoder processing, PID and arm actuation |
| External Windows PC | OpenCV, YOLO object detection and SLAM |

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
├── lib/
├── src/
│   ├── ESP32_Brain/
│   ├── ESP32_Camera/
│   └── Motion2350_Driver/
├── python_vision/
├── hardware/
│   └── CAD/
│       └── STL/
├── flowcharts/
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

The Windows PC requires Python, OpenCV, Ultralytics, the appropriate PyTorch installation and access to the trained `best.pt` model.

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
- Complete Windows PC and SLAM integration.
- Improve object localization using camera and LiDAR data.
- Develop more advanced autonomous navigation.
- Complete robotic arm integration and autonomous pick-and-place.

## Contributors

Collaborative robotics engineering project.

**GitHub:** https://github.com/apokose-lab/Multi-functional-robot-car

---

**Project Goal:** To build a modular autonomous robot combining embedded control, multi-sensor perception, AI object detection, mapping, navigation and robotic manipulation.
