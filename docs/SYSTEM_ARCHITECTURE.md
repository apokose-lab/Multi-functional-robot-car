# System Architecture — Multi-Functional Autonomous Mecanum Robot

> **Diagram:** See the high-resolution vector diagram at [`../flowcharts/system_architecture.svg`](../flowcharts/system_architecture.svg).

---

## 1. Architectural Overview

The **Multi-Functional Autonomous Mecanum Robot** uses a **distributed 4-node computing architecture** that decouples deterministic hard-real-time control from high-compute perception and planning:

1. **Offboard Windows PC — Mission Control (`pc-controller/`, C++17, 40 Hz):** Runs 2D FastSLAM, ultrasonic/LiDAR sensor fusion, Any-Angle Theta\* path planning, holonomic Pure-Pursuit control, Boustrophedon + Frontier room coverage, 4-phase visual-servo alignment, embedded web dashboard (`http://127.0.0.1:8080`), and REST API.
2. **Offboard Windows PC — AI Vision (`python_vision/yolo_camera.py`, Python/PyTorch):** Consumes the live MJPEG stream from the AI Camera, runs custom-trained **YOLO11n** inference (`best.pt`) to detect `crumpledPaper`, maps bounding-box ground contact pixels `(u, v)` to metric robot coordinates `(x_cm, y_cm)` via a 2-stage distortion-aware calibrator, and POSTs targets to Mission Control.
3. **Onboard ESP32-S3 Brain (`src/ESP32_Brain/`, DFRobot FireBeetle 2 ESP32-S3, 50 Hz):** Acquires 360° RPLIDAR C1 scans (`460800` baud) and 3× interrupt-driven HC-SR04 ultrasonics, runs onboard directional obstacle safety + proximity slowdown + anti-brownout Mecanum velocity ramping (`SmartWheelController`), bridges binary UDP v2 (`port 8888`) to the PC, and commands the motor/arm slave over UART1 (`115200` baud).
4. **Onboard Cytron Motion 2350 Pro (`src/Motion2350_Driver/`, Raspberry Pi RP2350, 50 Hz):** Dedicated real-time actuation slave executing 4-channel 20 kHz H-bridge motor PWM + 680 PPR quadrature encoder PID+FF (`MotorPID`), 5-servo 4-DOF robotic arm 2D Inverse Kinematics + Quintic S-curve motion (`ServoArm`), hard arm-wheel safety interlocking, and a 350 ms UART watchdog.
5. **Onboard ESP32-S3 AI Camera (`src/ESP32_Camera/`, DFRobot DFR1154 + OV3660):** Independent vision node streaming VGA (`640×480`, JPEG quality `11`) MJPEG frames over HTTP (`http://192.168.137.51/stream`) with `TCP_NODELAY` and 3 PSRAM DMA framebuffers.

```mermaid
flowchart TB
    subgraph PC["Offboard Windows PC (192.168.137.1)"]
        UI["Web Dashboard (Browser)<br/>http://127.0.0.1:8080"]
        MC["PC Mission Control (C++17, 40 Hz)<br/>FastSLAM2D · Theta* · HolonomicNav · RoomMission"]
        VIS["Python AI Vision (3-Thread)<br/>YOLO11n + Homography/Poly2 Calibrator"]
        UI <-->|"HTTP / JSON :8080"| MC
        VIS -->|"POST /api/vision/paper"| MC
    end

    subgraph NET["Wi-Fi 2.4 GHz Local Hotspot ('Robot-SLAM', 192.168.137.0/24)"]
        UDP["Binary UDP v2 :8888<br/>Cmd 20B ↓ | Tel 56B 25Hz ↑ | Scan Chunks ↑"]
        HTTP["HTTP MJPEG Stream :80<br/>VGA 640×480 JPEG (25+ FPS)"]
    end

    subgraph ROBOT["Onboard Robot Platform"]
        BRAIN["ESP32-S3 Brain (192.168.137.50)<br/>LiDAR UART2 · Async US ISR · Safety Shield · Slew Ramp"]
        CAM["ESP32-S3 AI Camera (192.168.137.51)<br/>OV3660 · 8MB OPI PSRAM · TCP_NODELAY"]
        RP["Cytron Motion 2350 Pro (RP2350)<br/>MotorPID 50Hz · ServoArm IK 50Hz · Wheel Interlock"]

        LIDAR["RPLIDAR C1<br/>360° dToF @ 600 RPM"]
        US["3× HC-SR04<br/>Front / Left / Right"]
        MOTORS["4× FIT0450 Motors<br/>58mm Mecanum + 680 PPR Enc"]
        ARM["4-DOF Robotic Arm<br/>3× SER0049 + 2× MG90S"]

        LIDAR <-->|"UART2 460800"| BRAIN
        US -->|"GPIO ISR"| BRAIN
        BRAIN <-->|"UART1 115200<br/>Ctrl 13B / Arm 13B / FB 25B"| RP
        RP <-->|"20kHz PWM + Quad Enc"| MOTORS
        RP -->|"50Hz 1µs HW PWM"| ARM
    end

    MC <--> UDP
    UDP <--> BRAIN
    CAM --> HTTP
    HTTP --> VIS
```

---

## 2. Physical Chassis & Coordinate Conventions

### 2.1 Mechanical Dimensions
All navigation, SLAM clearance, and safety algorithms share a single verified physical footprint:

| Parameter | Value | Source |
| :--- | :---: | :--- |
| Chassis Length (`L`) | `250 mm` (`halfLength = 125 mm`) | `src/ESP32_Brain/main.cpp`, `CoreSlamNav.cpp` |
| Chassis Width (`W`) | `200 mm` (`halfWidth = 100 mm`) | `src/ESP32_Brain/main.cpp`, `CoreSlamNav.cpp` |
| Chassis Corner Radius | `hypot(125, 100) = 160.08 mm` | `ObstacleAvoidance.h`, `CoreSlamNav.cpp` |
| Parked Front Arm Overhang | `+150 mm` ahead of front bumper (`halfWidth = 65 mm`) | `DEFAULT_CHASSIS`, `MotionTuning` |
| Arm Swept Turn Radius | `hypot(125 + 150, 65) = 282.58 mm` | `LIdarSectors.cpp`, `ObstacleAvoidance.h` |
| Wheel Diameter | `58 mm` (`circumference = 182.212 mm`) | `MecanumKinematics.h`, `CoreSlamNav.cpp` |
| Effective Turn Radius (`Lx + Ly`) | `160 mm` (`16.0 cm`) | `MecanumKinematics.h`, `CoreSlamNav.cpp` |
| RPLIDAR C1 Mounting Offset | `+30 mm` forward, `0 mm` lateral | `DEFAULT_CHASSIS` |
| Ultrasonic Sensor Insets | Front: `5 mm`, Left: `8 mm`, Right: `8 mm` | `src/ESP32_Brain/main.cpp` |
| 4-DOF Arm Link Lengths | `L1 = 9.8 cm`, `L2 = 7.0 cm`, `L3 = 12.0 cm` | `lib/ServoArm/ServoArm.h` |
| Arm Base Pivot Position | `zBase = 7.2 cm` above floor, `xOffset = 5.0 cm` behind Front US | `lib/ServoArm/ServoArm.h` |

### 2.2 Coordinate Frame Conventions

```text
                    +X / +vx (Forward, 0°)
                              ^
                              |
                [M1: FL] ----------- [M2: FR]
                   |                     |
   +Y / +vy (Left) |       +omega        | -Y / -vy (Right)
   <---------------+        (CCW)        +---------------->
       +90°        |                     |      -90°
                [M3: RL] ----------- [M4: RR]
                              |
                              v
                   -X / -vx (Backward, 180°)
```

- **Robot Body & World SLAM Frame (Right-Handed, ROS Standard):**
  - `+X`: Forward (`+vx`)
  - `+Y`: Left (`+vy`)
  - `+Yaw / +omega`: Counter-Clockwise (CCW / Turn Left)
- **RPLIDAR C1 Native Frame:** Angles increase **Clockwise** from robot forward (`+X`). Converted to robot body frame via:
  - `x = lidarForwardMm + d * cos(rad)`, `y = lidarLeftMm - d * sin(rad)`
- **Camera Ground-Plane Calibration Frame (`python_vision/yolo_camera.py`):**
  - Origin is at the **Front Ultrasonic Sensor face** (which sits `12.5 cm` ahead of the chassis center).
  - `cam_x_cm`: Forward distance ahead of the front ultrasonic sensor (`+forward`).
  - `cam_y_cm`: Lateral offset from the centerline (**`+RIGHT`**, **`-LEFT`**).
  - Conversion to Robot Body Frame (mm) when POSTing to PC Mission Control:
    - `forward_mm = (cam_x_cm + 12.5) * 10.0`
    - `left_mm = -cam_y_cm * 10.0`

---

## 3. Hardware Bill of Materials & GPIO Pin Mapping

### 3.1 ESP32-S3 Brain (DFRobot FireBeetle 2 ESP32-S3)

| Subsystem | Signal | ESP32-S3 GPIO | Connected Target / Notes |
| :--- | :--- | :---: | :--- |
| Motion 2350 Pro Link (UART1) | `TX` / `RX` | `43` / `44` | `GP17 (RX)` / `GP16 (TX)` @ `115200 8N1` (`Serial0.end()` frees pins) |
| RPLIDAR C1 (UART2) | `RX` / `TX` | `16` / `15` | RPLIDAR `TX` / `RX` @ `460800 8N1` (8 KB RX FIFO) |
| Front HC-SR04 | `TRIG` / `ECHO` | `9` / `6` | `INPUT_PULLDOWN`, HW edge ISR, inset `5 mm` |
| Left HC-SR04 | `TRIG` / `ECHO` | `4` / `5` | `INPUT_PULLDOWN`, HW edge ISR, inset `8 mm` |
| Right HC-SR04 | `TRIG` / `ECHO` | `8` / `10` | `INPUT_PULLDOWN`, HW edge ISR, inset `8 mm` |
| Status Buzzer | `OUT` | `11` | `2200 Hz` power-on boot chirp |

### 3.2 Cytron Motion 2350 Pro (Raspberry Pi RP2350)

| Subsystem | Channel | RP2350 Pins | Hardware / Notes |
| :--- | :--- | :---: | :--- |
| ESP32-S3 Link (UART1) | `TX` / `RX` | `GP16` / `GP17` | `115200 8N1`, `DualPacketParser` |
| DC Motor H-Bridges (`20 kHz` PWM) | `M1 (FL)` / `M2 (FR)` | `(GP14,15)` / `(GP13,12)` | DFRobot FIT0450, PWM Slices 4–7 |
| DC Motor H-Bridges (`20 kHz` PWM) | `M3 (RL)` / `M4 (RR)` | `(GP10,11)` / `(GP8,9)` | DFRobot FIT0450, PWM Slices 4–7 |
| Quadrature Encoders (`680 PPR`) | `M1..M4 (A, B)` | `(28,29), (6,7), (18,19), (26,27)` | RISING ISR on A & B; M1 relocated to Maker Port GP28/29 to free GP4 |
| Servo `J1` Base Lift (Dual Opposing) | `J1_S1 (L)` / `J1_S2 (R)` | `GP1` / `GP0` | 2× DFRobot SER0049 (`500–2500 µs`), PWM Slice 0 (atomic update, `J1_S2 = 180 - angle`) |
| Servo `J2` Elbow | `J2` | `GP2` | 1× DFRobot SER0049 (`500–2500 µs`), PWM Slice 1-A |
| Servo `J3` Wrist | `J3` | `GP3` | 1× TowerPro MG90S (`500–2400 µs`), PWM Slice 1-B |
| Servo `J4` Gripper | `J4_GRIP` | `GP4` | 1× TowerPro MG90S (`500–2400 µs`), PWM Slice 2-A |
| Onboard Piezo Buzzer | `BUZZER` | `GP22` | Startup chime (`2000/2500 Hz`), beep (`1800 Hz`), IK error (`900 Hz`) |

### 3.3 ESP32-S3 AI Camera v1.1 (DFR1154 + OV3660)
- **Memory:** 16 MB QIO Flash + 8 MB OPI PSRAM (`CAMERA_FB_IN_PSRAM`, `fb_count = 3`, `CAMERA_GRAB_LATEST`).
- **Sensor Pins (DVP 8-bit):** `XCLK=5` (`16 MHz`), `PCLK=15`, `VSYNC=1`, `HREF=2`, `SIOD=8`, `SIOC=9`, `D0..D7 = 16,18,21,17,14,7,6,4`.
- **Stream Config:** `FRAMESIZE_VGA` (`640×480`), `PIXFORMAT_JPEG`, `jpeg_quality = 11`, `hmirror` toggled for unmirrored viewing, `TCP_NODELAY` enabled on the streaming socket.

---

## 4. Communication Protocols & Packet Layouts

All binary protocols use `#pragma pack(push, 1)` (zero struct padding) and an **8-bit XOR checksum** across all preceding bytes.

### 4.1 Internal UART1 Protocol (`ESP32-S3 Brain ↔ Motion 2350 Pro`, `115200 8N1`)

| Packet Struct | Header | Direction | Rate | Size | Payload Fields |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `ControlPacket` | `0xAA 0x55` | Brain → RP2350 | 50 Hz (20 ms) | **13 B** | `pid_enable(1)`, `target_val[4](8)`, `buzzer_cmd(1)`, `xor(1)` |
| `ArmCommandPacket` | `0xCC 0x77` | Brain → RP2350 | Event-driven | **13 B** | `cmd(1)`, `joint_id(1)`, `param1(4, float)`, `param2(4, float)`, `xor(1)` |
| `MotionFeedbackPacket` | `0xBB 0x66` | RP2350 → Brain | 25 Hz (40 ms) | **25 B** | `actual_pwm[4](8)`, `actual_rpm[4](8)`, `uptime_ms(4)`, `arm_state(1)`, `arm_error(1)`, `xor(1)` |

`DualPacketParser` on the RP2350 demultiplexes `0xAA 0x55` and `0xCC 0x77` on a single byte stream so payload bytes inside one packet cannot falsely match the header of the other.

### 4.2 Wi-Fi UDP v2 Protocol (`PC Mission Control ↔ ESP32-S3 Brain`, Port `8888`)
- **Network:** Static IP `192.168.137.50` on Windows Mobile Hotspot `"Robot-SLAM"` (`192.168.137.0/24`); auto-falls back to SoftAP `"RobotCar-V2"` after 30 s if STA never connects.
- **RF/Latency Tuning:** `WiFi.setSleep(false)` eliminates modem-sleep jitter; `WiFi.setTxPower(WIFI_POWER_15dBm)` prevents RF current spikes from browning out the shared 5 V/3.3 V rail.

| Packet Struct | Magic | Direction | Rate | Size | Key Fields |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `NetCommandPacket` | `'R','C'` v2 | PC → Brain | 40 Hz | **20 B** | `cmdType(1)`, `seq(4)`, `vx/vy/omega(6)`, `pidMode(1)`, `flags(1)`, `lidarOffsetDeg10(2)`, `armAction(1)`, `xor(1)` |
| `NetTelemetryPacket` | `'R','T'` v2 | Brain → PC | 25 Hz | **56 B** | `robotState(1)`, `seqAck(4)`, `uptimeMs(4)`, `safetyFlags(1)`, `pidMode(1)`, `driverAlive(1)`, `wifiRssi(1)`, `wheelRpm[4](8)`, `wheelPwm[4](8)`, `encSign[4](4)`, `usMm[3](6)`, `lidarSectorMm[5](10)`, `lidarHz10(2)`, `armStatus(1)`, `xor(1)` |
| `NetScanChunkHeader` + Samples | `'R','S'` | Brain → PC | ~10 Hz | **20 B + 4N** (≤ 900 B) | `chunkIndex/Count(2)`, `scanId(4)`, `scanStart/EndMs(8)`, `pointCount(2)`, `reserved(1)`, `xor(1)` + up to `220` × `{angleQ6(2), distanceQ2(2)}` |

> **Why ≤ 220 points/chunk (900 B)?** Keeping each UDP datagram well below the 1500-byte Ethernet/Wi-Fi MTU prevents IP fragmentation, and a `250 µs` inter-chunk delay prevents Wi-Fi TX queue drops while `O(1)` double buffering prevents `460800`-baud LiDAR UART FIFO overflows.

### 4.3 PC Mission Control HTTP REST API (`http://127.0.0.1:8080`)

| Endpoint | Method | Purpose |
| :--- | :---: | :--- |
| `/` | `GET` | Serves the single-page HTML5 Canvas Web Dashboard (`DashboardHtml.h`) |
| `/api/state` | `GET` | Full real-time JSON snapshot: RLE-compressed SLAM + ultrasonic + coverage map, pose, LiDAR scan, Theta\* path, detected papers, live camera target, telemetry, and arm task |
| `/api/vision/paper` | `POST` | Vision ingress: accepts `forward_mm`, `left_mm`, `cam_x_cm`, `cam_y_cm`, `is_nearest`, `confidence` (or global `map_x_mm`, `map_y_mm`) |
| `/api/arm/task` | `GET` | Polls active external arm task (`NONE`, `PICK_UP`, `UNLOAD`, target coordinates) |
| `/api/arm/result` | `POST` | Reports external arm task completion (`task_id`, `success`) |
| `/api/control` | `POST` | Dashboard control commands: `start_mission`, `visual_pick_test`, `arm_direct`, `stop`, `return_base`, `goto`, `wasd`, `add_paper`, `reset_map`, `mode_sim`, `mode_real`, `wheel_diag`, `beep`, `tuning` |

---

## 5. Power & Anti-Brownout Engineering

Running 4 DC gear motors, 5 servos, an RPLIDAR C1 motor, and two ESP32-S3 Wi-Fi radios from a **2S LiPo/Li-Ion battery** with an **LM2596 5 V buck regulator** requires active firmware power management to prevent voltage sag resets:

1. **Progressive Soft-Start & Zero-Crossing Reversal Guard (`WheelControl.h`):** Accelerates at `+7.5 PWM / 20 ms` (`~0.28 s` to 100 PWM), brakes sharply at `-38 PWM / 20 ms`, forces a zero-velocity crossing before any direction reversal (eliminating 2× back-EMF stall current surges), and caps motor drive at `MAX_SAFE_PWM = 185`.
2. **One-Joint-at-a-Time Arm FIFO Queue (`ServoArm.cpp`):** Only a single joint moves at any instant (eliminating simultaneous 5-servo peak current draw), with `150 ms` inter-joint damping pauses and automatic `0%` PWM duty release `220 ms` after reaching park/open angles.
3. **Zero-Startup Servo Spike & RF TX Power Cap:** All 5 RP2350 servo GPIOs initialize `LOW` (`0%` duty) before PWM enable, and ESP32-S3 Brain Wi-Fi TX is capped at `15 dBm` (Camera at `17 dBm`).
4. **Hardware Arm-Wheel Safety Interlock (`Motion2350_Driver/main.cpp`):** Whenever the arm is `BUSY` or `DEPLOYED`, all 4 DC motors are unconditionally stopped (`0%` PWM) so drive motors and arm servos never draw peak load concurrently.
