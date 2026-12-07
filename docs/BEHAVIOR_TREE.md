# Robot Behavior Tree & Hierarchical State Architecture

> **Diagram:** See the high-resolution vector Behavior Tree diagram at [`../flowcharts/behavior_tree.svg`](../flowcharts/behavior_tree.svg).

---

## 1. Design Philosophy: Formal Behavior Tree ↔ Deterministic Native Execution

The robot's autonomy, safety, and manipulation logic is structured as a **3-tier Hierarchical Behavior Tree (BT)** operating across three real-time tick loops:

| Execution Tier | Node / Hardware | Tick Rate | Primary Role | Implementation |
| :--- | :--- | :---: | :--- | :--- |
| **Tier 1: Mission & Autonomy BT** | Windows PC (C++17) | **40 Hz** (25 ms) | High-level priority arbitration, room coverage, paper tracking, visual servoing, arm task handshake | `pc-controller/RoomMissionAndSim.cpp`, `pc-controller/main.cpp` |
| **Tier 2: Reactive Safety Shield BT** | ESP32-S3 Brain | **50 Hz** (20 ms) | Watchdog supervision, directional obstacle blocking, proximity slowdown, anti-deadlock corner escape, local demo fallback | `src/ESP32_Brain/main.cpp`, `lib/LIDAR-C1/ObstacleAvoidance.h` |
| **Tier 3: Hard Real-Time Actuation BT** | Motion 2350 Pro (RP2350) | **50 Hz** (20 ms) | Arm-wheel mechanical interlock, 350 ms UART watchdog, sequential 4-DOF arm queue & auto-release | `src/Motion2350_Driver/main.cpp`, `lib/ServoArm/ServoArm.cpp` |

> **Architectural Note:** Rather than introducing external middleware overhead (e.g., ROS2 / BehaviorTree.CPP), the Behavior Tree is compiled directly into deterministic, zero-allocation C++17 / embedded C++ tick functions (`planStep()`, `computeVisualAlignStep()`, `guardMotion()`, `ServoArm::update()`). Every BT composite node (Parallel `⇒`, Priority Selector `?`, Sequence `→`, Condition/Guard `C`, Action `A`) maps **1-to-1** to the runtime code.

---

## 2. Top-Level Behavior Tree Structure

```mermaid
flowchart TD
    ROOT["⇒ PARALLEL ROOT<br/>Robot Autonomy & Safety Executive"]

    ROOT --> PERC["⇒ PARALLEL: Perception & Blackboard<br/>FastSLAM2D · Ultrasonic Fusion · YOLO11n · Camera Frustum"]
    ROOT --> DEC["? SELECTOR: PC Mission Control (40 Hz)<br/>Priority Arbitration (Left → Right)"]
    ROOT --> SAFE["! GUARD: Embedded Safety & Interlocks (50 Hz)<br/>Watchdogs · Arm-Wheel Lock · Directional Safety · Soft-Start"]

    DEC --> P1["→ P1: Idle / Stop / Complete<br/>Zero velocity keep-alive"]
    DEC --> P2["→ P2: Operator Override<br/>MANUAL_WASD or CLICK_GOAL"]
    DEC --> P3["→ P3: VISUAL_PICK_TEST<br/>4-Phase Camera Align → Arm PICK"]
    DEC --> P4["? P4: Autonomous Room Cleaning<br/>One-by-One Paper Cleanup"]

    P4 --> C1["→ A. Deliver & Unload<br/>RETURNING_TO_BASE → WAITING_ARM_UNLOAD"]
    P4 --> C2["→ B. Approach & Pick Paper<br/>APPROACHING_PAPER (SLAM / Visual Servo) → WAITING_ARM_PICKUP"]
    P4 --> C3["→ C. Boustrophedon Floor Sweep<br/>SEARCHING_ROOM (Camera Vantage Scoring)"]
    P4 --> C4["? D. Frontier Explore / Finish<br/>Nearest '?' Cluster → Return Home (100%)"]
```

---

## 3. Shared Blackboard Variables

The Behavior Tree communicates through a mutex-protected PC Blackboard (`SystemRuntime` + `RoomCoverageMission`) and binary UDP/UART telemetry:

| Blackboard Variable | Producer | Consumers | Description |
| :--- | :--- | :--- | :--- |
| `slam.pose()`, `slam.isInitialized()` | `FastSlam2D` (10 Hz) | Mission BT, Navigator | 2D robot pose $(x, y, \psi)$ in mm & rad |
| `evidence_`, `usObstacle_`, `clearanceMm_` | `FastSlam2D` | Theta\*, SAT, Coverage | Fused LiDAR + glass-safe ultrasonic map & Chamfer clearance |
| `inspected_`, `coveragePct_` | `markCameraFrustumInspected()` | Coverage Selector | Floor cells observed by the $64^\circ$ camera frustum |
| `papers[]` (`PENDING/ACTIVE/COLLECTED/SKIPPED`) | `POST /api/vision/paper` | Approach Sequence | Deduplicated paper list (`185 mm` merge radius; ignores Home Base $\le 290\text{ mm}$) |
| `liveCam_` (`xCm, yCm, conf, updatedAtSec`) | `POST /api/vision/paper` | Visual Servo Subtree | Live nearest paper in front-US frame (EMA $\alpha=0.60$, stale after `0.65 s`) |
| `activeArmTask_` + `esp.armStatus` | Mission BT / ESP32 | UDP Arm Handshake | Synchronizes `PICK_UP` / `UNLOAD` completion (`0=IDLE, 1=BUSY, 2=DONE_OK, 3=DONE_FAIL`) |
| `clearances` + `safetyFlags` | ESP32 Brain | `guardMotion()`, UI | 6 directional clearances + 5 safety block bitflags |
| `arm.getState()` (`IDLE/BUSY/HOLDING/DEPLOYED`) | `ServoArm` (RP2350) | `Motion2350_Driver` | Enforces `canDriveWheels()` hardware interlock |

---

## 4. High-Level Mission State Machine (10-Stage HFSM Mapping)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> MANUAL_WASD : WASD command
    IDLE --> CLICK_GOAL : Click map target
    IDLE --> VISUAL_PICK_TEST : Start Visual Pick Test
    IDLE --> SEARCHING_ROOM : Start Clean Room Mission

    CLICK_GOAL --> IDLE : Arrived (<=45 mm)

    VISUAL_PICK_TEST --> WAITING_ARM_PICKUP : 4-Phase Visual Lock (0.45s settle)
    WAITING_ARM_PICKUP --> IDLE : Standalone Pick Done (HOLDING / Fail)

    SEARCHING_ROOM --> APPROACHING_PAPER : PENDING paper detected (Immediate Interrupt!)
    SEARCHING_ROOM --> RETURNING_TO_BASE : Coverage >= 98.5% & No Frontiers

    APPROACHING_PAPER --> WAITING_ARM_PICKUP : Visual Servo Lock OR SLAM Dock Arrived
    APPROACHING_PAPER --> SEARCHING_ROOM : Approach unreachable (Mark SKIPPED)

    WAITING_ARM_PICKUP --> RETURNING_TO_BASE : Arm PICK OK (Arm HOLDING)
    WAITING_ARM_PICKUP --> SEARCHING_ROOM : Arm PICK Fail (Retry once, then SKIPPED)

    RETURNING_TO_BASE --> WAITING_ARM_UNLOAD : Arrived at Base & Holding Paper
    RETURNING_TO_BASE --> MISSION_COMPLETE : Arrived at Base & Sweep Finished

    WAITING_ARM_UNLOAD --> SEARCHING_ROOM : Arm DROP OK (Mark COLLECTED, ++count)

    MISSION_COMPLETE --> IDLE : Stop / Reset
```

---

## 5. Subtree Specifications

### 5.1 Subtree A — 5-Phase Closed-Loop Visual Servoing (`computeVisualAlignStep`)
Activated automatically inside `APPROACHING_PAPER` whenever `liveCam_` is fresh (`≤ 1.20 s`), `xCm ≤ 55 cm`, and `|yCm| ≤ 32 cm` (and standalone in `VISUAL_PICK_TEST` even before SLAM initializes):

| Phase | Condition (Guard) | Action Command | Exit Criterion |
| :---: | :--- | :--- | :--- |
| **0. Wait** | Camera stale (`> 0.65 s`) | Stop `(0, 0, 0)` | Fresh detection arrives |
| **1. Coarse Rotate** | Not yaw-aligned AND (`x > 30 cm` OR `|y| > 6.5 cm`) | $\omega = \text{clamp}(-7y, \pm 84)$, min `52` | `|y| ≤ 2.0 cm` (hysteresis exit `> 3.5 cm`) |
| **2. Coupled Approach** | `|x - 12.5| > 1.0 cm` | $v_x = 9(x-12.5)$ `[52..88]`, $v_y = -15y$ (`±68` if `|y| > 0.6 cm`) | `|x - 12.5| ≤ 1.0 cm` |
| **3. Fine Center Strafe** | `|y| > 0.8 cm` OR `|y_raw| > 1.1 cm` | Pure strafe $v_y = -15y$ `[56..76]`, `vx = ω = 0` | Both filtered `≤ 0.8 cm` AND raw `≤ 1.1 cm` |
| **4. Center Lock Settle** | Inside `±1.0 × ±0.8 cm` box | Hold `(0, 0, 0)` for `0.45 s` | Lock `dist = clamp(x, 8..21 cm)` & enter Phase 5 |
| **5. Pre-Pick +1.0 cm Creep** | Locked center | Creep forward `vx = 52` until `Δx ≥ 1.0 cm` (blind fallback `0.30 s`, timeout `1.50 s`), then brake settle `0.25 s` | Trigger `PICK_UP` with locked `dist` |

### 5.2 Subtree B — Hardware Arm Handshake & Retries (PC ↔ ESP32 ↔ RP2350)
When `autoSimArm == false` (real robot mode):
1. **PC (`main.cpp`):** Sends `UdpCmdPacket(NET_CMD_ARM, action=1|2, vx=distMm)`. Retries every `0.25 s` for up to `2.0 s` until `esp.armStatus == 1 (BUSY)` is observed. Sends zero-velocity drive pings while waiting; aborts after `38.0 s` timeout.
2. **ESP32-S3 (`startArmHook` / `updateArmHook`):** Immediately calls `wheels.stopImmediate()`, enters `MODE_ARM_ACTION` (ignoring incoming drive commands), forwards `ArmCommandPacket (0xCC 0x77)` to RP2350, monitors `MotionFeedbackPacket::arm_state` and `arm_error`, and reports `armStatus = 2 (DONE_OK)` only if `PICK → HOLDING` or `DROP/PARK → IDLE` with `ArmError::NONE` (timeout `35.0 s`).
3. **RP2350 (`ServoArm` + `Motion2350_Driver`):** Locks all 4 wheels (`canDriveWheels() == false`), solves 2D IK (beeps `900 Hz` if `IK_UNREACHABLE`), executes the strictly sequential 1-joint-at-a-time Quintic S-curve queue (`OPEN → 2-stage unfold → descend → grasp/release → hover lift → 2-stage retract → PARK/HOLDING`), auto-releases parked joints after `220 ms`, and unlocks wheels once state returns to `HOLDING` or `IDLE`.

### 5.3 Subtree C — Embedded Reactive Safety & Failover (ESP32-S3 + RP2350)
Every single motion command passes through a **4-layer hard safety shield** independent of the PC:
1. **Communication Watchdogs:** ESP32 stops if PC UDP silence `> 900 ms`; RP2350 stops all motors if ESP32 UART silence `> 350 ms`.
2. **Hardware Arm-Wheel Interlock:** RP2350 unconditionally zeros all 4 H-bridges whenever `arm.getState()` is `BUSY` or `DEPLOYED`.
3. **Directional Obstacle Safety + Anti-Deadlock Escape:** ESP32 fuses 10 Hz LiDAR sectors + 20 Hz ultrasonics, applies proximity slowdown, blocks only hazardous axes (`guardMotion()`), and injects a corner-escape nudge (`±65/±68`) if pure rotation is trapped.
4. **Standalone Local Demo Mode (`MODE_LOCAL_DEMO`):** Triggered via USB Serial `'r'` or UDP `NET_CMD_LOCAL_DEMO`; runs autonomous reactive forward/strafe/turn avoidance directly on the ESP32-S3 even without a connected PC.

---

## 6. Code-to-Behavior-Tree Traceability Matrix

| Behavior Tree Node | Source File & Symbol |
| :--- | :--- |
| Parallel Root (PC 40 Hz Loop) | [`pc-controller/main.cpp`](../pc-controller/main.cpp) — `main()` `while (true)` |
| Perception: FastSLAM + US Fusion | [`pc-controller/CoreSlamNav.cpp`](../pc-controller/CoreSlamNav.cpp) — `FastSlam2D::processScan()`, `integrateUltrasonicObstacles()` |
| Perception: YOLO + Calibration | [`python_vision/yolo_camera.py`](../python_vision/yolo_camera.py) — `yolo_worker()`, `GroundPlaneCalibrator` |
| High-Level Mission Priority Selector | [`pc-controller/RoomMissionAndSim.cpp`](../pc-controller/RoomMissionAndSim.cpp) — `RoomCoverageMission::planStep()` |
| Boustrophedon + Frontier Coverage | [`pc-controller/RoomMissionAndSim.cpp`](../pc-controller/RoomMissionAndSim.cpp) — `chooseBestSearchGoal()`, `markCameraFrustumInspected()` |
| 4-Phase Visual Servoing Sequence | [`pc-controller/RoomMissionAndSim.cpp`](../pc-controller/RoomMissionAndSim.cpp) — `computeVisualAlignStep()` |
| Holonomic Navigator + SAT + Gradient Escape | [`pc-controller/CoreSlamNav.cpp`](../pc-controller/CoreSlamNav.cpp) — `HolonomicNavigator::computeControl()`, `findSmoothPath()` |
| Embedded Safety Shield & Mode Dispatcher | [`src/ESP32_Brain/main.cpp`](../src/ESP32_Brain/main.cpp) — `loop()`, `guardMotion()`, `startArmHook()`, `updateArmHook()` |
| Anti-Brownout Slew & Wheel PID | [`src/ESP32_Brain/WheelControl.h`](../src/ESP32_Brain/WheelControl.h) — `SmartWheelController::update()` |
| Hard Wheel Interlock & 350 ms Watchdog | [`src/Motion2350_Driver/main.cpp`](../src/Motion2350_Driver/main.cpp) — `loop()` |
| 4-DOF Arm IK & Sequential Motion Queue | [`lib/ServoArm/ServoArm.cpp`](../lib/ServoArm/ServoArm.cpp) — `solveIK()`, `cmdPick()`, `cmdDrop()`, `update()` |
