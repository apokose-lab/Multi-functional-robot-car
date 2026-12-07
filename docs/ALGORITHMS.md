# Algorithms & Mathematical Foundations

This document provides the complete mathematical derivation, engineering rationale, and exact implementation parameters for every perception, localization, planning, control, vision, and manipulation algorithm in the robot.

---

## 1. Mecanum Kinematics & Anti-Brownout Wheel Control

**Implementation:** [`src/ESP32_Brain/WheelControl.h`](../src/ESP32_Brain/WheelControl.h), [`lib/MecanumKinematics/MecanumKinematics.h`](../lib/MecanumKinematics/MecanumKinematics.h), [`pc-controller/CoreSlamNav.cpp`](../pc-controller/CoreSlamNav.cpp)

### 1.1 X-Configuration Inverse Kinematics
Given desired chassis velocities $(v_x, v_y, \omega)$ in the robot body frame (`+vx` Forward, `+vy` Left, `+omega` CCW):

$$
\begin{bmatrix} w_1 \text{ (FL)} \\ w_2 \text{ (FR)} \\ w_3 \text{ (RL)} \\ w_4 \text{ (RR)} \end{bmatrix}
=
\begin{bmatrix}
1 & -1 & -1 \\
1 &  1 &  1 \\
1 &  1 & -1 \\
1 & -1 &  1
\end{bmatrix}
\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}
$$

**Proportional Wheel Normalization:** If $\max_i |w_i| > \text{MAX\_SAFE\_PWM}$ (`185`), all 4 wheel commands are scaled uniformly by $s = \frac{185}{\max_i |w_i|}$. Unlike independent per-wheel clamping, proportional scaling preserves the exact heading vector and turn curvature.

### 1.2 Forward Kinematics (Wheel Odometry for SLAM)
Using wheel circumference $C = \pi \cdot 58\text{ mm} = 182.212\text{ mm}$, lateral roller slip efficiency $\eta_y = 0.88$, and effective turning radius $R = L_x + L_y = 160\text{ mm}$, individual wheel linear velocities $v_i = \text{RPM}_i \cdot \frac{C}{60}$ yield body velocities:

$$
v_x = \frac{v_1 + v_2 + v_3 + v_4}{4}, \qquad
v_y = 0.88 \cdot \frac{-v_1 + v_2 + v_3 - v_4}{4}, \qquad
\omega = \frac{-v_1 + v_2 - v_3 + v_4}{4R}
$$

Pose increments are integrated over $\Delta t$ using **2nd-order Midpoint Runge-Kutta** ($\theta_{\text{mid}} = \theta + \frac{1}{2}\omega \Delta t$). A **dead-encoder guard** requires at least 3 wheels reporting $|\text{RPM}| \ge 12$ before integrating odometry, preventing unplugged-encoder noise from corrupting the SLAM prior.

### 1.3 Anti-Brownout Slew-Rate Limiter & Zero-Crossing Pause
At 50 Hz ($\Delta t = 20\text{ ms}$), `SmartWheelController::slewStep()` enforces:
- **Acceleration limit:** $+7.5\text{ PWM/tick}$ (`vx`, `vy`) and $+8.0\text{ PWM/tick}$ (`omega`) — soft-starts smoothly in ~280 ms.
- **Deceleration limit:** $-38.0\text{ PWM/tick}$ (`vx`, `vy`) and $-40.0\text{ PWM/tick}$ (`omega`) — crisp braking.
- **Zero-crossing guard:** If $\text{target} \cdot \text{current} < 0$, the output decelerates strictly to `0.0` before reversing polarity, avoiding $2\times V_{\text{bat}}$ back-EMF current spikes.
- **Zero-lag obstacle brake:** `brakeBlockedAxes()` cuts blocked axes directly to `0` PWM (zero battery draw, instant stop).

---

## 2. Dual-Tier Closed-Loop Motor PID + Feed-Forward

**Implementation:** [`lib/MotorPID/MotorPID.cpp`](../lib/MotorPID/MotorPID.cpp) (RP2350), [`src/ESP32_Brain/WheelControl.h`](../src/ESP32_Brain/WheelControl.h) (ESP32-S3)

### 2.1 RP2350 Hardware PID + Feed-Forward (`DRIVER_HW_PID`, 50 Hz)
Quadrature Hall encoders (`680 PPR`) trigger `RISING` edge interrupts on phases A and B. Raw speed is filtered with an Exponential Moving Average (EMA):

$$
\text{RPM}_{\text{raw}} = \frac{\Delta \text{pulses}}{680} \cdot \frac{60}{\Delta t}, \qquad
\text{RPM}_{\text{filt}}[k] = 0.55\,\text{RPM}_{\text{filt}}[k-1] + 0.45\,\text{RPM}_{\text{raw}}[k]
$$

The control law combines a linear **Feed-Forward** term with clamped-integral **PID**:

$$
u_{\text{PWM}}(t) = K_{\text{FF}}\,r(t) + K_P\,e(t) + K_I\,\text{clamp}\!\left(\int e\,dt,\,[-70, 70]\right) + K_D\,\frac{de}{dt}
$$

| Mode | Where Executed | Gains | Safety Mechanisms |
| :--- | :---: | :--- | :--- |
| `0: OPEN_LOOP_RAMPED` (Default) | ESP32-S3 | Ramped PWM `[-185..185]` | Zero runaway risk even if encoders are disconnected |
| `1: SMART_ESP_PID` | ESP32-S3 (50 Hz) | $K_{\text{FF}}=1.45,\ K_P=0.85,\ K_I=1.10$ | Clamped within $\pm 40\text{ PWM}$ of open-loop; auto-falls back if any encoder dead |
| `2: DRIVER_HW_PID` | RP2350 (50 Hz) | $K_{\text{FF}}=1.60,\ K_P=1.20,\ K_I=2.20,\ K_D=0.02$ | **Auto-polarity fix** (flips sign after 4 ticks of inverted phase); **12-tick dead-encoder guard** falls back to pure $K_{\text{FF}} \cdot r$ |

---

## 3. Non-Blocking Ultrasonic Sensing & Filtering

**Implementation:** [`src/ESP32_Brain/AsyncUltrasonic.h`](../src/ESP32_Brain/AsyncUltrasonic.h), [`src/ESP32_Brain/AsyncUltrasonic.cpp`](../src/ESP32_Brain/AsyncUltrasonic.cpp)

- **Priority Scheduling (`F → L → F → R`):** Fires only one transducer at a time with `18 ms` acoustic ring-down settling between pings (`POST_ECHO_SETTLE_MS`), completely eliminating inter-sensor crosstalk while updating the critical Front sensor at **~18–20 Hz** inside 1.5 m.
- **Hardware Interrupt Timing:** `esp_timer_get_time()` captures rising/falling ECHO edges in µs (`activeIdx_` guard rejects stray bounce on inactive channels). Distance: $d = \frac{1}{2} c \cdot \Delta t = 0.1715\,\Delta t_{\mu\text{s}}\text{ (mm)}$ minus mounting inset.
- **42 ms Hardware Echo Window:** Exceeds the HC-SR04's ~38 ms no-echo timeout pulse so open corridors and specular glass reflections cleanly return `OPEN_SPACE_MM = 2000 mm` instead of locking up as stale `0 mm`. Echoes `< 25 mm` report `0 mm` (bumper contact); `< 35 µs` glitches are ignored; stuck-HIGH clones auto-recover after 3 checks (`36 ms`).
- **Median-3 + Fast-Attack Filter:**
  - If $d \le 45\text{ mm}$: bypass median (immediate bumper stop).
  - If $d < 650\text{ mm}$ and $d_{\text{prev}} < 950\text{ mm}$: output $\min(d, \text{median}_3)$ for instant obstacle approach reaction.
  - Otherwise: output $\text{median}_3(d_{k-2}, d_{k-1}, d_k)$ to reject single-ping EMI spikes.

---

## 4. LiDAR Sector Processing, Directional Safety & Anti-Deadlock Escape

**Implementation:** [`lib/LIDAR-C1/LidarC1Protocol.cpp`](../lib/LIDAR-C1/LidarC1Protocol.cpp), [`lib/LIDAR-C1/LIdarSectors.cpp`](../lib/LIDAR-C1/LIdarSectors.cpp), [`lib/LIDAR-C1/ObstacleAvoidance.h`](../lib/LIDAR-C1/ObstacleAvoidance.h)

1. **RPLIDAR C1 Binary Parser (`460800` baud):** Synchronizes on the 7-byte scan descriptor (`A5 5A 05 00 00 40 81`) and decodes 5-byte samples with start-bit complement validation (`S != !S`) and check-bit (`C == 1`): $\theta = \text{angleQ6}/64$, $d = \text{distanceQ2}/4$, filtering weak glints (`quality < 6`).
2. **Corridor & Arm-Swept Clearances:** Projects valid points into robot coordinates, ignores self-hits inside the chassis (`|x| ≤ 135 mm, |y| ≤ 110 mm`), and computes 6 directional clearances:
   - `frontMm` ($x > 125,\ |y| \le 130$), `backMm` ($x < -125,\ |y| \le 130$), `leftMm`, `rightMm`
   - `spinMm`: distance beyond chassis corner radius $R_{\text{chassis}} = 160.1\text{ mm}$
   - `armSpinMm`: distance beyond parked arm sweep radius $R_{\text{arm}} = \sqrt{(125+150)^2 + 65^2} = 282.6\text{ mm}$
   - Fused conservatively with the 3 ultrasonics via `min(lidar, ultrasonic)`.
3. **Directional Safety & Proximity Slowdown:**
   - **Proximity Slowdown (Cruise):** Linearly caps `vx` from `175 → 50 PWM` between `650 mm` and `290 mm` ahead (scaled automatically by `+150 mm` arm overhang), caps `vx ≤ 58` if side clearance `< 180 mm`, and scales back/side speeds similarly.
   - **Axis-Independent Blocking:** Only blocks the specific axis moving *toward* an obstacle (Cruise thresholds: Front `≤ 290 mm`, Back `≤ 180 mm`, Side `≤ 190 mm`, Pure-Spin `≤ 20 mm`; Close-Approach thresholds: Front `≤ 80 mm`, Side `≤ 115 mm`). A rear wall **never** blocks forward escape.
   - **Anti-Deadlock Active Corner Escape (`guardMotion()`):** If pure in-place rotation is blocked (`SAFETY_BLOCK_SPIN`) while `vx = vy = 0`, the ESP32 injects a gentle escape nudge (`±65` in `vx` or `±68` in `vy`) away from the tight face into open space (`> 220 mm`) so the robot creates turning clearance automatically.

---

## 5. 2D FastSLAM & Glass-Safe Ultrasonic Sensor Fusion

**Implementation:** [`pc-controller/CoreSlamNav.h`](../pc-controller/CoreSlamNav.h), [`pc-controller/CoreSlamNav.cpp`](../pc-controller/CoreSlamNav.cpp)

### 5.1 Dual-Layer Occupancy Grid (`360 × 360` cells @ `50 mm` = `18 m × 18 m`)
Each grid cell stores:
- **`evidence_[idx] ∈ [-4, +12]` (LiDAR Log-Odds Approximation):** Occupied if $\ge 6$; free if $\le -2$ or `FLAG_EVER_CLEARED`. Bresenham raycasting marks endpoints `+5` (`+8` on seed), pass-through cells `-5` (clearing dynamic people in 2–3 scans), and applies a 1-cell near-endpoint guard (`-2` only if unoccupied) to prevent eroding thin walls.
- **`usObstacle_[idx] ∈ [0, 22]` (Persistent Ultrasonic Layer):** Occupied if $\ge 10$. Injects a 3-cell (`15 cm`) corner-bridging barrier for echoes $\le 780\text{ mm}$ (requiring 2-ping confirmation beyond `220 mm` to reject stray spikes).
- **Glass-Safe Persistence Rule:** Transparent glass doors and low obstacles are invisible to the top-mounted dToF LiDAR and produce specular misses (`≥ 1950 mm`) on ultrasonics at oblique angles. Therefore:
  1. Ultrasonic readings `≥ 1950 mm` **never** erase `usObstacle_`.
  2. Only a *finite* measured ultrasonic echo `< 1900 mm` behind a cell proves air is clear and decays `usObstacle_` by `-5`.
  3. LiDAR pass-through rays only clear `usObstacle_` cells tagged `FLAG_LIDAR_BACKED` (i.e., originally backed by a solid object like a standing person), preserving pure-glass and low-box obstacles permanently!

### 5.2 dToF Mixed-Pixel Phantom Spike Filter
Before scan matching, angle-sorted LiDAR samples reject isolated 1-ray flying pixels (caused by dToF laser beam splitting across object edges) if both adjacent rays are within $3.5^\circ$ and differ by more than $\max(130\text{ mm},\ 0.07 \cdot r)$.

### 5.3 3-Stage Coarse-to-Fine Correlative Scan Matching (CSM)
1. **Gaussian Likelihood Field:** Confirmed LiDAR wall cells (`evidence ≥ 6`) are splatted with a $7 \times 7$ Gaussian kernel ($\sigma = 1.3$ cells, max-pooled) and queried continuously via **bilinear interpolation** (`sampleLikelihood`).
2. **Objective Function:** Subsamples up to `160` evenly spaced scan rays and maximizes:

$$
J(x, y, \theta) = \frac{1}{N} \sum_{i=1}^{N} L\!\big(T(x,y,\theta)\,\mathbf{p}_i\big) - \Big(5\times 10^{-5}\,\|\mathbf{p} - \mathbf{p}_{\text{prior}}\|_2 + 0.015\,|\Delta\theta|\Big)
$$

3. **3-Stage Search Pyramid (runs `< 2 ms` under `-O3`):**
   - **Stage 1 (Coarse):** $\pm 6$ steps (`±9` if lost) @ `50 mm`, $\pm 6$ steps (`±8` if spinning/lost) @ `4.0°`
   - **Stage 2 (Medium):** $\pm 3$ steps @ `15 mm`, $\pm 3$ steps @ `1.0°`
   - **Stage 3 (Fine):** $\pm 2$ steps @ `5 mm`, $\pm 2$ steps @ `0.25°`
4. **Acceptance & Fast-Spin Protection:** Pose accepted if $J \ge 0.42$ and inlier support ($\text{fraction with } L \ge 0.50$) $\ge 0.46$. During rapid un-odometered spins (`Δyaw > 7°` or `|omega| > 75`), new wall hits are suppressed to prevent rotational scan-twist smearing.

### 5.4 2-Pass Chamfer Euclidean Distance Transform
After map updates, `rebuildClearanceField()` computes obstacle distance $D(c)$ in $O(N_{\text{obs}})$ time over the fused LiDAR + Ultrasonic obstacle mask (`#` = `0 mm`) using a forward-and-backward raster sweep with orthogonal weight `50 mm` and diagonal weight `50√2 = 70.71 mm`.

---

## 6. Any-Angle Theta\* Path Planning & Arm-Aware Holonomic Control

**Implementation:** [`pc-controller/CoreSlamNav.cpp`](../pc-controller/CoreSlamNav.cpp) (`HolonomicNavigator`)

### 6.1 Clearance-Aware A\* + Any-Angle String-Pulling (Theta\*-Style)
- **Graph Search:** 8-connected A\* on the 50 mm grid using **Octile heuristic** ($h = 14\min(\Delta x, \Delta y) + 10|\Delta x - \Delta y|$) with:
  - **Hard clearance:** $D(v) \ge R_{\text{safe}}$ (`265 mm` cruising for the +15 cm arm; `135 mm` close approach; gracefully relaxed near Home Base).
  - **Wall-Escape Mathematical Guarantee:** If the robot starts near a wall ($D(u) < R_{\text{safe}}$), any step satisfying $D(v) > D(u)$ and $D(v) \ge 50\text{ mm}$ is permitted so the planner **never** deadlocks against a wall.
  - **Soft centering cost:** For $D(v) < 560\text{ mm}$, adds $\lfloor 0.22(560 - D(v)) \rfloor$ to keep trajectories centered in hallways; unknown cells `?` incur `+16`.
- **Any-Angle Smoothing:** Greedy backward Bresenham line-of-sight (LOS) string-pulling removes staircase grid artifacts while guaranteeing minimum clearance along every chord.

### 6.2 Asymmetric T-Shaped SAT Collision Check & Arm Turn-Arc Guard
Because the parked robotic arm protrudes `+150 mm` forward, the robot footprint is an **asymmetric T-shape**:
- Chassis rectangle: $x \in [-140, +140]\text{ mm}$, $|y| \le 115\text{ mm}$
- Arm rectangle: $x \in [+125, +290]\text{ mm}$, $|y| \le 80\text{ mm}$

`boxTranslationFits()` checks swept straight Mecanum translations using the **Separating Axis Theorem (SAT)** across 5 axes: world $(1,0), (0,1)$, body forward $\mathbf{f}$, body left $\mathbf{l}$, and translation normal $(-\Delta y, \Delta x)$. This enables **narrow-aisle straight passage** even where a turning circle cannot fit, and **close-panel sidestepping** (probing lateral offsets `±75..±400 mm`) around glass edges.

Before any rotation (`|yawErr| > 22°`), `armTurnArcClear()` samples the arm midpoint and tip every `15°` along the turn arc. If the arm would sweep into a wall, the controller computes the $3 \times 3$ **clearance gradient** $\nabla D$ and translates holonomically into open space *before* spinning.

### 6.3 Pure-Pursuit Holonomic Tracking
Tracks a lookahead point `340 mm` ahead along the smoothed path in robot body coordinates `(bodyFwd, bodyLeft)`, with linear deceleration inside `320 mm`, heading-error speed coupling $\max(0.45, \cos(0.7\,e_\psi))$, and simultaneous $(v_x, v_y, \omega = 135\,e_\psi)$ Mecanum commands.

---

## 7. Frontier + Boustrophedon Camera-Frustum Coverage Planner

**Implementation:** [`pc-controller/RoomMissionAndSim.cpp`](../pc-controller/RoomMissionAndSim.cpp) (`RoomCoverageMission`)

1. **Camera Frustum Raycasting:** On every tick, 65 rays span the camera's $64^\circ$ horizontal FoV over $[180, 1150]\text{ mm}$ (halting immediately at `#` walls) to mark observed free floor cells as `inspected_`.
2. **Reachability Flood-Fill:** BFS from the robot pose identifies all reachable free cells (`clearance ≥ 100 mm`) and filters out single-cell corner discretization noise (requiring $\ge 2$ uninspected neighbors).
3. **Boustrophedon + Information-Gain Vantage Scoring:** Samples candidate navigable poses across 550 mm-wide lanes (`11` cells) and scores each pose by visible uninspected floor gain (`cameraCanSee()` LOS check):

$$
\text{Score}(p) = 45\,N_{\text{gain}} + 18\,N_{\text{lane0}} - 0.45\,d_{\text{robot}} - 85\,|\Delta\psi|
$$

4. **Frontier Fallback:** Once all mapped floor is inspected, advances to the nearest unknown-space frontier cluster ($\ge 2$ `?` neighbors). When `coverage ≥ 98.5%` and no frontiers remain, coverage completes (`100%`) and the robot returns to Home Base `(0, 0)`.

---

## 8. AI Vision (YOLO11n), 2-Stage Ground-Plane Calibration & Visual Servoing

**Implementation:** [`python_vision/yolo_camera.py`](../python_vision/yolo_camera.py), [`python_vision/camera_calibration.json`](../python_vision/camera_calibration.json)

### 8.1 Real-Time YOLO11n Pipeline (3-Thread Zero-Backlog)
- **Model:** Custom **YOLO11n** (`best.pt`, single class `crumpledPaper`) trained on 6,461 Roboflow images (50 epochs, `640×640`, Tesla T4): **Precision = 98.3%**, **Recall = 97.8%**, **mAP@50 = 98.6%**, **mAP@50-95 = 77.0%**.
- **Latency Optimization:** `camera_reader` scans raw TCP bytes for the *newest* JPEG markers (`0xFF 0xD8`..`0xFF 0xD9`) and discards queued burst frames; `yolo_worker` runs auto-selected `CUDA (FP16)` / `MPS` / `CPU` inference (`conf ≥ 0.50`); `mission_poster` asynchronously POSTs sorted detections every `≥ 60 ms`.

### 8.2 Two-Stage Distortion-Aware Ground-Plane Calibration (`H + Ridge Poly2`)
For each detected bounding box $(x_1, y_1, x_2, y_2)$, the floor contact pixel is the bottom-center $(u, v) = (\frac{x_1+x_2}{2},\ y_2)$. Because the OV3660 wide-angle lens exhibits radial distortion and 3D paper balls introduce oblique parallax, a pure planar Homography $H$ degrades near the image edges. `GroundPlaneCalibrator` implements a **2-stage model**:

1. **Stage 1 — Planar Homography $H$:** Maps normalized `640×480` pixel coordinates to preliminary floor coordinates $(x_h, y_h) = \text{proj}(H [u, v, 1]^T)$.
2. **Stage 2 — LOO-CV Ridge-Regularized Degree-2 Polynomial Residual Warp:** With $\ge 8$ calibration points, builds standardized quadratic features $\boldsymbol{\phi}(x_h, y_h) = [1, \tilde{x}, \tilde{y}, \tilde{x}^2, \tilde{x}\tilde{y}, \tilde{y}^2]$ and solves Ridge regression for residual error $\mathbf{r} = \mathbf{y}_{\text{true}} - \mathbf{y}_h$:

$$
\mathbf{W} = \big(\boldsymbol{\Phi}^T \boldsymbol{\Phi} + \lambda \mathbf{I}_0\big)^{-1} \boldsymbol{\Phi}^T \mathbf{r}, \qquad
\hat{\mathbf{p}} = \mathbf{y}_h + \text{clip}\!\big(\boldsymbol{\phi}^T \mathbf{W},\ [-6, +6]\text{ cm}\big)
$$

Regularization $\lambda \in \{10^{-3}, 10^{-2}, 0.05, 0.2, 1.0\}$ is automatically selected via **exact Leave-One-Out Cross-Validation (LOO-CV)** and only enabled if it beats pure Homography by `> 0.02 cm`.
- **Current Deployed Calibration (`camera_calibration.json`, 11 points, `H+poly2(lam=1)`):**
  - **Mean fit error:** `0.505 cm` | **Max fit error:** `0.908 cm` | **LOO-CV mean error:** `1.292 cm`

### 8.3 5-Phase Closed-Loop Mecanum Visual Servoing
When a paper is within `x ≤ 55 cm, |y| ≤ 32 cm`, Mission Control switches from SLAM navigation to `computeVisualAlignStep()` using EMA-filtered camera coordinates ($\alpha = 0.60$, target `x = 12.5 cm`, `y = 0 cm`):
1. **Phase 1 (Coarse Rotate):** If `x > 30 cm` or `|y| > 6.5 cm`, rotate in place ($\omega = -7y$, deadband-lifted `[52..84]`, hysteresis enter `2.0 cm` / exit `3.5 cm`).
2. **Phase 2 (Coupled Approach + Strafe):** If `|x - 12.5| > 1.0 cm`, drive $v_x = 9(x - 12.5)$ (`[52..88]`) while simultaneously strafing $v_y = -15y$ (`±68`) whenever `|y| > 0.6 cm`.
3. **Phase 3 (Fine Pure Strafe):** At pickup distance, pure sideways strafe ($v_y = -15y$, `[56..76]`) until **both** filtered `|y| ≤ 0.8 cm` AND raw `|y_raw| ≤ 1.1 cm` (prevents EMA lag from triggering an off-center grasp).
4. **Phase 4 (Center Lock Settle):** Holds stopped for `0.45 s` and locks `dist = clamp(x, 8.0..21.0) cm`.
5. **Phase 5 (Pre-Pick +1.0 cm Forward Creep & Trigger):** Advances gently forward (`vx = 52`, `vy = ω = 0`) by `+1.0 cm` via closed-loop camera `x` (with `0.30 s` blind-spot fallback and `1.50 s` timeout), brakes and settles for `0.25 s`, then transmits UDP `ARM PICK` with the locked pre-creep distance.

---

## 9. 4-DOF Robotic Arm: 2D Inverse Kinematics & Quintic S-Curve Control

**Implementation:** [`lib/ServoArm/ServoArm.h`](../lib/ServoArm/ServoArm.h), [`lib/ServoArm/ServoArm.cpp`](../lib/ServoArm/ServoArm.cpp)

### 9.1 Analytical 2D 3-DOF Inverse Kinematics (Sagittal X–Z Plane)
Link lengths: $L_1 = 9.8\text{ cm}$, $L_2 = 7.0\text{ cm}$, $L_3 = 12.0\text{ cm}$, base height $z_{\text{base}} = 7.2\text{ cm}$, sensor offset $x_{\text{offset}} = 5.0\text{ cm}$, default grasp height $z_{\text{tip}} = 4.5\text{ cm}$.

1. **Target in J1 Frame & Wrist Decoupling:** Given distance from front US $d_{\text{US}}$ and desired gripper pitch $\phi$ (default $-60^\circ$, i.e. $30^\circ$ off straight-down):

$$
x_{\text{tip}} = d_{\text{US}} + 5.0, \qquad z_{\text{rel}} = z_{\text{tip}} - 7.2
$$

$$
x_w = x_{\text{tip}} - L_3 \cos\phi, \qquad z_w = z_{\text{rel}} - L_3 \sin\phi, \qquad r = \sqrt{x_w^2 + z_w^2}
$$

2. **Law of Cosines (Elbow-Up Configuration):**

$$
\cos(s_2) = \frac{r^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad s_2 = \arccos(\cos s_2) \in [0^\circ, 180^\circ]
$$

$$
\theta_1 = \operatorname{atan2}(z_w, x_w) + \operatorname{atan2}\!\big(L_2 \sin s_2,\ L_1 + L_2 \cos s_2\big)
$$

3. **Servo Angle Mapping & Gravity Flex Compensation:**

$$
J_1 = 180^\circ - \theta_1, \qquad J_2 = s_2 - 5.0^\circ\ (\text{flex offset}), \qquad J_3 = (\theta_1 - s_2) + 90^\circ - \phi
$$

4. **Validation & Pitch Search:** Verifies floor clearance ($z_{J2}, z_{J3} \ge 1.5\text{ cm}$) and joint limits ($J_1 \in [15^\circ, 165^\circ]$, $J_2 \in [5^\circ, 175^\circ]$, $J_3 \in [0^\circ, 180^\circ]$). If the preferred pitch fails, automatically searches $\phi \pm 5^\circ, \pm 10^\circ, \dots, \pm 25^\circ$.

### 9.2 Quintic S-Curve Trajectory & Collision-Free 2-Stage Unfold
Every joint move is interpolated at 50 Hz using a **5th-order Minimum-Jerk (Quintic) polynomial** over normalized time $t \in [0, 1]$:

$$
s(t) = 6t^5 - 15t^4 + 10t^3, \qquad s'(0)=s'(1)=0, \qquad s''(0)=s''(1)=0
$$

Zero velocity and zero acceleration at both endpoints eliminate mechanical whip and chassis oscillation. In addition:
- **2-Stage LiDAR & Camera Clearance (`cmdPick`/`cmdDrop`):** Lifts $J_1 \to 65^\circ$ (clears front camera), opens $J_2 \to 85^\circ$ (stays forward of rear LiDAR tower), leans $J_1 \to 95^\circ$ before opening $J_2$ further, then descends smoothly in one continuous S-curve.
- **Wake Stabilization & Auto-Release:** Holds initial angle for `100 ms` (5 PWM cycles) when waking from relaxed `0%` duty, moves at slower wake speed (`J1: 75 ms/deg` vs `38 ms/deg`), pauses `150 ms` between joints, and cuts PWM to `0%` `220 ms` after parking (`J1=40°, J2=170°, J3=40°`) to prevent servo overheating and SER0049 5-second overload cutoff.
