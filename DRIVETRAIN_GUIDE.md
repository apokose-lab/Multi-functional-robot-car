# Mecanum Drivetrain Guide

This document describes how the drivetrain code works today: which board does what, the sign conventions, the control modes and where the safety limits are applied.

## 1. Architecture

```text
PC Mission Control --UDP DRIVE (vx, vy, omega, pidMode) at 40 Hz--> ESP32-S3 Brain
                                                                     |
            src/ESP32_Brain/main.cpp: watchdog, directional safety (guardMotion)
            src/ESP32_Brain/WheelControl.h: SmartWheelController
                - slew-rate ramping
                - lib/MecanumKinematics: inverse kinematics + normalisation
                - control mode (open loop / ESP PID / driver PID)
                                                                     |
                    UART 115200, ControlPacket (13 bytes) every 20 ms (50 Hz)
                                                                     v
                                               Cytron Motion 2350 Pro (RP2350)
            src/Motion2350_Driver/main.cpp, lib/MotorPID: H-bridge PWM (20 kHz),
            quadrature encoders, optional 50 Hz PID, 350 ms UART watchdog
                                                                     |
                    MotionFeedbackPacket (25 bytes) every 40 ms (25 Hz) back to the Brain
```

Pin assignments of the Motion 2350 Pro are in `lib/MotorPID/MotionPins.h`. Packet layouts are in `lib/RobotProtocol/RobotProtocol.h`.

## 2. Coordinate system and wheel order

```text
                +vx (forward)
                     ^
          [M1: FL] -----  [M2: FR]
             |               |
 +vy (left) <-    +omega     -> -vy (right)
             |    (CCW)      |
          [M3: RL] -----  [M4: RR]
                     v
                -vx (backward)
```

| Input | Range at the Brain | Positive meaning |
|---|---|---|
| `vx` | -185 .. 185 (clamped to `MAX_SAFE_PWM`) | forward |
| `vy` | -185 .. 185 | strafe left |
| `omega` | -185 .. 185 | rotate counter-clockwise |

The inputs are PWM-scale commands (full scale 255), not physical speeds.

## 3. Inverse kinematics and normalisation

`lib/MecanumKinematics` holds two pure functions without Arduino dependencies:

- `MecanumKinematics::inverse(vx, vy, omega, wheels)`:
  - `M1 FL = vx - vy - omega`
  - `M2 FR = vx + vy + omega`
  - `M3 RL = vx + vy - omega`
  - `M4 RR = vx - vy + omega`
- `MecanumKinematics::normalize(wheels, maxMagnitude)`: if any wheel exceeds `maxMagnitude`, all four are scaled by the same factor. This keeps the direction of travel and the turn ratio, where clipping single wheels would change them.

`SmartWheelController::update()` calls both with `maxMagnitude = MAX_SAFE_PWM` (185).

## 4. SmartWheelController (Brain)

`setTarget(vx, vy, omega, mode)` stores the clamped target. `update()` must be called every loop iteration. Every 20 ms it does the following:

1. **Ramping.** Each axis moves towards its target with a slew limit: +7.5 per tick when accelerating and -38 per tick when braking (omega: 8 / 40). On a direction reversal the axis first ramps to zero. This limits current peaks on the 2S battery that could brown out the ESP32-S3.
2. **Kinematics.** The ramped values go through `inverse()` and `normalize()`.
3. **Mode selection.** The mode comes from `PidControlMode`:

| Mode | Value | What is sent to the Motion 2350 Pro |
|---|---|---|
| `OPEN_LOOP_RAMPED` | 0 | Wheel PWM, `pid_enable = 0`. Default; also the fallback when encoders are not healthy. |
| `SMART_ESP_PID` | 1 | PWM from a feed-forward + PI loop on the Brain. Target RPM = `wheel / 255 * MAX_RPM` with `MAX_RPM = 110`. The correction is limited to ±40 PWM around the open-loop value. Used only while the driver is alive and all four encoders are healthy. |
| `DRIVER_HW_PID` | 2 | Wheel RPM targets (`wheel / 255 * 110`), `pid_enable = 1`. The Motion 2350 Pro runs its own PID. Used only while all encoders are healthy. |

The PC chooses the mode per DRIVE packet (`pidMode`).

Other functions:
- `stopImmediate()` sets all targets and ramps to zero and sends a zero packet.
- `brakeBlockedAxes(x, y, spin)` zeroes a blocked axis without ramping. It is called by the safety guard.
- `startWheelDiagnostic()` spins each wheel in turn and records peak RPM (serial `w` or UDP `NET_CMD_WHEEL_DIAG`).
- `arm*()` send `ArmCommandPacket`s to the Motion 2350 Pro.

Encoder health and polarity are observed from the feedback packets (`observeEncoderHealthAndPolarity()`). See T1.4 in `REVIEW_TASKS.md` for the open polarity work.

## 5. Safety layers between the PC command and the wheels

In order:

1. **Brain remote watchdog.** No DRIVE packet for `REMOTE_WATCHDOG_MS` (250 ms) stops the robot.
2. **Directional safety (`guardMotion`).** LiDAR sectors and the three ultrasonic sensors give per-direction clearances. Blocked axes are set to zero. While LiDAR data is older than 650 ms, back and spin count as blocked and forward/side commands are capped at 60.
3. **Brain current limits.** `MAX_SAFE_PWM` (185) and the slew limits.
4. **Motion 2350 Pro UART watchdog.** No ControlPacket for 350 ms stops all motors.

## 6. Bench diagnostics

| Where | Command | Effect |
|---|---|---|
| Brain USB console | `w` | Wheel diagnostic (each wheel in turn) |
| Brain USB console | `x` / `d` | Stop |
| Brain USB console | `r` | Local demo mode (drives on its own with the safety guard) |
| Motion USB console | `encraw` | Runs each motor forward for 600 ms (PWM 80) and prints raw encoder counts. Wheels must be off the ground. |

## 7. Where to change what

- Driving behaviour and safety: `src/ESP32_Brain/main.cpp`, `src/ESP32_Brain/WheelControl.h`.
- Kinematics: `lib/MecanumKinematics`.
- Motor PWM, encoders, PID on the driver: `lib/MotorPID`. Change it only when the wiring or the PID tuning changes.
- Pins: `lib/MotorPID/MotionPins.h` (Motion 2350 Pro). Brain pins are at the top of `src/ESP32_Brain/main.cpp`.
