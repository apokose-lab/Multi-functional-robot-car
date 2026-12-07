# REVIEW_TASKS.md — Clean-up task list

Source: code review of 2026-12-07. Work in order. Tick each box in the same commit that completes it.
Tasks marked `[ASK]` need an answer from the human before you start. Tasks marked `[BEHAVIOUR]` intentionally change runtime behaviour.

## Phase 0 — Baseline

- [ ] T0.1 Build every target and run both PC tests. Record the results (warnings count, pass/fail) at the bottom of this file under "Baseline". Change nothing else.

## Phase 1 — Safety and hardware bugs

- [ ] T1.1 `[BEHAVIOUR]` Wi-Fi credentials out of code. `src/ESP32_Brain/FastUdpLink.h` and `src/ESP32_Camera/main.cpp` hard-code SSID/password. Create `lib/RobotSecrets/RobotSecrets.example.h` (placeholders) and make both targets include `RobotSecrets.h`; add `lib/RobotSecrets/RobotSecrets.h` to `.gitignore`; fail the build with a clear `#error` if it is missing. Update README setup steps. (The human rotates the real password and cleans git history; you do not.)
- [ ] T1.2 `[ASK]` `[BEHAVIOUR]` Pin conflict on Motion 2350 Pro: GP4 is both `ServoArm::PIN_J4_GRIP` and `ENC_A[0]` in `lib/MotorPID/MotorPID.cpp`; GP5–GP7 (servo ports) are also used as encoder inputs. Ask the human which GPIOs the M1/M2 encoders are physically wired to. Then move all Motion 2350 pin numbers into one `lib/MotorPID/MotionPins.h` (or similar) and add `static_assert`s that no pin is used twice.
- [ ] T1.3 `[BEHAVIOUR]` `median3()` in `src/ESP32_Brain/AsyncUltrasonic.h` returns the minimum for some orders, e.g. `(3,1,0) -> 0` instead of 1. Replace with `std::max(std::min(a, b), std::min(std::max(a, b), c))`. Add a unit test (see T3.5).
- [ ] T1.4 `[ASK]` `[BEHAVIOUR]` Encoder polarity is auto-flipped at runtime in two places: `MotorPID::update()` (`wrongSignTicks_`) and `SmartWheelController::observeEncoderHealthAndPolarity()` (`invertVotes_`). Remove both auto-flips. Ask the human for the fixed per-wheel encoder signs (current `encDir_` default is `{1,1,1,-1}`) and store them as constants. If a wrong sign is detected, stop that motor and report it in telemetry instead of flipping.
- [ ] T1.5 `[BEHAVIOUR]` LiDAR fail-open: in `buildClearances()` (`src/ESP32_Brain/main.cpp`) stale LiDAR leaves all directions at 9999 mm, and the back has no ultrasonic. When LiDAR is stale: treat `backMm` and `spinMm` as blocked and cap forward/side speed to a named constant (ask the human for the value; propose 60). Add a `SAFETY_LIDAR_STALE` bit to `safetyFlags` and show it in the PC dashboard.
- [ ] T1.6 `[BEHAVIOUR]` Remove `NET_FLAG_BYPASS_SAFETY` from the Brain firmware (the PC never sends it).
- [ ] T1.7 `[BEHAVIOUR]` PC HTTP API (`pc-controller/UdpAndWebServer.cpp`) binds `INADDR_ANY` and sends `Access-Control-Allow-Origin: *`. Default to `127.0.0.1`; add a `--lan` command-line flag to bind all interfaces; remove the wildcard CORS header. Update `pc-controller/README.md` (the Python vision client uses localhost, so it keeps working).
- [ ] T1.8 `[ASK]` `[BEHAVIOUR]` Command watchdog: Brain uses 900 ms (`REMOTE_WATCHDOG_MS`), Motion uses 350 ms. Ask the human how often the PC sends DRIVE packets, then set the Brain value to about 3x that period (likely 250–300 ms) as a named constant.
- [ ] T1.9 Serial-console arm commands in `handleSerialCommands()` must go through the same path as UDP arm commands (`startArmHook`) so `MODE_ARM_ACTION` is set consistently.
- [ ] T1.10 Camera firmware: when Wi-Fi or camera init fails, `setup()` returns and the board idles forever. Retry with back-off and call `ESP.restart()` after a limit.

## Phase 2 — Remove dead and duplicate material

- [ ] T2.1 Delete `lib/Ultrasonic/` (not included anywhere; replaced by `AsyncUltrasonic`). Delete `lib/README` (PlatformIO template text).
- [ ] T2.2 `MecanumKinematics` is included by `WheelControl.h` but never used; `WheelControl.h` re-implements the same kinematics (and `MAX_RPM` differs: 120 vs 110). Reduce `lib/MecanumKinematics` to the pure kinematics + normalisation function, make `SmartWheelController` call it, and remove the unused maneuver API. Update `DRIVETRAIN_GUIDE.md` to describe what the code actually does.
- [ ] T2.3 Remove `.DS_Store` from git (`git rm --cached`) and add it to the root `.gitignore`. Clean the root `.gitignore` (stale `ESP32_Brain/.pio/`, `Arduino_Motor/.pio/`, unused `include/secrets.h`, duplicate `compile_commands.json`).
- [ ] T2.4 Fix PC compiler warnings: unused `xorChecksum`, `ensureWinsock`, `openBrowser` (make `--no-browser` actually work).
- [ ] T2.5 Rename `lib/LIDAR-C1/LIdarSectors.cpp` to `LidarSectors.cpp` (`git mv`).
- [ ] T2.6 `[ASK]` STL files: ask the human whether `ULTRASONIC SENSOR MOUNT (1).stl` and `US Mount.stl` are both needed, then rename to kebab-case names without spaces and update `hardware/CAD/STL/README.md`.
- [ ] T2.7 Strip outputs from `python_vision/training/*.ipynb` (do not change cells).
- [ ] T2.8 `[ASK]` `python_vision/best.pt` (5.5 MB) is committed although README says it is not. Ask the human: keep it in git, move it to Git LFS, or publish it as a GitHub Release asset. Make README match the decision.

## Phase 3 — Structure inside the existing folders

- [ ] T3.1 Single source of truth for the UDP protocol: move `NetCommandPacket`, `NetTelemetryPacket`, scan chunk structs, flags and the XOR checksum into a host-compilable header in `lib/RobotProtocol/` (no `Arduino.h` in that header). Make `src/ESP32_Brain/FastUdpLink.h` and `pc-controller/UdpAndWebServer.h` use it (add the include path in `pc-controller/CMakeLists.txt`, like `LIDAR-C1`). Add `static_assert` sizes. Also replace the `vx`/`vy` overloading for arm distance/height with named fields only if the human agrees `[ASK]`.
- [ ] T3.2 Add a protocol version byte to the UART packets in `lib/RobotProtocol/RobotProtocol.h` (both boards in the same commit) `[BEHAVIOUR]`.
- [ ] T3.3 Move shared robot constants (chassis 250x200 mm, arm reach 10–21 cm, camera-to-sensor offset 12.5 cm, safety distances 220/180/190/580 mm, max RPM) into one named-constant header in `lib/` used by firmware and PC. Behaviour must not change.
- [ ] T3.4 Split header-only implementations: `WheelControl.h`, `FastUdpLink.h` into `.h` + `.cpp` in the same folder. Move `AsyncUltrasonic.*` into a new `lib/AsyncUltrasonic/`. Move safety logic from `lib/LIDAR-C1/ObstacleAvoidance.h` into a new `lib/Safety/`. Then simplify the `lib_ignore` lists in `platformio.ini`.
- [ ] T3.5 Add a `[env:native]` to `platformio.ini` and `test/` with unit tests for: `median3`, `LidarC1Protocol` parsers, `LidarSectorAccumulator`, `evaluateDirectionalSafety`, `PacketParser`/`DualPacketParser`. Register the two PC tests with CTest (`enable_testing()` + `add_test`).
- [ ] T3.6 Pin versions: `platform = espressif32@<current>`, the RP2350 platform git URL with `#<commit>`, and exact versions in `python_vision/requirements.txt`. Use the versions that currently build.
- [ ] T3.7 Refactor `python_vision/yolo_camera.py`: split the ~600-line `main()` into small classes/functions (stream reader, detector, ground-plane mapping, mission client), replace broad `except Exception`, use `logging`. CLI arguments and behaviour unchanged.
- [ ] T3.8 Move the HTTP route handling out of `main()` in `pc-controller/main.cpp` into its own function/file. Behaviour unchanged.
- [ ] T3.9 Non-Windows builds of `pc-controller`: networking is silently compiled out. Add `#else #error "pc-controller networking currently supports Windows only"` or a POSIX implementation `[ASK]`.

## Phase 4 — Presentation

- [ ] T4.1 Add `.clang-format` (4-space indent, Allman braces, 120 columns — matches the Brain code) and `.editorconfig`; format all C/C++ under `src/`, `lib/`, `pc-controller/` in ONE separate commit with no other changes.
- [ ] T4.2 Rewrite marketing-style comments ("rock-solid", "NEVER", exclamation marks) into plain technical comments. Comments only.
- [ ] T4.3 Replace bare integer codes with `enum class`: `armStatus` (0–3), `armAction` (1–7), and turn `startArmHook`'s `if/else` chain into a `switch`.
- [ ] T4.4 README: fix every mismatch — `best.pt` statement, credentials statement, "SLAM Completed" vs "Future Improvements", Windows PC vs MacBook, three (not two) microcontrollers, folder tree (`Flowcharts/`, `pc-controller/`, `DRIVETRAIN_GUIDE.md`), PC build steps, embed `Flowcharts/system_architecture.drawio.svg`. `[ASK]` contributor names and licence.
- [ ] T4.5 `[ASK]` Add a wiring/pin table and power diagram section (the human provides the facts; you format them).
- [ ] T4.6 Add `LICENSE` (licence chosen by the human) and a short `CONTRIBUTING.md` (branch naming, commit format, build/test commands).
- [ ] T4.7 Add `.github/workflows/ci.yml`: build the three PlatformIO envs, run `pio test -e native`, build `pc-controller` on `windows-latest` and run its tests.

## Baseline

(filled in by T0.1)
