# CLAUDE.md — Rules for AI agents working in this repository

This repository is a multi-board robot project:

| Folder | What it is | Build |
|---|---|---|
| `src/ESP32_Brain/` | ESP32-S3 "Brain" firmware (sensors, safety, Wi-Fi/UDP) | `pio run -e esp32s3_brain` |
| `src/Motion2350_Driver/` | Cytron Motion 2350 Pro (RP2350) firmware (motors, PID, servo arm) | `pio run -e motion2350_pro` |
| `src/ESP32_Camera/` | ESP32-S3 AI Camera firmware (MJPEG stream) | `pio run -e esp32s3_camera` |
| `lib/` | PlatformIO libraries shared by the firmware targets | (built with the targets) |
| `pc-controller/` | Windows C++17 Mission Control (SLAM, navigation, REST API) | `cmake -S pc-controller -B pc-controller/build && cmake --build pc-controller/build` |
| `python_vision/` | YOLO11n paper detection client (Python) | `python3 -m py_compile python_vision/yolo_camera.py` |
| `hardware/CAD/STL/` | 3D-printable parts | — |
| `Flowcharts/` | draw.io SVG diagrams | — |

The task list for the current clean-up is in `REVIEW_TASKS.md`. Work through it in order.

## Hard rules

1. **Do not change the folder architecture.** Do not move, rename or delete any top-level folder or any folder under `src/`, `lib/`, `pc-controller/`, `python_vision/`, `hardware/` or `Flowcharts/`.
   - Allowed: editing files, splitting a header-only class into `.h` + `.cpp` in the same folder, deleting files explicitly listed in `REVIEW_TASKS.md`, renaming files explicitly listed there, and adding a new library folder inside `lib/` that follows the existing `lib/<Name>/` pattern.
   - Allowed new top-level items only: `test/` (PlatformIO unit tests), `.github/`, `.clang-format`, `.editorconfig`, `LICENSE`, `CONTRIBUTING.md`, `platformio_override.ini.example`.
   - Anything else structural: stop and ask.
2. **Never guess hardware facts.** Pin numbers, wiring, encoder polarity, motor directions, servo limits, chassis dimensions and calibration values come from the human. If a task needs one, stop and ask with a concrete question.
3. **Behaviour-preserving by default.** Refactors, renames, formatting and comment changes must not change runtime behaviour. A task that intentionally changes behaviour is marked `[BEHAVIOUR]` in `REVIEW_TASKS.md`; describe the change in the commit message.
4. **Keep every target building.** After each task, run the builds of every target you touched (table above). If PlatformIO is unavailable, say so explicitly; never claim a build passed that you did not run.
5. **Run the existing PC tests** after any change under `pc-controller/` or `lib/LIDAR-C1/`:
   `pc-controller/build/robot_cleaner_pc --glass-test` and `--headless-test` (`.exe` on Windows). Both must still pass.
6. **One task = one commit**, message format `type(scope): summary` (e.g. `fix(brain): correct median3 filter`). Do not push. Do not rewrite git history.
7. **No secrets in the repo.** Never write Wi-Fi SSIDs, passwords, tokens or IPs of personal machines into tracked files.
8. **Protocol changes are coordinated.** Any change to a packet struct must be made on both sides (firmware and `pc-controller`) in the same commit, keep `#pragma pack(1)`, and add `static_assert(sizeof(T) == N)`.

## Style

- C++: follow `.clang-format` once it exists. Units as name suffixes (`timeoutMs`, `distanceMm`, `speedRpm`). `enum class` instead of bare integer codes. Named `constexpr` constants instead of magic numbers.
- Comments explain *why*, in plain technical English. No marketing tone, no exclamation marks, no unmeasured claims ("rock-solid", "NEVER", "zero dropped").
- Python: functions under ~60 lines, specific exceptions instead of bare `except Exception`, `logging` instead of `print` for diagnostics.

## How to work

- Before editing, state which task from `REVIEW_TASKS.md` you are doing and which files you will touch.
- If a task turns out bigger or riskier than described, stop and report instead of improvising.
- At the end of each task report: files changed, builds/tests run and their result, anything the human must verify on the real robot.
