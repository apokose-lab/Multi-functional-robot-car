# Contributing

## Branches

- `main` holds the state that runs on the robot.
- Work on a short-lived branch named `<type>/<short-topic>`, e.g. `fix/median3-filter`, `feat/encraw-diagnostic`, `docs/wiring-table`, `refactor/cleanup`.
- Do not rewrite history on shared branches.

## Commits

One logical change per commit. Message format:

```text
type(scope): summary in the imperative, lower case, no full stop

Why the change is needed and anything the reader cannot see in the diff.
```

- `type`: `feat`, `fix`, `refactor`, `perf`, `test`, `docs`, `style`, `build`, `ci`, `chore`.
- `scope`: the part of the project, e.g. `brain`, `motion`, `camera`, `pc`, `vision`, `protocol`, `lidar`, `safety`, `readme`.
- If the commit changes runtime behaviour, say so and describe the change in the body.
- If the commit changes a packet layout (`lib/RobotProtocol/`), change both sides in the same commit, keep `#pragma pack(1)` and the `static_assert(sizeof(...))` checks, and write in the body that both boards must be flashed together.

## Before you commit

Build every target you touched and run the tests:

| Area | Command |
|---|---|
| ESP32-S3 Brain | `pio run -e esp32s3_brain` |
| Motion 2350 Pro | `pio run -e motion2350_pro` |
| ESP32-S3 AI Camera | `pio run -e esp32s3_camera` |
| Firmware unit tests (`test/`) | `pio test -e native` |
| PC Mission Control | `cmake -S pc-controller -B pc-controller/build` then `cmake --build pc-controller/build --config Release` |
| PC self-tests | `ctest --test-dir pc-controller/build -C Release` (runs `--glass-test` and `--headless-test`) |
| Vision client | `python -m py_compile python_vision/yolo_camera.py` |

The Brain and Camera builds need `lib/RobotSecrets/RobotSecrets.h`; copy it from `RobotSecrets.example.h`. Never commit that file or any other credentials, tokens or personal IP addresses.

PC Mission Control targets Windows. On other systems it builds and the self-tests run, but UDP/HTTP networking is only supported on Windows.

## Code style

- C/C++: `.clang-format` in the repository root (4-space indent, Allman braces, 120 columns). Run `clang-format -i` on the files you changed. Do not reorder includes.
- Units as name suffixes (`timeoutMs`, `distanceMm`, `speedRpm`), `enum class` instead of integer codes, named `constexpr` constants instead of magic numbers.
- Comments explain why, in plain technical English, without unmeasured claims.
- Python: specific exceptions, `logging` for diagnostics, short functions.

## Hardware facts

Pin numbers, wiring, encoder polarity, motor directions, servo limits and calibration values come from measurements on the robot. Do not change them based on assumptions; record where a new value came from in the commit message.
