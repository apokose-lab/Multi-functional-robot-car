# REVIEW_TASKS.md — Clean-up task list

Source: code review of 2026-12-07. Work in order. Tick each box in the same commit that completes it.
Tasks marked `[ASK]` need an answer from the human before you start. Tasks marked `[BEHAVIOUR]` intentionally change runtime behaviour.

## Phase 0 — Baseline

- [x] T0.1 Build every target and run both PC tests. Record the results (warnings count, pass/fail) at the bottom of this file under "Baseline". Change nothing else.

## Phase 1 — Safety and hardware bugs

- [x] T1.1 `[BEHAVIOUR]` Wi-Fi credentials out of code. `src/ESP32_Brain/FastUdpLink.h` and `src/ESP32_Camera/main.cpp` hard-code SSID/password. Create `lib/RobotSecrets/RobotSecrets.example.h` (placeholders) and make both targets include `RobotSecrets.h`; add `lib/RobotSecrets/RobotSecrets.h` to `.gitignore`; fail the build with a clear `#error` if it is missing. Update README setup steps. (The human rotates the real password and cleans git history; you do not.)
- [x] T1.2 `[BEHAVIOUR]` Pin conflict on Motion 2350 Pro: GP4 is both `ServoArm::PIN_J4_GRIP` and `ENC_A[0]` in `lib/MotorPID/MotorPID.cpp`. Answered: M1 encoder is physically on GP28/GP29 (code says GP4/GP5); GP4 stays the gripper; no other pin changes. Move all Motion 2350 pin numbers into `lib/MotorPID/MotionPins.h` and add `static_assert`s that no pin is used twice. Note the GP29/VIN issue in `MotionPins.h` and in README "Known issues".
- [x] T1.3 `[BEHAVIOUR]` `median3()` in `src/ESP32_Brain/AsyncUltrasonic.h` returns the minimum for some orders, e.g. `(3,1,0) -> 0` instead of 1. Replace with `std::max(std::min(a, b), std::min(std::max(a, b), c))`. Add a unit test (see T3.5).
- [ ] T1.4 `[BEHAVIOUR]` (partial: add the `encraw` diagnostic on the Motion USB console; do NOT remove the auto-flips yet, the human decides after measuring on the robot) Encoder polarity is auto-flipped at runtime in two places: `MotorPID::update()` (`wrongSignTicks_`) and `SmartWheelController::observeEncoderHealthAndPolarity()` (`invertVotes_`). Remove both auto-flips. Ask the human for the fixed per-wheel encoder signs (current `encDir_` default is `{1,1,1,-1}`) and store them as constants. If a wrong sign is detected, stop that motor and report it in telemetry instead of flipping.
- [x] T1.5 `[BEHAVIOUR]` LiDAR fail-open: in `buildClearances()` (`src/ESP32_Brain/main.cpp`) stale LiDAR leaves all directions at 9999 mm, and the back has no ultrasonic. When LiDAR is stale: treat `backMm` and `spinMm` as blocked and cap forward/side speed to a named constant (ask the human for the value; propose 60). Add a `SAFETY_LIDAR_STALE` bit to `safetyFlags` and show it in the PC dashboard.
- [x] T1.6 `[BEHAVIOUR]` Remove `NET_FLAG_BYPASS_SAFETY` from the Brain firmware (the PC never sends it).
- [x] T1.7 `[BEHAVIOUR]` PC HTTP API (`pc-controller/UdpAndWebServer.cpp`) binds `INADDR_ANY` and sends `Access-Control-Allow-Origin: *`. Default to `127.0.0.1`; add a `--lan` command-line flag to bind all interfaces; remove the wildcard CORS header. Update `pc-controller/README.md` (the Python vision client uses localhost, so it keeps working).
- [x] T1.8 `[ASK]` `[BEHAVIOUR]` Command watchdog: Brain uses 900 ms (`REMOTE_WATCHDOG_MS`), Motion uses 350 ms. Ask the human how often the PC sends DRIVE packets, then set the Brain value to about 3x that period (likely 250–300 ms) as a named constant.
- [x] T1.9 `[BEHAVIOUR]` Serial-console arm commands in `handleSerialCommands()` must go through the same path as UDP arm commands (`startArmHook`) so `MODE_ARM_ACTION` is set consistently.
- [x] T1.10 `[BEHAVIOUR]` Camera firmware: when Wi-Fi or camera init fails, `setup()` returns and the board idles forever. Retry with back-off and call `ESP.restart()` after a limit.
- [x] T1.11 `[BEHAVIOUR]` `ScanReceiver` (`lib/LIDAR-C1`) can stay misaligned after a dropped LiDAR UART byte, because a shifted 5-byte window can still pass the flag/check-bit test and the receiver only shifts on invalid samples (found in T3.5, `test/test_lidar_protocol`). After an alignment loss, do not accept a sample at once: require several consecutive plausible samples (angles rising and in 0–360) before emitting again. A clean stream must behave as before. Update the native test so the dropped-byte case passes.

## Phase 2 — Remove dead and duplicate material

- [x] T2.1 Delete `lib/Ultrasonic/` (not included anywhere; replaced by `AsyncUltrasonic`). Delete `lib/README` (PlatformIO template text).
- [x] T2.2 `[BEHAVIOUR]` `MecanumKinematics` is included by `WheelControl.h` but never used; `WheelControl.h` re-implements the same kinematics (and `MAX_RPM` differs: 120 vs 110; keep 110, the value currently used). Reduce `lib/MecanumKinematics` to the pure kinematics + normalisation function, make `SmartWheelController` call it, and remove the unused maneuver API. Update `DRIVETRAIN_GUIDE.md` to describe what the code actually does.
- [x] T2.3 Remove `.DS_Store` from git (`git rm --cached`) and add it to the root `.gitignore`. Clean the root `.gitignore` (stale `ESP32_Brain/.pio/`, `Arduino_Motor/.pio/`, unused `include/secrets.h`, duplicate `compile_commands.json`).
- [x] T2.4 `[BEHAVIOUR]` Fix PC compiler warnings: unused `xorChecksum`, `ensureWinsock`, `openBrowser` (make `--no-browser` actually work).
- [x] T2.5 Rename `lib/LIDAR-C1/LIdarSectors.cpp` to `LidarSectors.cpp` (`git mv`).
- [x] T2.6 `[ASK]` STL files: ask the human whether `ULTRASONIC SENSOR MOUNT (1).stl` and `US Mount.stl` are both needed, then rename to kebab-case names without spaces and update `hardware/CAD/STL/README.md`.
- [x] T2.7 Strip outputs from `python_vision/training/*.ipynb` (do not change cells).
- [x] T2.8 `[ASK]` `python_vision/best.pt` (5.5 MB) is committed although README says it is not. Ask the human: keep it in git, move it to Git LFS, or publish it as a GitHub Release asset. Make README match the decision.

## Phase 3 — Structure inside the existing folders

- [x] T3.1 Single source of truth for the UDP protocol: move `NetCommandPacket`, `NetTelemetryPacket`, scan chunk structs, flags and the XOR checksum into a host-compilable header in `lib/RobotProtocol/` (no `Arduino.h` in that header). Make `src/ESP32_Brain/FastUdpLink.h` and `pc-controller/UdpAndWebServer.h` use it (add the include path in `pc-controller/CMakeLists.txt`, like `LIDAR-C1`). Add `static_assert` sizes. Also replace the `vx`/`vy` overloading for arm distance/height with named fields only if the human agrees `[ASK]`.
- [x] T3.2 Add a protocol version byte to the UART packets in `lib/RobotProtocol/RobotProtocol.h` (both boards in the same commit) `[BEHAVIOUR]`.
- [x] T3.3 Move shared robot constants (chassis 250x200 mm, arm reach 10–21 cm, camera-to-sensor offset 12.5 cm, safety distances 220/180/190/580 mm, max RPM) into one named-constant header in `lib/` used by firmware and PC. Behaviour must not change.
- [x] T3.4 Split header-only implementations (one commit per sub-task), then simplify the `lib_ignore` lists in `platformio.ini`:
  - [x] T3.4a Split `WheelControl.h` into `.h` + `.cpp` in the same folder.
  - [x] T3.4b Split `FastUdpLink.h` into `.h` + `.cpp` in the same folder.
  - [x] T3.4c Move `AsyncUltrasonic.*` into a new `lib/AsyncUltrasonic/`.
  - [x] T3.4d Move safety logic from `lib/LIDAR-C1/ObstacleAvoidance.h` into a new `lib/Safety/` (update PC include paths).
- [x] T3.5 Add a `[env:native]` to `platformio.ini` and `test/` with unit tests for: `median3`, `LidarC1Protocol` parsers, `LidarSectorAccumulator`, `evaluateDirectionalSafety`, `PacketParser`/`DualPacketParser`. Register the two PC tests with CTest (`enable_testing()` + `add_test`).
- [x] T3.6 Pin versions: `platform = espressif32@<current>`, the RP2350 platform git URL with `#<commit>`, and exact versions in `python_vision/requirements.txt`. Use the versions that currently build.
- [x] T3.7a `[BEHAVIOUR]` Remove the hard-coded camera IP from `python_vision/yolo_camera.py`: the camera URL comes from `--camera-url` or the `ROBOT_CAMERA_URL` environment variable.
- [ ] T3.7 SKIPPED: the vision client cannot be run on the macOS dev machine (importing torch/ultralytics from python_vision/venv did not finish within 5 minutes, and there is no camera), so a ~600-line restructure of main() could not be checked for unchanged behaviour. Do it on the Windows PC where yolo_camera.py runs. Refactor `python_vision/yolo_camera.py`: split the ~600-line `main()` into small classes/functions (stream reader, detector, ground-plane mapping, mission client), replace broad `except Exception`, use `logging`. CLI arguments and behaviour unchanged.
- [x] T3.8 Move the HTTP route handling out of `main()` in `pc-controller/main.cpp` into its own function/file. Behaviour unchanged.
- [x] T3.9 Non-Windows builds of `pc-controller`: networking is silently compiled out. Keep the Windows code as is; no POSIX implementation and no `#error`. On non-Windows the program must still build and run `--glass-test`/`--headless-test`, and print at start-up: "UDP/HTTP networking is only supported on Windows". README states that the target platform is Windows.

- [ ] T3.10 SKIPPED: findings on macOS (Apple clang 21, arm64): `-ffp-contract=off` does not change the headless output; making the order total (`std::sort` in `FastSlam2D::processScan` tie-broken by distance, and the A* `Node::operator<` in `CoreSlamNav.cpp` tie-broken by g then idx, since `std::priority_queue` pop order for equal f differs between libc++, libstdc++ and MSVC) changes the macOS result (80.3 % coverage, 3 papers) but it still fails, so the remaining difference is most likely libm (sin/cos/atan2). Those tie-breaks would also change the Linux/Windows result, which could not be checked here, so nothing was committed. Next step needs a Linux or Windows run: apply both tie-breaks, re-tune if needed so the test passes on Windows, then compare macOS. Make `--headless-test` platform-independent (tie-break or `std::stable_sort` for the `std::sort` in `CoreSlamNav.cpp`, and `-ffp-contract=off` if needed).

## Phase 4 — Presentation

- [x] T4.1 Add `.clang-format` (4-space indent, Allman braces, 120 columns — matches the Brain code) and `.editorconfig`; format all C/C++ under `src/`, `lib/`, `pc-controller/` in ONE separate commit with no other changes.
- [x] T4.2 Rewrite marketing-style comments ("rock-solid", "NEVER", exclamation marks) into plain technical comments. Comments only.
- [x] T4.3 Replace bare integer codes with `enum class`: `armStatus` (0–3), `armAction` (1–7), and turn `startArmHook`'s `if/else` chain into a `switch`.
- [x] T4.4 README: fix every mismatch — `best.pt` statement, credentials statement, "SLAM Completed" vs "Future Improvements", Windows PC vs MacBook, three (not two) microcontrollers, folder tree (`Flowcharts/`, `pc-controller/`, `DRIVETRAIN_GUIDE.md`), PC build steps, embed `Flowcharts/system_architecture.drawio.svg`. `[ASK]` contributor names and licence.
- [x] T4.5 `[ASK]` Add a wiring/pin table and power diagram section (the human provides the facts; you format them).
- [x] T4.6 Add a short `CONTRIBUTING.md` (no `LICENSE` file, by decision of the human) (branch naming, commit format, build/test commands).
- [x] T4.7 Add `.github/workflows/ci.yml`: build the three PlatformIO envs, run `pio test -e native`, build `pc-controller` on `windows-latest` and run its tests.

## Baseline

Recorded 2026-12-07 on commit 68aacd4, macOS development machine (not the Windows target), clean builds.

Toolchain: PlatformIO Core 6.2.0, espressif32 8.0.0, raspberrypi platform 1.20.0+sha.5d4561a (maxgerhardt git), CMake 4.5.1, Apple clang 21.0.0, Python 3.13.7.

| Target | Command | Result | Warnings |
|---|---|---|---|
| Brain | `pio run -e esp32s3_brain` | SUCCESS (RAM 16.8 %, Flash 73.4 %) | 0 |
| Motion | `pio run -e motion2350_pro` | SUCCESS (RAM 2.9 %, Flash 1.7 %) | 0 |
| Camera | `pio run -e esp32s3_camera` | SUCCESS (RAM 17.2 %, Flash 15.6 %) | 0 |
| PC | `cmake -S pc-controller -B pc-controller/build && cmake --build pc-controller/build` | SUCCESS | 13 (all `-Wunused-*`: `openBrowser`, `xorChecksum`, `ensureWinsock`, 10 unused private fields used only by the `_WIN32` code paths) |
| PC test | `robot_cleaner_pc --glass-test` | PASS (exit 0) | — |
| PC test | `robot_cleaner_pc --headless-test` | **FAIL (exit 1)**, deterministic over 3 runs: `Timed out at stage=RETURNING_TO_BASE coverage=86.1987% collected=3` (pass needs MISSION_COMPLETE and >= 4 papers) | — |
| Python | `python3 -m py_compile python_vision/yolo_camera.py` | OK | — |

The firmware warning count is from the PlatformIO default flags (no `-Wall`).

Note on `--headless-test`: according to the human, the unchanged code passes on Linux/GCC (100 % coverage, 4 papers). The macOS failure is most likely a platform difference (non-stable `std::sort` near `CoreSlamNav.cpp:573`, FMA contraction on Apple clang arm64). An ASan/UBSan build and an `-O0` build on macOS give the same output, so undefined behaviour is unlikely. Rule 5 on this Mac until T3.10 is done:
- `--glass-test` must always pass.
- `--headless-test` output is compared with the baseline Mac output above. Tasks not expected to change behaviour must keep it identical.
- A task that intentionally changes code used by the PC may change it; the before/after difference is recorded and work continues.
The final check is done by the human on Windows.

## Answers (2026-12-07)

Answers from the human to the `[ASK]` questions and the risk review, recorded verbatim (Turkish).

### Genel

Sistemin tamamı Windows PC üzerinde çalışıyor: Mission Control, SLAM ve görüntü işleme (yolo_camera.py). Mac hedef platform değil. Mevcut mimariyi ve davranışı Windows'a göre koru. Ben şu an Mac'te çalışıyorum, ama bu sadece geliştirme ortamı.

### Gerçek pin bağlantıları (fiziksel kablolama, doğrulanmış)

- UART1 115200: ESP32 GPIO43 (TX) -> Motion GP17 (RX); ESP32 GPIO44 (RX) <- Motion GP16 (TX); ortak GND.
- ESP32 Brain ultrasonik: Front TRIG=9 ECHO=6; Left TRIG=4 ECHO=5; Right TRIG=8 ECHO=10. Buzzer GPIO11. LiDAR UART GPIO15/16 (koddaki mevcut RX/TX ataması doğru, değiştirme). USB-CDC GPIO19/20.
- Motion 2350 motorlar {ileri, geri}: M1 FL GP14,GP15; M2 FR GP13,GP12; M3 RL GP10,GP11; M4 RR GP8,GP9. Buzzer GP22.
- Motion 2350 enkoderler {A, B}: M1 FL GP28,GP29; M2 FR GP6,GP7; M3 RL GP18,GP19; M4 RR GP26,GP27 (işaret ters).
- Servolar: GP0 J1_S1 taban sol (SER0049); GP1 J1_S2 taban sağ (SER0049, 180-açı ters); GP2 J2 dirsek (SER0049); GP3 J3 bilek (MG90S); GP4 J4 gripper (MG90S).

### T1.2 pinler [BEHAVIOUR]

1-3. Yukarıdaki tablo esas. Koddaki tek fark: lib/MotorPID/MotorPID.cpp içinde M1 enkoderi GP4/GP5 tanımlı, gerçekte GP28/GP29. Bunu düzelt; GP4 gripper'da kalsın. Diğer pin numaralarını değiştirme. Motion 2350'nin tüm pinlerini MotionPins.h içinde topla, static_assert ile çakışma kontrolü ekle (artık çakışma yok, assert aktif olsun). GP29 kart üzerinde VIN ölçüm devresine bağlı; M1 B fazı güvenilir okunmayabilir. Bunu MotionPins.h'de yorum olarak ve README "Known issues" bölümünde belirt. Commit mesajına "Motion 2350 yeniden flaşlanmalı, gripper ve M1 enkoderi robotta test edilmeli" notu ekle.

### T1.4 enkoder yönleri

4. Gerçek işaretler {1,1,1,-1} (M4 ters), ama M1 yanlış pinden okunduğu için robotta henüz doğrulanmadı. Otomatik çevirmeyi şimdilik KALDIRMA. Motion 2350'nin USB konsoluna "encraw" teşhis komutu ekle: her motoru sırayla kısa süre ileri çalıştırsın, ham enkoder sayımını yazdırsın. Robotta ölçünce otomatik çevirmeyi kaldırma kararını vereceğim. T1.4'ün kalanını açık bırak.
5. Mevcut eşiği (4 tick) koru.

### T1.5

6. 60, vx/vy/omega ile aynı birim (0-255 komut değeri). Adı LIDAR_STALE_SPEED_CAP olsun.
7. Mevcut 650 ms eşiğini kullan, adlandırılmış sabit yap.

### T1.8

8. 250 ms (40 Hz'de yaklaşık 10 kayıp paket, Motion'ın 350 ms'sinin altında).

### T2.6

9. İki ultrasonik STL dosyası da kalsın. Sadece adlarını boşluksuz kebab-case yap (örn. ultrasonic-sensor-mount.stl ve us-mount.stl) ve hardware/CAD/STL/README.md'yi güncelle.

### T2.8

10. (c) GitHub Release asset. Dosyayı git'ten kaldır, README'ye indirme adımını yaz (link için yer tutucu bırak, release'i ben oluşturacağım).

### T3.1

11. Evet, armDistanceMm ve armHeightMm alanlarını kullan, firmware ve PC aynı commit'te.

### T3.9

12. POSIX implementasyonu YAZMA, Windows kodu olduğu gibi kalsın. #error da EKLEME. Windows dışında program derlensin ve testler (--glass-test, --headless-test) çalışsın, ama başlangıçta açık bir uyarı versin: "UDP/HTTP networking is only supported on Windows". README'de hedef platformun Windows olduğunu yaz.

### T4.4 / T4.6

13. Katkıda bulunanlar bölümüne isim ekleme; mevcut README'deki "Contributors" bölümünü olduğu gibi bırak.
14. LICENSE dosyası EKLEME. T4.6'da sadece CONTRIBUTING.md'yi yap, lisans kısmını atla.
15. Mission Control, SLAM ve görüntü işleme aynı Windows PC'de çalışıyor. python_vision/README.md içindeki "MacBook / Apple MPS" ifadelerini Windows'a göre düzelt (CUDA varsa CUDA, yoksa CPU; select_device mantığı nasılsa öyle anlat).
16. SLAM gerçek robotta çalışıyor ve tamamlandı. README'de "Completed" kalsın; "Future Improvements" içindeki "Complete Windows PC and SLAM integration" maddesini kaldır.

### T4.5

17. Kablo tablosu olarak yukarıdaki pin listesini kullan (README'de veya hardware/ altında bir wiring bölümü). Güç bölümünü (batarya, LM2596, besleme dağılımı) boş şablon olarak bırak, sonra dolduracağım.

### Riskli noktalar

1. Katılıyorum: CI'da RobotSecrets.example.h dosyası RobotSecrets.h olarak kopyalansın.
2. T3.9 cevabıyla çözüldü.
3. T1.3'te düzeltme + minimal native test ekle, T3.5 bunu genişletsin.
4. T1.9, T1.10, T2.4 ve T2.2'yi [BEHAVIOUR] olarak işaretle. MAX_RPM için şu an çalışan 110 değerini koru.
5. Katılıyorum. Protokol değiştiren her commit mesajında "iki kart birlikte flaşlanmalı" notu olsun.
6. T3.4a-d ayrı commit'ler olabilir.
7. Katılıyorum, büyürse dur ve rapor et.
8. Katılıyorum, iki adımlı git mv.
9. Dashboard, SLAM ve Python istemcisi aynı Windows PC'de; varsayılan 127.0.0.1 doğru. --lan bayrağını yine de ekle, varsayılan kapalı olsun.
10. Evet. Kamera URL'si --camera-url argümanından veya ROBOT_CAMERA_URL ortam değişkeninden gelsin, koddaki IP'yi kaldır.
11. CLAUDE.md değişikliğini ayrı bir "docs:" commit'i olarak sen yap.

### Decisions taken during planning (approved with the Phase 0/1 plan)

- T1.4 `encraw`: open-loop PWM 80/255, 600 ms per motor, 300 ms pause, wheels off the ground.
- T1.5: the anti-deadlock corner-escape nudge is disabled while LiDAR is stale.
- T1.9: UDP arm action 2 (drop) also uses the height in `vy` when it is > 0, so serial `drop <dist> <height>` keeps working through `startArmHook`.

## Phase summaries

### Phase 1 (tag `phase-1-done`)

Done: T1.1, T1.2, T1.3, T1.5, T1.6, T1.7, T1.8, T1.9, T1.10. Partial: T1.4 (`encraw` added; auto-flip removal left open on purpose until measured on the robot).

Builds and tests at the end of the phase (macOS dev machine): Brain, Motion and Camera build with 0 warnings; pc-controller builds; `--glass-test` passes; `--headless-test` output is identical to the baseline (still the known macOS failure, see Baseline); `pio test -e native` 3/3 pass; `py_compile` OK. The `_WIN32` HTTP code changed in T1.7 was not compiled (no Windows toolchain here).

To verify on the robot / Windows:
- Create `lib/RobotSecrets/RobotSecrets.h` with the real credentials before flashing Brain and Camera (rotate the old password first).
- Flash Motion: gripper works on GP4; M1 encoder counts on GP28/GP29; run `encraw` with the wheels off the ground and report the four lines.
- Flash Brain: unplug the LiDAR while driving; back and spin are blocked, speed is capped, dashboard shows "LiDAR stale".
- 250 ms drive watchdog: no false stops over Wi-Fi during a normal mission.
- Serial arm commands (`pick 18`, `drop 16 5`, `park`, `open`, `close`, `off`, `stop`) on the Brain console.
- Camera: boot with the hotspot off; the board restarts after the retries and streams once the hotspot is on.
- Windows: pc-controller builds; dashboard at http://127.0.0.1:8080 works; `--lan` makes it reachable from another host.

### Phase 2 (tag `phase-2-done`)

Done: T2.1–T2.8. Deviations: T2.3 keeps `include/secrets.h` in `.gitignore` because a local untracked file with that name exists; T2.6 renames only the two ultrasonic STL files (the other STL names still contain spaces).

Builds and tests at the end of the phase: Brain, Motion, Camera 0 warnings; pc-controller clean build 0 warnings (was 13); `--glass-test` passes; `--headless-test` identical to the baseline; `pio test -e native` 3/3; `py_compile` OK. T2.2 kinematics checked bit-identical to the old inline code on 2 million random inputs.

To verify on the robot / Windows:
- Drive in all modes once (open loop, ESP PID, driver PID) after flashing the Brain; T2.2 should not change anything.
- Windows: pc-controller builds without warnings; `--no-browser` suppresses the browser.
- Publish the `best.pt` GitHub Release and replace `<RELEASE_URL>` in `README.md` and `python_vision/README.md`.

### Phase 3 (tag `phase-3-done`)

Done: T3.1, T3.2, T3.3, T3.4 (a–d and the `lib_ignore` clean-up), T3.5, T3.6, T3.7a, T3.8, T3.9. Skipped: T3.7 (vision client cannot run here), T3.10 (needs a Linux/Windows run; findings recorded in the task).

Builds and tests at the end of the phase: Brain, Motion, Camera build with 0 warnings on the pinned platforms (espressif32 8.0.0, RP2350 platform 5d4561a); pc-controller 0 warnings; `--glass-test` passes; `--headless-test` identical to the baseline (plus the non-Windows warning line); `pio test -e native` 28/28 in 5 suites; `py_compile` OK. `ctest` runs both PC self-tests (headless fails on macOS as in the baseline).

Found while writing tests, not fixed: `ScanReceiver` can stay misaligned after a dropped LiDAR UART byte (see `test/test_lidar_protocol`).

To verify on the robot / Windows:
- Flash Brain and Motion together (T3.2 UART version byte); a mismatched pair does not drive.
- Arm pick and drop from the PC mission (T3.1 named arm fields, same bytes on the wire).
- Windows: pc-controller builds with the new include paths; `ctest -C Release` (or the config used) runs both self-tests and both pass; dashboard and REST routes work (T3.8 moved them).
- Windows: `pip install -r python_vision/requirements.txt` (CUDA wheels if used) and run `yolo_camera.py --camera-url ...`.

### Phase 4 (tag `phase-4-done`)

Done: T4.1 (config commit plus one formatting-only commit), T4.2, T4.3, T4.4, T4.5 (power section left as an empty template on purpose), T4.6, T4.7.

Builds and tests at the end of the phase: Brain, Motion, Camera build with 0 warnings; pc-controller 0 warnings; `--glass-test` passes; `--headless-test` identical to the baseline; `pio test -e native` 28/28; `py_compile` OK. T4.1 and T4.2 were checked as code-neutral (headless output identical; for T4.2 the comment-stripped preprocessor output of every changed file is identical). T4.3 keeps the packet fields `uint8_t`, so the wire format is unchanged. The CI workflow (T4.7) has not run yet because nothing was pushed.

To verify on the robot / Windows:
- First CI run on GitHub after the push: all four jobs, especially `--headless-test` on `windows-latest`.
- Arm actions from the dashboard and from the Brain serial console (pick, drop, park, open, close, ready, off, stop) after T4.3; Brain must be reflashed, Motion does not need to be.
- Fill in the README power section and add the power diagram.
