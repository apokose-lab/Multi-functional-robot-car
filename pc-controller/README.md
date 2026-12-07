# PC Mission Control — Real-Time 2D SLAM, Ultrasonic+LiDAR Sensor Fusion & Navigator

Windows C++17 offboard Mission Control server for the Multi-Functional Robot Car. The PC runs 2D FastSLAM, fuses RPLIDAR C1 scans with the 3x HC-SR04 ultrasonic array, plans collision-free Any-Angle Theta\* paths with holonomic Mecanum control, and serves the live web dashboard + REST API on `http://127.0.0.1:8080`.

## Target Platform

The target platform is **Windows** (Winsock2 UDP/HTTP). On other platforms the program still builds and the self-tests (`--glass-test`, `--headless-test`) run, but networking is compiled out: at start-up it prints `UDP/HTTP networking is only supported on Windows` and cannot connect to the robot or serve the dashboard.

## Layout

- **Main loop & REST API:** `main.cpp`
- **2D SLAM & Holonomic Navigator:** `CoreSlamNav.h`, `CoreSlamNav.cpp`
- **Autonomous Room Sweep & Virtual Simulator:** `RoomMissionAndSim.h`, `RoomMissionAndSim.cpp`
- **UDP Telemetry/Control & Multi-Threaded HTTP Server:** `UdpAndWebServer.h`, `UdpAndWebServer.cpp`
- **Embedded Web Dashboard UI:** `DashboardHtml.h`
- **Automated Regression Suite:** `GlassPassageTest.cpp` (`--glass-test`), headless full-room sweep (`--headless-test`)
- **Quick Launcher:** `START_MISSION_CONTROL.bat`

## Building from Source (Repository Root)

```powershell
cmake -S pc-controller -B pc-controller/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build pc-controller/build
```

### Automated Verification

```powershell
# Glass/low-obstacle persistence, dynamic person clearing, and phantom spike rejection (16/16 checks):
.\pc-controller\build\robot_cleaner_pc.exe --glass-test

# Full autonomous room sweep, rear-wall escape, low-obstacle avoidance, and 4-paper pickup:
.\pc-controller\build\robot_cleaner_pc.exe --headless-test
```

## Teammate Integration: Top Camera & 4-DOF Robotic Arm REST API

Mission Control exposes a thread-safe local HTTP JSON API on **`http://127.0.0.1:8080`**. By default it listens on the loopback interface only, because the dashboard, SLAM and the vision client (`python_vision/yolo_camera.py`) run on the same Windows PC.

Command-line options:

| Option | Effect |
|---|---|
| `--port <n>` | HTTP port (default 8080) |
| `--lan` | Bind the HTTP API to all interfaces so other hosts on the network can reach it. The API has no authentication; use only on a trusted network. |
| `--no-browser` | Do not open the dashboard in the browser at start-up |
| `--glass-test`, `--headless-test` | Run the built-in self-tests and exit |

The server sends no CORS headers, so web pages from other origins cannot call the API from a browser.

### 1. Top Camera Module — Reporting Detected Paper Balls
Send `POST http://127.0.0.1:8080/api/vision/paper` whenever the camera detects a crumpled paper ball on the floor:

**Option A — Robot-Relative Coordinates (Recommended for onboard camera):**
```python
import requests

requests.post("http://127.0.0.1:8080/api/vision/paper", json={
    "forward_mm": 520.0,
    "left_mm": -65.0,
    "confidence": 0.92
})
```

**Option B — Global Map Coordinates (mm):**
```json
{"map_x_mm": 1350.0, "map_y_mm": 240.0, "confidence": 0.95}
```

### 2. 4-DOF Robotic Arm Module — Pickup & Unload Handshake
While testing without the physical arm, leave **"Auto-simulate arm pickup/unload"** checked in the right sidebar. Once the real arm controller is connected, uncheck that box and poll:

1. **Poll Current Arm Command** (`GET http://127.0.0.1:8080/api/arm/task`):
```json
{
  "task_id": 3,
  "action": "PICK_UP",
  "paper_id": 1,
  "target_forward_mm": 228.5,
  "target_left_mm": -3.2
}
```
   - `action`: `"NONE"` (keep arm parked for driving), `"PICK_UP"` (robot stopped in front of paper), or `"UNLOAD"` (robot arrived at Home Base `(0, 0)`).

2. **Report Arm Completion** (`POST http://127.0.0.1:8080/api/arm/result`):
```json
{
  "task_id": 3,
  "success": true
}
```
