# AI Vision System – YOLO11n

## Overview

This module provides real-time object detection for the Multi-Functional Robot Car project.

It uses an ESP32-S3 AI Camera to capture live video and streams the frames to the Windows PC that also runs Mission Control and SLAM, where a custom-trained YOLO11n model detects crumpled paper balls.

The vision system is designed to help the robot locate objects that can be collected by its robotic arm.

## System Architecture

**ESP32-S3 AI Camera → Wi-Fi MJPEG Stream → Windows PC → YOLO11n → Object Detection**

- **Camera:** ESP32-S3 AI Camera v1.1 (OV3660)
- **Communication:** HTTP MJPEG stream over Wi-Fi
- **AI Processing:** Windows PC (same machine as Mission Control)
- **Inference Framework:** PyTorch + Ultralytics
- **Acceleration:** CUDA when an NVIDIA GPU with a CUDA-enabled PyTorch build is available, otherwise CPU
- **Object Detection:** YOLO11n

## Dataset

The model was trained using the [CrumpledPaper dataset](https://universe.roboflow.com/papersaur-fruity/crumpledpaper).

- Training images: 5,451
- Validation images: 795
- Test images: 215
- Total images: 6,461
- Classes: 1 (`crumpledPaper`)

## Model Training

The model was trained on Kaggle using a Tesla T4 GPU.

| Parameter | Value |
|---|---|
| Model | YOLO11n |
| Epochs | 50 |
| Image size | 640 × 640 |
| Batch size | 16 |
| Device | NVIDIA Tesla T4 |
| Early stopping patience | 10 |

The complete training notebook is available in the `training/` directory.

## Validation Results

| Metric | Result |
|---|---:|
| Precision | 98.3% |
| Recall | 97.8% |
| mAP50 | 98.6% |
| mAP50-95 | 77.0% |

These results are from model validation and do not necessarily represent real-world detection performance.

## Real-Time Inference

The trained `best.pt` model runs on the Windows PC. With `--device auto` (the default) `select_device()` in `yolo_camera.py` picks the first available backend in this order: CUDA (`cuda:0`), Apple MPS (only relevant on a Mac development machine), CPU. A specific device can be forced with `--device`, e.g. `--device cpu`.

The Python application:
1. Connects to the ESP32 camera stream.
2. Receives and decodes JPEG frames.
3. Processes the latest available frame using YOLO.
4. Detects crumpled paper balls.
5. Displays bounding boxes, confidence scores, and FPS.

Observed performance during early testing on a MacBook Air M4 (MPS), before the move to the Windows PC:
- Camera FPS: 25+
- YOLO FPS: 25+

Performance on the Windows PC has not been measured yet and depends on the GPU (or CPU), network conditions and scene complexity.

## Project Structure

```text
python_vision/
├── training/
│   └── yolo11n-crumpled-paper-training.ipynb
├── yolo_camera.py
├── robot_constants.py      (mirror of lib/RobotConstants/RobotConstants.h)
├── capture_clock.py        (camera capture timestamps)
├── calibration_region.py   (convex hull of the calibration points)
├── test_*.py               (unittests: python3 -m unittest discover -s python_vision -p "test_*.py")
├── camera_calibration.json (floor-point calibration)
├── camera_calibration_ball.json (ball-centre calibration, created by --calibrate-ball)
├── best.pt            (downloaded, not in git)
├── requirements.txt
└── README.md
```

## Setup

Create and activate a Python virtual environment (PowerShell on the Windows PC):

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
```

Install dependencies:

```powershell
pip install -r requirements.txt
```

The `torch` wheel installed from PyPI on Windows is CPU-only. For CUDA, first install the CUDA build of `torch` and `torchvision` (same versions as in `requirements.txt`) using the command from the PyTorch installation selector, then run the line above.

Download the trained model `best.pt` (about 5.5 MB) from the GitHub Release and place it in the `python_vision/` directory:

- Release: `<RELEASE_URL>` (placeholder; the link is added when the release is published)

`best.pt` is listed in `python_vision/.gitignore` and is not stored in the repository.

Make sure the ESP32 camera firmware is running. Its IP address is printed on the camera's serial console after it joins Wi-Fi. Give the stream URL either as an argument or as an environment variable (PowerShell shown; the camera IP is an example placeholder):

```powershell
python yolo_camera.py --camera-url http://<camera-ip>/stream
# or
$env:ROBOT_CAMERA_URL = "http://<camera-ip>/stream"
```

`--url` is accepted as an alias of `--camera-url`.

Run real-time detection:

```powershell
python yolo_camera.py
```

Press `Q` to close the detection window.

## Camera Calibration

`yolo_camera.py` maps the bottom-centre pixel of each detected box to a floor position in cm from the front ultrasonic sensor (x forward, y right) with a homography plus an optional second-order correction. Two calibration files can exist; the ball calibration is used when present (an explicit `--calib-file` always wins):

| File | Created by | What a point is |
|---|---|---|
| `camera_calibration_ball.json` | `--calibrate-ball` | median detected box bottom-centre of a real paper ball, 15 frames |
| `camera_calibration.json` | `--calibrate` | a clicked floor pixel (or SPACE: median of recent detections) |

Detections outside the convex hull of the calibration points are posted with `"in_calibrated_region": false`; Mission Control uses them only for the map, never for visual alignment. Calibrate out to 45 cm forward and ±25 cm sideways so the whole alignment range is covered.

### Ball-centre calibration (recommended)

A detected box's bottom edge is not where a crumpled ball touches the floor, and the gap changes with distance and angle. Calibrating on real balls removes that bias.

1. Mark the targets on the floor. Measure from the face of the front ultrasonic sensor: x forward, y to the right (negative y is left). The tool lists the targets in order, from 10 cm up to (45, ±25) cm.
2. Start the tool: `python yolo_camera.py --calibrate-ball`.
3. Place a typical paper ball with its centre over the target shown at the top of the window. Keep everything else out of view.
4. Press `SPACE`. The tool collects 15 detections and records their median. If the ball is not detected within 5 s, it asks you to retry.
5. Repeat for each target. `S` skips a target that is out of view, `Z` removes the last point, `A` adds a custom target.
6. Press `ENTER` to fit and save (at least 8 points). The fit error and the leave-one-out error are printed; a leave-one-out error above about 1.5 cm usually means a misplaced ball.

The result is saved as `camera_calibration_ball.json` and used from the next start.

### Floor-point calibration

`python yolo_camera.py --calibrate` (or `C` in the running tool, `E` to extend the existing calibration): click the floor at each target or press `SPACE` to take the median of recent detections. Saved to `camera_calibration.json`.

## Future Development

- Camera calibration
- Bounding box center calculation
- Image-to-robot coordinate transformation
- Object distance estimation
- Integration with the robot's navigation and robotic arm systems

## License and Dataset Attribution

The CrumpledPaper dataset is provided under the CC BY 4.0 license. Refer to the original dataset page for attribution requirements.