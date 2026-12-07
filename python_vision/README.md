# AI Vision System – YOLO11n

## Overview

This module provides real-time object detection for the Multi-Functional Robot Car project.

It uses an ESP32-S3 AI Camera to capture live video and streams the frames to a MacBook, where a custom-trained YOLO11n model detects crumpled paper balls.

The vision system is designed to help the robot locate objects that can be collected by its robotic arm.

## System Architecture

**ESP32-S3 AI Camera → Wi-Fi MJPEG Stream → MacBook → YOLO11n → Object Detection**

- **Camera:** ESP32-S3 AI Camera v1.1 (OV3660)
- **Communication:** HTTP MJPEG stream over Wi-Fi
- **AI Processing:** MacBook Air M4
- **Inference Framework:** PyTorch + Ultralytics
- **Acceleration:** Apple Metal Performance Shaders (MPS)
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

The trained `best.pt` model runs on the MacBook using Apple MPS acceleration.

The Python application:
1. Connects to the ESP32 camera stream.
2. Receives and decodes JPEG frames.
3. Processes the latest available frame using YOLO.
4. Detects crumpled paper balls.
5. Displays bounding boxes, confidence scores, and FPS.

Observed performance during testing:
- Camera FPS: 25+
- YOLO FPS: 25+

Performance may vary depending on network conditions and scene complexity.

## Project Structure

```text
python_vision/
├── training/
│   └── yolo11n-crumpled-paper-training.ipynb
├── yolo_camera.py
├── best.pt            (downloaded, not in git)
├── requirements.txt
└── README.md
```

## Setup

Create and activate a Python virtual environment:

```bash
python3.12 -m venv .venv_yolo312
source .venv_yolo312/bin/activate
```

Install dependencies:

```bash
pip install -r requirements.txt
```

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

```bash
python yolo_camera.py
```

Press `Q` to close the detection window.

## Future Development

- Camera calibration
- Bounding box center calculation
- Image-to-robot coordinate transformation
- Object distance estimation
- Integration with the robot's navigation and robotic arm systems

## License and Dataset Attribution

The CrumpledPaper dataset is provided under the CC BY 4.0 license. Refer to the original dataset page for attribution requirements.