
import cv2
import time
import torch
import requests
import threading
import numpy as np
from pathlib import Path
from ultralytics import YOLO

# Camera settings
CAMERA_URL = "http://172.20.10.3/stream"
MODEL_PATH = Path(__file__).resolve().parent / "best.pt"

# YOLO settings
IMG_SIZE = 320
CONFIDENCE = 0.35

# Select AI device
device = "mps" if torch.backends.mps.is_available() else "cpu"
print("AI Device:", device)

# Load trained model
model = YOLO(str(MODEL_PATH))
print("YOLO model loaded!")
print("Classes:", model.names)

# Shared variables
latest_frame = None
latest_detections = []
frame_id = 0

camera_fps = 0.0
yolo_fps = 0.0

running = True
lock = threading.Lock()


# Read JPEG frames directly from HTTP MJPEG stream
def camera_reader():
    global latest_frame, frame_id, camera_fps

    while running:
        try:
            print("Connecting to ESP32 camera...")

            response = requests.get(
                CAMERA_URL,
                stream=True,
                timeout=(5, None)
            )

            response.raise_for_status()
            print("Camera connected!")

            buffer = bytearray()
            count = 0
            start = time.time()

            for chunk in response.iter_content(chunk_size=1024):

                if not running:
                    break

                if not chunk:
                    continue

                buffer.extend(chunk)

                while True:
                    # Find JPEG start
                    start_index = buffer.find(b"\xff\xd8")

                    if start_index == -1:
                        if len(buffer) > 1024 * 1024:
                            buffer.clear()
                        break

                    # Remove data before JPEG
                    if start_index > 0:
                        del buffer[:start_index]

                    # Find JPEG end
                    end_index = buffer.find(b"\xff\xd9", 2)

                    if end_index == -1:
                        break

                    # Extract JPEG image
                    jpeg_data = bytes(buffer[:end_index + 2])
                    del buffer[:end_index + 2]

                    frame = cv2.imdecode(
                        np.frombuffer(jpeg_data, dtype=np.uint8),
                        cv2.IMREAD_COLOR
                    )

                    if frame is None:
                        continue

                    with lock:
                        latest_frame = frame
                        frame_id += 1

                    count += 1

                    elapsed = time.time() - start

                    if elapsed >= 1:
                        camera_fps = count / elapsed
                        count = 0
                        start = time.time()

            response.close()

        except Exception as error:
            print("Camera connection error:", error)
            print("Reconnecting in 2 seconds...")
            time.sleep(2)


# Process newest available frame with YOLO
def yolo_worker():
    global latest_detections, yolo_fps

    last_id = -1
    count = 0
    start = time.time()

    while running:

        with lock:
            if latest_frame is None or frame_id == last_id:
                frame = None
            else:
                frame = latest_frame.copy()
                last_id = frame_id

        if frame is None:
            time.sleep(0.001)
            continue

        try:
            results = model.predict(
                frame,
                device=device,
                imgsz=IMG_SIZE,
                conf=CONFIDENCE,
                verbose=False
            )

            detections = []

            for box in results[0].boxes:
                x1, y1, x2, y2 = map(
                    int, box.xyxy[0].tolist()
                )

                cls = int(box.cls[0])
                conf = float(box.conf[0])

                label = f"{model.names[cls]} {conf:.2f}"

                detections.append(
                    (x1, y1, x2, y2, label)
                )

            with lock:
                latest_detections = detections

            count += 1
            elapsed = time.time() - start

            if elapsed >= 1:
                yolo_fps = count / elapsed
                count = 0
                start = time.time()

        except Exception as error:
            print("YOLO error:", error)
            time.sleep(1)


# Start background threads
threading.Thread(
    target=camera_reader,
    daemon=True
).start()

threading.Thread(
    target=yolo_worker,
    daemon=True
).start()

print("Real-time YOLO started!")
print("Press Q to quit.")

# Display window
while True:

    with lock:
        frame = (
            latest_frame.copy()
            if latest_frame is not None
            else None
        )

        detections = latest_detections.copy()

    if frame is None:
        blank = np.zeros((480, 640, 3), dtype=np.uint8)

        cv2.putText(
            blank,
            "Waiting for camera...",
            (120, 240),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        cv2.imshow("Robot Real-Time YOLO", blank)

    else:
        # Draw detection boxes
        for x1, y1, x2, y2, label in detections:

            cv2.rectangle(
                frame,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2
            )

            cv2.putText(
                frame,
                label,
                (x1, max(y1 - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2
            )

        # Display FPS
        cv2.putText(
            frame,
            f"Camera FPS: {camera_fps:.1f}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

        cv2.putText(
            frame,
            f"YOLO FPS: {yolo_fps:.1f}",
            (10, 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

        cv2.imshow("Robot Real-Time YOLO", frame)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

# Stop program
running = False
cv2.destroyAllWindows()

print("YOLO stopped!")
