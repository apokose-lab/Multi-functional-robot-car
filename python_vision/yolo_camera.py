import argparse
from collections import deque
import json
import math
import os
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import requests
import torch
from ultralytics import YOLO

import robot_constants
from calibration_region import convex_hull, hull_contains, nearest_calibrated_index
from capture_clock import clock_offset_ms, last_frame_timestamp_ms, status_url_for

CAMERA_URL_ENV = "ROBOT_CAMERA_URL"  # e.g. http://<camera-ip>/stream
DEFAULT_MISSION_URL = "http://127.0.0.1:8080/api/vision/paper"
MODEL_PATH = Path(__file__).resolve().parent / "best.pt"
CALIB_FILE_PATH = Path(__file__).resolve().parent / "camera_calibration.json"
# Ball-centre calibration (--calibrate-ball): fitted on detected boxes of real paper balls,
# so it includes the offset between a box's bottom edge and the ball's floor contact.
# Preferred over CALIB_FILE_PATH when present.
CALIB_BALL_FILE_PATH = Path(__file__).resolve().parent / "camera_calibration_ball.json"
BALL_CAPTURE_FRAMES = 15  # detections whose median is one ball-calibration point
BALL_CAPTURE_TIMEOUT_SEC = 5.0
DEFAULT_IMG_SIZE = 640
DEFAULT_CONFIDENCE = 0.50
MIN_CALIB_POINTS = 8

# Reference resolution and fallback ground-plane correspondences for the right-corner OV3660 camera
# in normal (unmirrored) 640x480 image coordinates:
#   Image point: ground contact (u, v) in 640x480
#   Robot point: (x_cm, y_cm) where x is forward distance from front ultrasonic sensor (cm),
#                and y is lateral offset from robot centerline (cm, y > 0 = robot RIGHT).
CALIB_REF_W = 640.0
CALIB_REF_H = 480.0
DEFAULT_CALIB_IMAGE_PTS = np.array(
    [
        [263.5, 224.0],  # (30.00,   0.00) cm
        [404.5, 264.0],  # (17.32, +10.00) cm  (r = 20 cm arc, robot right)
        [ 96.5, 261.0],  # (17.32, -10.00) cm  (r = 20 cm arc, robot left)
        [407.5, 319.0],  # (11.00,  +9.00) cm  (robot right)
        [244.5, 245.0],  # (20.00,   0.00) cm
        [156.5, 329.0],  # (10.00,   0.00) cm
    ],
    dtype=np.float64,
)
DEFAULT_CALIB_ROBOT_CM = np.array(
    [
        [30.0, 0.0],
        [math.sqrt(20.0 * 20.0 - 10.0 * 10.0), 10.0],
        [math.sqrt(20.0 * 20.0 - 10.0 * 10.0), -10.0],
        [11.0, 9.0],
        [20.0, 0.0],
        [10.0, 0.0],
    ],
    dtype=np.float64,
)

# Guided starter targets covering centerline + left + dense right side (y > 8 cm).
# Users can skip any off-screen target [S] and add unlimited custom points [A] before saving [ENTER].
INTERACTIVE_CALIB_TARGETS = [
    ("centerline 15cm (15, 0)", (15.0, 0.0)),
    ("centerline 20cm (20, 0)", (20.0, 0.0)),
    ("centerline 30cm (30, 0)", (30.0, 0.0)),
    ("r=20 arc, 10cm RIGHT (17.3, +10)", (math.sqrt(20.0 * 20.0 - 10.0 * 10.0), 10.0)),
    ("r=20 arc, 10cm LEFT (17.3, -10)", (math.sqrt(20.0 * 20.0 - 10.0 * 10.0), -10.0)),
    ("close right (15, +10)", (15.0, 10.0)),
    ("mid right (20, +15)", (20.0, 15.0)),
    ("close-mid right (15, +15)", (15.0, 15.0)),
    ("far right (25, +15)", (25.0, 15.0)),
    ("mid left (20, -15)", (20.0, -15.0)),
    ("near centerline (10, 0)", (10.0, 0.0)),
    ("near right (12, +10)", (12.0, 10.0)),
    # Far targets so the calibrated region (convex hull of the points) covers the
    # whole visual-alignment range (x <= 45 cm, |y| <= 28 cm in Mission Control).
    ("centerline 35cm (35, 0)", (35.0, 0.0)),
    ("centerline 40cm (40, 0)", (40.0, 0.0)),
    ("centerline 45cm (45, 0)", (45.0, 0.0)),
    ("far right (35, +20)", (35.0, 20.0)),
    ("far left (35, -20)", (35.0, -20.0)),
    ("far right (45, +25)", (45.0, 25.0)),
    ("far left (45, -25)", (45.0, -25.0)),
]

# Backward-compatible aliases
CALIB_IMAGE_PTS = DEFAULT_CALIB_IMAGE_PTS
CALIB_ROBOT_CM = DEFAULT_CALIB_ROBOT_CM


def _poly2_features(xh: np.ndarray, yh: np.ndarray, mean_xy: np.ndarray, std_xy: np.ndarray) -> np.ndarray:
    nx = (xh - mean_xy[0]) / std_xy[0]
    ny = (yh - mean_xy[1]) / std_xy[1]
    return np.column_stack([np.ones_like(nx), nx, ny, nx * nx, nx * ny, ny * ny])


def _fit_ridge_poly2(
    homog_xy: np.ndarray, target_xy: np.ndarray, lam: float
):
    mean_xy = homog_xy.mean(axis=0)
    std_xy = np.maximum(homog_xy.std(axis=0), 1.0)
    phi = _poly2_features(homog_xy[:, 0], homog_xy[:, 1], mean_xy, std_xy)
    res = target_xy - homog_xy
    reg = np.diag([0.0, lam, lam, lam, lam, lam])
    a_mat = phi.T @ phi + reg
    weights = np.linalg.solve(a_mat, phi.T @ res)  # shape (6, 2)
    return weights, mean_xy, std_xy


def _apply_poly2_single(
    xh: float, yh: float, weights: np.ndarray, mean_xy: np.ndarray, std_xy: np.ndarray
):
    nx = (xh - mean_xy[0]) / std_xy[0]
    ny = (yh - mean_xy[1]) / std_xy[1]
    feat = np.array([1.0, nx, ny, nx * nx, nx * ny, ny * ny], dtype=np.float64)
    delta = feat @ weights
    # Clamp residual correction so far extrapolation outside calibrated area stays well-behaved
    dx = float(np.clip(delta[0], -6.0, 6.0))
    dy = float(np.clip(delta[1], -6.0, 6.0))
    return xh + dx, yh + dy


class GroundPlaneCalibrator:
    """Maps ground-contact pixels (u, v) to robot-frame (x_cm, y_cm).

    Uses planar homography H plus an LOO-validated ridge-regularized degree-2 residual warp
    (when >= 8 calibration points are available) to absorb wide-angle OV3660 lens distortion
    and 3D paper-ball parallax at oblique side angles (especially y > 8 cm).
    """

    def __init__(self, calib_path: Path = CALIB_FILE_PATH):
        self.calib_path = Path(calib_path)
        self.lock = threading.Lock()
        self.image_pts = DEFAULT_CALIB_IMAGE_PTS.copy()
        self.calibrated_hull = []  # set by fit()
        self.robot_cm = DEFAULT_CALIB_ROBOT_CM.copy()
        self.H = None
        self.H_inv = None
        self.poly_weights = None
        self.poly_mean = None
        self.poly_std = None
        self.model_mode = "H"
        self.last_stats = {"mean_err": 0.0, "max_err": 0.0, "loo_mean": 0.0, "mode": "H"}

        if self.calib_path.exists():
            try:
                self.load(self.calib_path)
                print(f"Loaded camera calibration from {self.calib_path}")
                return
            except Exception as err:
                print(f"Warning: failed to load {self.calib_path} ({err}); using built-in default.")

        self.fit(self.image_pts, self.robot_cm, save=False)

    @staticmethod
    def _eval_model(
        img_pts: np.ndarray,
        H: np.ndarray,
        poly_weights=None,
        poly_mean=None,
        poly_std=None,
    ) -> np.ndarray:
        homog = cv2.perspectiveTransform(img_pts.reshape(-1, 1, 2), H).reshape(-1, 2)
        if poly_weights is None:
            return homog
        phi = _poly2_features(homog[:, 0], homog[:, 1], poly_mean, poly_std)
        delta = np.clip(phi @ poly_weights, -6.0, 6.0)
        return homog + delta

    @classmethod
    def compute_model(cls, image_pts: np.ndarray, robot_cm: np.ndarray):
        img_arr = np.asarray(image_pts, dtype=np.float64)
        rob_arr = np.asarray(robot_cm, dtype=np.float64)
        n = len(img_arr)
        if n < 4 or n != len(rob_arr):
            raise ValueError("Need at least 4 matching (image, robot_cm) point pairs")

        H, _ = cv2.findHomography(img_arr, rob_arr, 0)
        if H is None:
            raise RuntimeError("Failed to compute ground-plane homography")
        H_inv = np.linalg.inv(H)

        # Evaluate pure Homography Leave-One-Out error (for n >= 5)
        loo_h_errs = []
        if n >= 5:
            for i in range(n):
                mask = np.arange(n) != i
                Hi, _ = cv2.findHomography(img_arr[mask], rob_arr[mask], 0)
                if Hi is None:
                    continue
                pi = cv2.perspectiveTransform(img_arr[i:i + 1].reshape(-1, 1, 2), Hi).reshape(2)
                loo_h_errs.append(float(np.hypot(pi[0] - rob_arr[i, 0], pi[1] - rob_arr[i, 1])))
        best_loo = float(np.mean(loo_h_errs)) if loo_h_errs else float("inf")
        best_mode = "H"
        best_poly = (None, None, None)

        # With >= 8 points, test Homography + ridge-regularized degree-2 residual via true LOO CV
        if n >= MIN_CALIB_POINTS:
            for lam in (1e-3, 1e-2, 5e-2, 2e-1, 1.0):
                loo_p_errs = []
                valid = True
                for i in range(n):
                    mask = np.arange(n) != i
                    Hi, _ = cv2.findHomography(img_arr[mask], rob_arr[mask], 0)
                    if Hi is None:
                        valid = False
                        break
                    homog_train = cv2.perspectiveTransform(img_arr[mask].reshape(-1, 1, 2), Hi).reshape(-1, 2)
                    try:
                        wi, mi, si = _fit_ridge_poly2(homog_train, rob_arr[mask], lam)
                    except np.linalg.LinAlgError:
                        valid = False
                        break
                    pi = cls._eval_model(img_arr[i:i + 1], Hi, wi, mi, si)[0]
                    loo_p_errs.append(float(np.hypot(pi[0] - rob_arr[i, 0], pi[1] - rob_arr[i, 1])))
                if valid and loo_p_errs:
                    cand_loo = float(np.mean(loo_p_errs))
                    if cand_loo < best_loo - 0.02:
                        homog_all = cv2.perspectiveTransform(img_arr.reshape(-1, 1, 2), H).reshape(-1, 2)
                        try:
                            w_all, m_all, s_all = _fit_ridge_poly2(homog_all, rob_arr, lam)
                            best_loo = cand_loo
                            best_mode = f"H+poly2(lam={lam:g})"
                            best_poly = (w_all, m_all, s_all)
                        except np.linalg.LinAlgError:
                            pass

        pred = cls._eval_model(img_arr, H, *best_poly)
        per_pt_errs = np.hypot(pred[:, 0] - rob_arr[:, 0], pred[:, 1] - rob_arr[:, 1])
        stats = {
            "mean_err": float(per_pt_errs.mean()),
            "max_err": float(per_pt_errs.max()),
            "loo_mean": best_loo if math.isfinite(best_loo) else float(per_pt_errs.mean()),
            "mode": best_mode,
            "per_pt_errs": per_pt_errs,
        }
        return H, H_inv, best_poly, stats

    def fit(self, image_pts: np.ndarray, robot_cm: np.ndarray, save: bool = True):
        img_arr = np.asarray(image_pts, dtype=np.float64)
        rob_arr = np.asarray(robot_cm, dtype=np.float64)
        H, H_inv, (pw, pm, ps), stats = self.compute_model(img_arr, rob_arr)

        with self.lock:
            self.image_pts = img_arr.copy()
            self.calibrated_hull = convex_hull(img_arr.tolist())
            self.robot_cm = rob_arr.copy()
            self.H = H
            self.H_inv = H_inv
            self.poly_weights = pw
            self.poly_mean = pm
            self.poly_std = ps
            self.model_mode = stats["mode"]
            self.last_stats = stats

        if save:
            self.save(self.calib_path)
        return stats["mean_err"], stats["max_err"], stats["loo_mean"], stats["mode"]

    def get_points_copy(self):
        with self.lock:
            return self.image_pts.copy(), self.robot_cm.copy()

    def save(self, path: Path) -> None:
        with self.lock:
            data = {
                "ref_width": CALIB_REF_W,
                "ref_height": CALIB_REF_H,
                "model_mode": self.model_mode,
                "mean_err_cm": round(self.last_stats["mean_err"], 3),
                "max_err_cm": round(self.last_stats["max_err"], 3),
                "loo_mean_cm": round(self.last_stats["loo_mean"], 3),
                "image_pts": self.image_pts.tolist(),
                "robot_cm": self.robot_cm.tolist(),
            }
        Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")

    def load(self, path: Path) -> None:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        img_pts = np.asarray(data["image_pts"], dtype=np.float64)
        rob_cm = np.asarray(data["robot_cm"], dtype=np.float64)
        mean_err, max_err, loo_mean, mode = self.fit(img_pts, rob_cm, save=False)
        print(
            f"Calibration loaded ({len(img_pts)} pts, mode={mode}): "
            f"fit mean={mean_err:.2f}cm max={max_err:.2f}cm | LOO={loo_mean:.2f}cm"
        )

    def in_calibrated_region(self, u: float, v: float, frame_w: int, frame_h: int) -> bool:
        """True when the pixel lies inside the convex hull of the calibration points."""
        u_cal = u * (CALIB_REF_W / float(frame_w))
        v_cal = v * (CALIB_REF_H / float(frame_h))
        with self.lock:
            hull = self.calibrated_hull
        return hull_contains(hull, (u_cal, v_cal))

    def pixel_to_robot_cm(self, u: float, v: float, frame_w: int, frame_h: int):
        u_cal = u * (CALIB_REF_W / float(frame_w))
        v_cal = v * (CALIB_REF_H / float(frame_h))
        with self.lock:
            H = self.H
            pw, pm, ps = self.poly_weights, self.poly_mean, self.poly_std
        denom = H[2, 0] * u_cal + H[2, 1] * v_cal + H[2, 2]
        if abs(denom) < 1e-6:
            return None
        xh = (H[0, 0] * u_cal + H[0, 1] * v_cal + H[0, 2]) / denom
        yh = (H[1, 0] * u_cal + H[1, 1] * v_cal + H[1, 2]) / denom
        if pw is not None:
            x_cm, y_cm = _apply_poly2_single(xh, yh, pw, pm, ps)
        else:
            x_cm, y_cm = float(xh), float(yh)
        r_cm = math.hypot(x_cm, y_cm)
        return float(x_cm), float(y_cm), float(r_cm)

    @staticmethod
    def _robot_cm_to_pixel_with(
        x_cm: float,
        y_cm: float,
        frame_w: int,
        frame_h: int,
        H_inv: np.ndarray,
        pw=None,
        pm=None,
        ps=None,
    ):
        xh, yh = float(x_cm), float(y_cm)
        if pw is not None:
            # 4 damped fixed-point iterations invert the small Stage-2 warp accurately
            for _ in range(4):
                wx, wy = _apply_poly2_single(xh, yh, pw, pm, ps)
                xh += 0.8 * (x_cm - wx)
                yh += 0.8 * (y_cm - wy)
        denom = H_inv[2, 0] * xh + H_inv[2, 1] * yh + H_inv[2, 2]
        if abs(denom) < 1e-6:
            return None
        u_cal = (H_inv[0, 0] * xh + H_inv[0, 1] * yh + H_inv[0, 2]) / denom
        v_cal = (H_inv[1, 0] * xh + H_inv[1, 1] * yh + H_inv[1, 2]) / denom
        u = int(round(u_cal * (float(frame_w) / CALIB_REF_W)))
        v = int(round(v_cal * (float(frame_h) / CALIB_REF_H)))
        return u, v

    def robot_cm_to_pixel(self, x_cm: float, y_cm: float, frame_w: int, frame_h: int):
        with self.lock:
            H_inv = self.H_inv
            pw, pm, ps = self.poly_weights, self.poly_mean, self.poly_std
        return self._robot_cm_to_pixel_with(x_cm, y_cm, frame_w, frame_h, H_inv, pw, pm, ps)

    def draw_guides(self, frame: np.ndarray, grab_radius_cm: float, preview_model=None) -> None:
        h, w = frame.shape[:2]
        if preview_model is not None:
            _, H_inv, (pw, pm, ps), _ = preview_model
        else:
            with self.lock:
                H_inv = self.H_inv
                pw, pm, ps = self.poly_weights, self.poly_mean, self.poly_std

        # Draw robot centerline (y = 0, x = 8..35 cm)
        cl_pts = []
        for x_cm in np.linspace(8.0, 35.0, 20):
            pt = self._robot_cm_to_pixel_with(float(x_cm), 0.0, w, h, H_inv, pw, pm, ps)
            if pt is not None:
                cl_pts.append(pt)
        if len(cl_pts) >= 2:
            cv2.polylines(frame, [np.array(cl_pts, dtype=np.int32)], False, (180, 180, 180), 1, cv2.LINE_AA)

        # Draw range arcs (10, 20, and grab_radius_cm) centered at front ultrasonic sensor
        for radius_cm, color in ((10.0, (120, 120, 220)), (20.0, (120, 180, 220)), (grab_radius_cm, (0, 220, 120))):
            arc_pts = []
            for deg in np.linspace(-65.0, 65.0, 41):
                rad = math.radians(float(deg))
                x_cm = radius_cm * math.cos(rad)
                y_cm = radius_cm * math.sin(rad)
                if x_cm < 4.0:
                    continue
                pt = self._robot_cm_to_pixel_with(x_cm, y_cm, w, h, H_inv, pw, pm, ps)
                if pt is not None and -w <= pt[0] <= 2 * w and -h <= pt[1] <= 2 * h:
                    arc_pts.append(pt)
            if len(arc_pts) >= 2:
                cv2.polylines(frame, [np.array(arc_pts, dtype=np.int32)], False, color, 1, cv2.LINE_AA)
                mid = arc_pts[len(arc_pts) // 2]
                if 0 <= mid[0] < w - 45 and 15 <= mid[1] < h - 5:
                    cv2.putText(
                        frame,
                        f"{int(radius_cm)}cm",
                        (mid[0] + 4, mid[1] - 4),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.42,
                        color,
                        1,
                        cv2.LINE_AA,
                    )


def parse_custom_target(raw: str):
    """Parse user-entered coordinates: 'x y' (e.g. '15 12') or radial arc 'r20 12' (r=20, y=12)."""
    tokens = raw.replace(",", " ").split()
    if len(tokens) != 2:
        raise ValueError("Expected two numbers: 'x y' (e.g. '15 12') or 'r20 12'")
    t0 = tokens[0].strip().lower()
    y_cm = float(tokens[1])
    if t0.startswith("r"):
        r_cm = float(t0[1:])
        if abs(y_cm) >= r_cm:
            raise ValueError(f"|y| ({abs(y_cm)}) must be smaller than radius r ({r_cm})")
        x_cm = math.sqrt(r_cm * r_cm - y_cm * y_cm)
        label = f"custom r={r_cm:g}, y={y_cm:+g} ({x_cm:.1f}, {y_cm:+g})"
    else:
        x_cm = float(t0)
        label = f"custom ({x_cm:g}, {y_cm:+g})"
    return label, (x_cm, y_cm)


def normalize_stream_url(raw_url: str) -> str:
    url = raw_url.strip()
    while url.lower().startswith("http://http://"):
        url = url[7:]
    if not url.lower().startswith(("http://", "https://")):
        url = "http://" + url
    if not url.rstrip("/").endswith("/stream") and url.count("/") < 3:
        url = url.rstrip("/") + "/stream"
    return url


def choose_calibration_path(requested: Path) -> Path:
    """The ball calibration wins over the default floor calibration when it exists;
    an explicitly requested --calib-file is always used."""
    if requested.resolve() == CALIB_FILE_PATH and CALIB_BALL_FILE_PATH.exists():
        return CALIB_BALL_FILE_PATH
    return requested


def measure_camera_clock_offset(session: requests.Session, stream_url: str):
    """Reads the camera clock at /status (before the stream is opened: the camera's HTTP
    server serves one request at a time) and returns the offset camera ms -> PC epoch ms,
    or None when /status cannot be read."""
    status_url = status_url_for(stream_url)
    try:
        sent_ms = time.time() * 1000.0
        resp = session.get(status_url, timeout=(1.0, 1.0))
        received_ms = time.time() * 1000.0
        resp.raise_for_status()
        camera_ms = float(resp.json()["uptime_ms"])
    except (requests.RequestException, ValueError, KeyError) as err:
        print(f"[CLOCK] {status_url} not readable ({err}); capture times fall back to frame arrival")
        return None
    offset, rtt = clock_offset_ms(sent_ms, received_ms, camera_ms)
    print(f"[CLOCK] camera->PC offset {offset:.0f} ms (round trip {rtt:.0f} ms, accuracy about +/-{rtt / 2:.0f} ms)")
    return offset


def select_device(requested: str) -> str:
    if requested != "auto":
        return requested
    if torch.cuda.is_available():
        return "cuda:0"
    if hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
        return "mps"
    return "cpu"


def main() -> int:
    parser = argparse.ArgumentParser(description="Real-time YOLO11n crumpled-paper detector with (x, y) calibration")
    parser.add_argument(
        "--camera-url",
        "--url",
        dest="url",
        default=os.environ.get(CAMERA_URL_ENV),
        help=f"MJPEG stream URL of the ESP32 camera (default: ${CAMERA_URL_ENV})",
    )
    parser.add_argument("--device", default="auto", help="Torch device (auto, cuda:0, mps, cpu)")
    parser.add_argument("--imgsz", type=int, default=DEFAULT_IMG_SIZE, help="YOLO input size")
    parser.add_argument("--conf", type=float, default=DEFAULT_CONFIDENCE, help="Confidence threshold")
    parser.add_argument("--flip", action="store_true", help="Horizontally flip incoming frames (only if ESP32 firmware is not reflashed yet)")
    parser.add_argument("--mission-url", default=DEFAULT_MISSION_URL, help="PC Mission Control vision API URL")
    parser.add_argument("--no-post", action="store_true", help="Disable POSTing detections to PC Mission Control")
    parser.add_argument("--post-interval", type=float, default=0.06, help="Minimum seconds between Mission Control POSTs")
    parser.add_argument(
        "--us-offset-cm",
        type=float,
        default=robot_constants.US_OFFSET_FROM_CENTER_CM,
        help="Front ultrasonic offset ahead of robot center (cm)",
    )
    parser.add_argument(
        "--grab-radius-cm",
        type=float,
        default=robot_constants.VISION_GRAB_RADIUS_CM,
        help="Pickup zone radius from front ultrasonic (cm)",
    )
    parser.add_argument("--min-calib-pts", type=int, default=MIN_CALIB_POINTS, help="Minimum calibration points required to save (default 8, unlimited max)")
    parser.add_argument("--calib-file", default=str(CALIB_FILE_PATH), help="Path to JSON calibration file")
    parser.add_argument("--calibrate", action="store_true", help="Start directly in interactive calibration mode")
    parser.add_argument(
        "--calibrate-ball",
        action="store_true",
        help="Ball-centre calibration: place a paper ball centred on each target, press SPACE; "
        f"records the median detected box bottom-centre of {BALL_CAPTURE_FRAMES} frames and saves "
        f"{CALIB_BALL_FILE_PATH.name}",
    )
    parser.add_argument("--no-guides", action="store_true", help="Hide floor calibration guide overlay")
    parser.add_argument("--headless", action="store_true", help="Disable OpenCV GUI window")
    parser.add_argument("--benchmark-frames", type=int, default=0, help="Exit after N YOLO frames and print latency stats")
    args = parser.parse_args()

    min_calib_pts = max(4, int(args.min_calib_pts))
    if not args.url:
        parser.error(f"no camera URL: pass --camera-url http://<camera-ip>/stream or set {CAMERA_URL_ENV}")
    stream_url = normalize_stream_url(args.url)
    post_enabled = (not args.no_post) and (args.benchmark_frames == 0)

    calibrator = GroundPlaneCalibrator(choose_calibration_path(Path(args.calib_file)))
    if args.calibrate_ball:
        calibrator.calib_path = CALIB_BALL_FILE_PATH  # save the ball calibration separately
    device = select_device(args.device)
    use_half = device.startswith("cuda")
    quantize_mode = "fp16" if use_half else None
    print(f"AI Device: {device} (fp16={use_half})")
    print(f"Mission Control POST: {'ENABLED -> ' + args.mission_url if post_enabled else 'DISABLED'}")

    model = YOLO(str(MODEL_PATH))
    print("YOLO model loaded! Classes:", model.names)

    # Warm up model/CUDA kernels once so the first real stream frame does not stutter
    dummy = np.zeros((args.imgsz, args.imgsz, 3), dtype=np.uint8)
    model.predict(dummy, device=device, imgsz=args.imgsz, conf=args.conf, quantize=quantize_mode, verbose=False)

    latest_frame = None
    latest_frame_capture_ms = 0.0  # PC epoch ms; camera X-Timestamp + offset, else arrival time
    latest_detections = []
    recent_best_dots = deque(maxlen=8)  # (timestamp, u_cal, v_cal) for jitter-free SPACE capture
    frame_id = 0
    det_version = 0
    camera_fps = 0.0
    yolo_fps = 0.0
    infer_ms_samples = []
    pending_post_batch = None
    last_post_status = "idle"
    running = True

    lock = threading.Lock()
    new_frame_event = threading.Event()
    post_event = threading.Event()
    done_event = threading.Event()

    # Interactive calibration state (GUI thread only; NO maximum point limit!)
    calib_active = bool(args.calibrate or args.calibrate_ball) and (not args.headless)
    ball_mode = bool(args.calibrate_ball)
    ball_samples = None  # list of (u_cal, v_cal) while a ball point is being captured
    ball_capture_started = 0.0
    calib_clicks = []  # list of (u_cal, v_cal, x_cm, y_cm)
    calib_preset_idx = 0
    calib_custom_target = None  # (label, (x_cm, y_cm))
    calib_preview_model = None
    calib_revision = 0
    calib_frame_wh = [int(CALIB_REF_W), int(CALIB_REF_H)]
    calib_status_msg = ""
    calib_status_until = 0.0

    def current_calib_target():
        if calib_custom_target is not None:
            return calib_custom_target
        if calib_preset_idx < len(INTERACTIVE_CALIB_TARGETS):
            return INTERACTIVE_CALIB_TARGETS[calib_preset_idx]
        return None

    def refresh_calib_preview():
        nonlocal calib_preview_model, calib_revision
        calib_revision += 1
        if len(calib_clicks) < 4:
            calib_preview_model = None
            return
        try:
            img_pts = np.array([[c[0], c[1]] for c in calib_clicks], dtype=np.float64)
            rob_cm = np.array([[c[2], c[3]] for c in calib_clicks], dtype=np.float64)
            calib_preview_model = GroundPlaneCalibrator.compute_model(img_pts, rob_cm)
        except Exception:
            calib_preview_model = None

    def add_calib_point(u_cal: float, v_cal: float):
        nonlocal calib_preset_idx, calib_custom_target, calib_status_msg, calib_status_until
        target = current_calib_target()
        if target is None:
            calib_status_msg = "Press [A] to enter next custom (x, y) or [ENTER] to save"
            calib_status_until = time.perf_counter() + 2.5
            return
        label, (tx, ty) = target
        from_preset = calib_custom_target is None
        calib_clicks.append((u_cal, v_cal, tx, ty, from_preset))
        print(f"[CALIB] Point #{len(calib_clicks)} ({label}): px=({u_cal:.1f}, {v_cal:.1f}) -> ({tx:.2f}, {ty:+.2f}) cm")
        if not from_preset:
            calib_custom_target = None
        else:
            calib_preset_idx += 1
        refresh_calib_preview()
        if calib_preview_model is not None:
            st = calib_preview_model[3]
            print(f"[CALIB] Live preview ({len(calib_clicks)} pts, {st['mode']}): fit={st['mean_err']:.2f}cm max={st['max_err']:.2f}cm LOO={st['loo_mean']:.2f}cm")

    def finalize_calibration():
        nonlocal calib_active, calib_status_msg, calib_status_until, calib_preview_model, calib_revision
        if len(calib_clicks) < min_calib_pts:
            calib_status_msg = f"Need at least {min_calib_pts} points (have {len(calib_clicks)})!"
            calib_status_until = time.perf_counter() + 2.5
            calib_revision += 1
            return
        img_pts = np.array([[c[0], c[1]] for c in calib_clicks], dtype=np.float64)
        rob_cm = np.array([[c[2], c[3]] for c in calib_clicks], dtype=np.float64)
        try:
            mean_err, max_err, loo_mean, mode = calibrator.fit(img_pts, rob_cm, save=True)
            calib_active = False
            calib_preview_model = None
            calib_revision += 1
            calib_status_msg = f"Saved {len(calib_clicks)} pts ({mode}) | LOO={loo_mean:.2f}cm"
            calib_status_until = time.perf_counter() + 4.5
            print(
                f"[CALIB] Saved {len(calib_clicks)} pts to {calibrator.calib_path} "
                f"(mode={mode}, fit={mean_err:.2f}cm, max={max_err:.2f}cm, LOO={loo_mean:.2f}cm)"
            )
        except Exception as err:
            calib_status_msg = f"Calib failed: {err}"
            calib_status_until = time.perf_counter() + 3.0
            calib_revision += 1

    def prompt_custom_point():
        nonlocal calib_custom_target, calib_status_msg, calib_status_until, calib_revision
        print("\n[CALIB] Enter custom target in terminal as 'x y' (e.g. '15 12') or radial 'r20 12' (empty to cancel):")
        try:
            raw = input("  Target (x y or rR y) > ").strip()
            if not raw:
                return
            calib_custom_target = parse_custom_target(raw)
            calib_revision += 1
            print(f"[CALIB] Ready! Click or press SPACE to capture: {calib_custom_target[0]}")
        except Exception as err:
            calib_status_msg = f"Invalid input: {err}"
            calib_status_until = time.perf_counter() + 3.0
            print(f"[CALIB] {calib_status_msg}")

    def on_mouse(event, x, y, flags, param):
        if not calib_active or ball_mode or event != cv2.EVENT_LBUTTONDOWN:
            return
        fw, fh = calib_frame_wh
        u_cal = float(x) * (CALIB_REF_W / max(1.0, float(fw)))
        v_cal = float(y) * (CALIB_REF_H / max(1.0, float(fh)))
        add_calib_point(u_cal, v_cal)

    def camera_reader():
        nonlocal latest_frame, latest_frame_capture_ms, frame_id, camera_fps
        session = requests.Session()

        while running:
            response = None
            try:
                clock_offset = measure_camera_clock_offset(session, stream_url)
                print(f"Connecting to ESP32 camera: {stream_url}")
                response = session.get(stream_url, stream=True, timeout=(3.0, 3.0))
                response.raise_for_status()
                print("Camera connected!")

                buffer = bytearray()
                count = 0
                start = time.perf_counter()

                for chunk in response.iter_content(chunk_size=1024):
                    if not running:
                        break
                    if not chunk:
                        continue

                    buffer.extend(chunk)

                    # Extract only the newest complete JPEG in the buffer to drop burst backlog immediately
                    last_end = buffer.rfind(b"\xff\xd9")
                    if last_end == -1:
                        if len(buffer) > 512 * 1024:
                            last_soi = buffer.rfind(b"\xff\xd8")
                            buffer = bytearray(buffer[last_soi:]) if last_soi != -1 else bytearray()
                        continue

                    start_index = buffer.rfind(b"\xff\xd8", 0, last_end)
                    if start_index == -1:
                        del buffer[:last_end + 2]
                        continue

                    jpeg_data = bytes(buffer[start_index:last_end + 2])
                    camera_ts_ms = last_frame_timestamp_ms(buffer, start_index)
                    del buffer[:last_end + 2]
                    if camera_ts_ms is not None and clock_offset is not None:
                        capture_ms = camera_ts_ms + clock_offset
                    else:
                        capture_ms = time.time() * 1000.0

                    frame = cv2.imdecode(np.frombuffer(jpeg_data, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        continue
                    if args.flip:
                        frame = cv2.flip(frame, 1)

                    with lock:
                        latest_frame = frame
                        latest_frame_capture_ms = capture_ms
                        frame_id += 1
                    new_frame_event.set()

                    count += 1
                    elapsed = time.perf_counter() - start
                    if elapsed >= 1.0:
                        camera_fps = count / elapsed
                        count = 0
                        start = time.perf_counter()

            except Exception as error:
                if running:
                    print("Camera connection error:", error)
                    print("Reconnecting in 1.5 seconds...")
                    time.sleep(1.5)
            finally:
                if response is not None:
                    response.close()

    def mission_poster():
        nonlocal pending_post_batch, last_post_status
        session = requests.Session()
        last_sent_at = 0.0
        last_err_log = 0.0

        while running:
            if not post_event.wait(timeout=0.1):
                continue
            post_event.clear()

            now = time.perf_counter()
            wait_sec = args.post_interval - (now - last_sent_at)
            if wait_sec > 0.0:
                time.sleep(wait_sec)

            with lock:
                batch = pending_post_batch
                pending_post_batch = None
            if not batch:
                continue

            last_sent_at = time.perf_counter()
            sorted_batch = sorted(batch, key=lambda d: d["r_cm"])
            # Alignment target: the nearest detection inside the calibrated region (T-P17).
            nearest_idx = nearest_calibrated_index(sorted_batch)
            for idx, item in enumerate(sorted_batch):
                if not running:
                    break
                payload = {
                    "forward_mm": round((item["x_cm"] + args.us_offset_cm) * 10.0, 1),
                    "left_mm": round(-item["y_cm"] * 10.0, 1),
                    "cam_x_cm": round(item["x_cm"], 2),
                    "cam_y_cm": round(item["y_cm"], 2),
                    "is_nearest": idx == nearest_idx,
                    "confidence": round(item["conf"], 3),
                    "capture_ms": round(item["capture_ms"]),
                    "in_calibrated_region": item["in_calibrated_region"],
                    "sent_ms": round(time.time() * 1000.0),
                }
                try:
                    resp = session.post(args.mission_url, json=payload, timeout=0.30)
                    if resp.ok:
                        if idx == 0:
                            with lock:
                                last_post_status = f"OK ({item['x_cm']:.1f}, {item['y_cm']:+.1f} cm)"
                    else:
                        with lock:
                            last_post_status = f"HTTP {resp.status_code}"
                except Exception as error:
                    with lock:
                        last_post_status = "offline"
                    if time.perf_counter() - last_err_log > 5.0:
                        print("Mission Control API unreachable:", error)
                        last_err_log = time.perf_counter()

    def yolo_worker():
        nonlocal latest_detections, det_version, yolo_fps, pending_post_batch
        last_id = -1
        count = 0
        total_processed = 0
        start = time.perf_counter()
        last_print_at = 0.0

        while running:
            if not new_frame_event.wait(timeout=0.05):
                continue

            with lock:
                if latest_frame is None or frame_id == last_id:
                    new_frame_event.clear()
                    continue
                frame = latest_frame.copy()
                frame_capture_ms = latest_frame_capture_ms
                last_id = frame_id
                new_frame_event.clear()

            fh, fw = frame.shape[:2]
            try:
                t0 = time.perf_counter()
                results = model.predict(
                    frame,
                    device=device,
                    imgsz=args.imgsz,
                    conf=args.conf,
                    quantize=quantize_mode,
                    verbose=False,
                )
                infer_ms = (time.perf_counter() - t0) * 1000.0
                infer_ms_samples.append(infer_ms)

                detections = []
                post_items = []
                for box in results[0].boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                    cls = int(box.cls[0])
                    conf = float(box.conf[0])
                    u_bot = 0.5 * (x1 + x2)
                    v_bot = float(y2)
                    mapped = calibrator.pixel_to_robot_cm(u_bot, v_bot, fw, fh)

                    if mapped is not None:
                        x_cm, y_cm, r_cm = mapped
                        in_grab = (r_cm <= args.grab_radius_cm) and (x_cm >= 0.0)
                        label = f"{model.names[cls]} {conf:.2f} | x={x_cm:.1f} y={y_cm:+.1f}cm"
                        if 2.0 <= x_cm <= 150.0 and abs(y_cm) <= 100.0:
                            post_items.append(
                                {
                                    "x_cm": x_cm,
                                    "y_cm": y_cm,
                                    "r_cm": r_cm,
                                    "conf": conf,
                                    "capture_ms": frame_capture_ms,
                                    "in_calibrated_region": calibrator.in_calibrated_region(u_bot, v_bot, fw, fh),
                                }
                            )
                    else:
                        x_cm = y_cm = r_cm = float("nan")
                        in_grab = False
                        label = f"{model.names[cls]} {conf:.2f}"

                    detections.append(
                        {
                            "x1": x1,
                            "y1": y1,
                            "x2": x2,
                            "y2": y2,
                            "u_bot": int(round(u_bot)),
                            "v_bot": int(round(v_bot)),
                            "u_cal": u_bot * (CALIB_REF_W / float(fw)),
                            "v_cal": v_bot * (CALIB_REF_H / float(fh)),
                            "conf": conf,
                            "x_cm": x_cm,
                            "y_cm": y_cm,
                            "r_cm": r_cm,
                            "in_grab": in_grab,
                            "label": label,
                        }
                    )

                now_ts = time.perf_counter()
                with lock:
                    latest_detections = detections
                    det_version += 1
                    if detections:
                        best_det = max(detections, key=lambda d: d["conf"])
                        recent_best_dots.append((now_ts, best_det["u_cal"], best_det["v_cal"]))
                        if ball_samples is not None:
                            ball_samples.append((best_det["u_cal"], best_det["v_cal"]))
                    if post_enabled and post_items and (not calib_active):
                        pending_post_batch = post_items
                        post_event.set()

                if post_items and (not calib_active) and (now_ts - last_print_at >= 0.5):
                    last_print_at = now_ts
                    best_item = min(post_items, key=lambda d: d["r_cm"])
                    fwd_mm = (best_item["x_cm"] + args.us_offset_cm) * 10.0
                    left_mm = -best_item["y_cm"] * 10.0
                    print(
                        f"[PAPER] x={best_item['x_cm']:.1f} cm, y={best_item['y_cm']:+.1f} cm "
                        f"(r={best_item['r_cm']:.1f} cm) -> forward_mm={fwd_mm:.0f}, left_mm={left_mm:+.0f}"
                    )

                count += 1
                total_processed += 1
                elapsed = time.perf_counter() - start
                if elapsed >= 1.0:
                    yolo_fps = count / elapsed
                    count = 0
                    start = time.perf_counter()

                if args.benchmark_frames > 0 and total_processed >= args.benchmark_frames:
                    done_event.set()
                    break

            except Exception as error:
                print("YOLO error:", error)
                time.sleep(0.5)

    threading.Thread(target=camera_reader, daemon=True).start()
    threading.Thread(target=yolo_worker, daemon=True).start()
    if post_enabled:
        threading.Thread(target=mission_poster, daemon=True).start()

    print(
        "Real-time YOLO started!"
        + (" (headless mode)" if args.headless else " Press C=new calib, E=extend calib, Q=quit.")
    )

    win_name = "Robot Real-Time YOLO"
    if not args.headless:
        cv2.namedWindow(win_name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(win_name, on_mouse)

    try:
        if args.headless:
            while not done_event.wait(timeout=0.1):
                if not running:
                    break
        else:
            drawn_frame_id = -1
            drawn_det_version = -1
            drawn_calib_rev = -1
            drawn_calib_active = None
            while True:
                if done_event.is_set():
                    break

                with lock:
                    has_new = (
                        (frame_id != drawn_frame_id)
                        or (det_version != drawn_det_version)
                        or (calib_revision != drawn_calib_rev)
                        or (calib_active != drawn_calib_active)
                    )
                    if has_new:
                        frame = latest_frame.copy() if latest_frame is not None else None
                        detections = list(latest_detections)
                        drawn_frame_id = frame_id
                        drawn_det_version = det_version
                        drawn_calib_rev = calib_revision
                        drawn_calib_active = calib_active
                        cam_fps_snap = camera_fps
                        yolo_fps_snap = yolo_fps
                        api_status_snap = last_post_status
                    else:
                        frame = None
                        detections = ()

                if has_new:
                    if frame is None:
                        blank = np.zeros((480, 640, 3), dtype=np.uint8)
                        cv2.putText(blank, "Waiting for camera...", (120, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                        cv2.imshow(win_name, blank)
                    else:
                        fh, fw = frame.shape[:2]
                        calib_frame_wh[0], calib_frame_wh[1] = fw, fh

                        if not args.no_guides:
                            if calib_active and calib_preview_model is not None:
                                calibrator.draw_guides(frame, args.grab_radius_cm, preview_model=calib_preview_model)
                            elif not calib_active:
                                calibrator.draw_guides(frame, args.grab_radius_cm)

                        for det in detections:
                            color = (0, 255, 0) if det["in_grab"] else (0, 215, 255)
                            cv2.rectangle(frame, (det["x1"], det["y1"]), (det["x2"], det["y2"]), color, 2)
                            cv2.circle(frame, (det["u_bot"], det["v_bot"]), 4, (0, 0, 255), -1)
                            cv2.putText(
                                frame,
                                det["label"],
                                (max(4, det["x1"]), max(det["y1"] - 10, 20)),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.5,
                                color,
                                2,
                            )

                        if calib_active:
                            cv2.rectangle(frame, (0, 0), (fw, 88), (18, 18, 18), -1)
                            target = current_calib_target()
                            n_pts = len(calib_clicks)
                            if target is not None:
                                prompt_txt = f"CALIB [{n_pts} pts, min {min_calib_pts}, max=inf]: Next -> {target[0]}"
                            else:
                                prompt_txt = f"CALIB [{n_pts} pts, min {min_calib_pts}]: Presets done! [A]=add more or [ENTER]=save"
                            cv2.putText(frame, prompt_txt, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1, cv2.LINE_AA)
                            cv2.putText(
                                frame,
                                (
                                    f"BALL: centre a ball on the target, SPACE={BALL_CAPTURE_FRAMES} frames"
                                    if ball_mode
                                    else "Click / SPACE(avg YOLO)"
                                )
                                + " | A=custom (x y / rR y) | S=skip | Z=undo | ENTER=save | ESC=cancel",
                                (10, 46),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.39,
                                (225, 225, 225),
                                1,
                                cv2.LINE_AA,
                            )
                            if calib_preview_model is not None:
                                st = calib_preview_model[3]
                                stat_col = (0, 255, 140) if n_pts >= min_calib_pts else (0, 200, 255)
                                stat_txt = (
                                    f"Preview {st['mode']} | fit={st['mean_err']:.2f}cm max={st['max_err']:.2f}cm "
                                    f"LOO={st['loo_mean']:.2f}cm"
                                )
                            else:
                                stat_col = (180, 180, 180)
                                stat_txt = f"Add {max(0, 4 - n_pts)} more pts for live preview ({max(0, min_calib_pts - n_pts)} to save)"
                            cv2.putText(frame, stat_txt, (10, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.44, stat_col, 1, cv2.LINE_AA)

                            per_errs = calib_preview_model[3]["per_pt_errs"] if calib_preview_model is not None else None
                            for c_i, (uc, vc, tx, ty, _fp) in enumerate(calib_clicks):
                                px = int(round(uc * (fw / CALIB_REF_W)))
                                py = int(round(vc * (fh / CALIB_REF_H)))
                                pt_err = float(per_errs[c_i]) if per_errs is not None and c_i < len(per_errs) else 0.0
                                pt_col = (0, 60, 255) if pt_err > 1.5 else (255, 0, 255)
                                cv2.circle(frame, (px, py), 6, pt_col, 2)
                                tag = f"#{c_i + 1}({tx:.0f},{ty:+.0f})" + (f" {pt_err:.1f}cm" if per_errs is not None else "")
                                cv2.putText(frame, tag, (px + 7, py - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, pt_col, 1, cv2.LINE_AA)
                        else:
                            cv2.putText(frame, f"Camera FPS: {cam_fps_snap:.1f}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                            cv2.putText(frame, f"YOLO FPS: {yolo_fps_snap:.1f}", (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                            if post_enabled:
                                cv2.putText(frame, f"API: {api_status_snap}", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 220, 100), 1)
                            cv2.putText(
                                frame,
                                f"[C]=new calib | [E]=extend ({len(calibrator.image_pts)} pts, {calibrator.model_mode}) | [Q]=quit",
                                (10, fh - 12),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.42,
                                (210, 210, 210),
                                1,
                                cv2.LINE_AA,
                            )

                        if calib_status_msg and time.perf_counter() < calib_status_until:
                            cv2.putText(frame, calib_status_msg, (10, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2)

                        cv2.imshow(win_name, frame)

                if ball_samples is not None:
                    with lock:
                        samples = list(ball_samples)
                    if len(samples) >= BALL_CAPTURE_FRAMES:
                        with lock:
                            ball_samples = None
                        add_calib_point(
                            float(np.median([p[0] for p in samples])), float(np.median([p[1] for p in samples]))
                        )
                    elif time.perf_counter() - ball_capture_started > BALL_CAPTURE_TIMEOUT_SEC:
                        with lock:
                            ball_samples = None
                        calib_status_msg = f"Ball not detected in {len(samples)}/{BALL_CAPTURE_FRAMES} frames, retry"
                        calib_status_until = time.perf_counter() + 2.5
                        calib_revision += 1

                key = cv2.waitKey(1 if has_new else 10) & 0xFF
                key_chr = chr(key).lower() if 32 <= key < 127 else ""
                if key_chr == "q":
                    break
                elif key_chr == "c" and not calib_active:
                    calib_active = True
                    calib_clicks.clear()
                    calib_preset_idx = 0
                    calib_custom_target = None
                    calib_preview_model = None
                    calib_revision += 1
                    print(f"[CALIB] Started FRESH calibration (min {min_calib_pts} pts, unlimited max).")
                elif key_chr == "e" and not calib_active:
                    img_pts, rob_cm = calibrator.get_points_copy()
                    calib_clicks.clear()
                    for (uc, vc), (tx, ty) in zip(img_pts, rob_cm):
                        calib_clicks.append((float(uc), float(vc), float(tx), float(ty), False))
                    calib_preset_idx = len(INTERACTIVE_CALIB_TARGETS)  # jump straight to unlimited append (press A)
                    calib_custom_target = None
                    calib_active = True
                    refresh_calib_preview()
                    print(f"[CALIB] EXTENDING existing calibration ({len(calib_clicks)} pts loaded). Press [A] to add custom points, [Z] to remove last, [ENTER] to save.")
                elif calib_active:
                    if key == 27:  # ESC
                        calib_active = False
                        with lock:
                            ball_samples = None
                        calib_clicks.clear()
                        calib_custom_target = None
                        calib_preview_model = None
                        calib_revision += 1
                        print("[CALIB] Cancelled.")
                    elif key_chr == "z" and calib_clicks:
                        removed = calib_clicks.pop()
                        if removed[4] and calib_preset_idx > 0:
                            calib_preset_idx -= 1
                        print(f"[CALIB] Removed point ({removed[2]:.1f}, {removed[3]:+.1f}) cm ({len(calib_clicks)} left).")
                        refresh_calib_preview()
                    elif key_chr == "s":
                        if calib_custom_target is not None:
                            calib_custom_target = None
                            calib_revision += 1
                        elif calib_preset_idx < len(INTERACTIVE_CALIB_TARGETS):
                            skipped = INTERACTIVE_CALIB_TARGETS[calib_preset_idx][0]
                            calib_preset_idx += 1
                            calib_revision += 1
                            print(f"[CALIB] Skipped preset: {skipped}")
                    elif key_chr == "a":
                        prompt_custom_point()
                    elif key in (13, 10):  # ENTER
                        finalize_calibration()
                    elif key == ord(" ") and ball_mode:  # SPACE: start a BALL_CAPTURE_FRAMES ball capture
                        if ball_samples is None:
                            with lock:
                                ball_samples = []
                            ball_capture_started = time.perf_counter()
                            calib_status_msg = f"Capturing ball ({BALL_CAPTURE_FRAMES} frames)..."
                            calib_status_until = time.perf_counter() + BALL_CAPTURE_TIMEOUT_SEC
                            calib_revision += 1
                    elif key == ord(" "):  # SPACE: capture median of recent YOLO detections (reduces box jitter)
                        now_ts = time.perf_counter()
                        with lock:
                            recent = [(u, v) for (ts, u, v) in recent_best_dots if now_ts - ts <= 0.5]
                        if recent:
                            u_med = float(np.median([p[0] for p in recent]))
                            v_med = float(np.median([p[1] for p in recent]))
                            add_calib_point(u_med, v_med)
                        else:
                            calib_status_msg = "No recent YOLO detection to capture!"
                            calib_status_until = time.perf_counter() + 2.0
                            calib_revision += 1
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        new_frame_event.set()
        post_event.set()
        if not args.headless:
            cv2.destroyAllWindows()

    if infer_ms_samples:
        arr = np.array(infer_ms_samples, dtype=np.float64)
        print(
            f"BENCH_SUMMARY device={device} half={use_half} frames={len(arr)} "
            f"cam_fps={camera_fps:.1f} yolo_fps={yolo_fps:.1f} "
            f"avg_ms={arr.mean():.2f} p95_ms={np.percentile(arr, 95):.2f} max_ms={arr.max():.2f}"
        )

    print("YOLO stopped!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
