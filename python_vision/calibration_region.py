"""Calibrated region of the camera (T-P10).

The pixel -> floor model is only trustworthy inside the area its calibration points
span. This module builds the convex hull of the calibration points (in calibration
pixel coordinates) and tests whether a detection lies inside it. No third-party
imports, so it is unit-tested on any machine.
"""

from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def convex_hull(points: Sequence[Sequence[float]]) -> List[Point]:
    """Counter-clockwise convex hull (Andrew's monotone chain). Fewer than 3
    non-collinear points give a hull with fewer than 3 vertices."""
    pts = sorted({(float(p[0]), float(p[1])) for p in points})
    if len(pts) <= 2:
        return pts
    lower: List[Point] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)
    upper: List[Point] = []
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def hull_contains(hull: Sequence[Point], point: Sequence[float]) -> bool:
    """True when point is inside or on the hull. A hull with fewer than 3 vertices
    covers no area, so nothing is inside it."""
    if len(hull) < 3:
        return False
    p = (float(point[0]), float(point[1]))
    for i, a in enumerate(hull):
        b = hull[(i + 1) % len(hull)]
        if _cross(a, b, p) < 0.0:
            return False
    return True


def nearest_calibrated_index(items: Sequence[dict]) -> Optional[int]:
    """Index of the detection that Mission Control may align to (T-P17): the smallest
    "r_cm" among detections with "in_calibrated_region" true. None when no detection is
    inside the calibrated region. Detections outside it are still posted for the map."""
    best: Optional[int] = None
    for idx, item in enumerate(items):
        if not item["in_calibrated_region"]:
            continue
        if best is None or item["r_cm"] < items[best]["r_cm"]:
            best = idx
    return best
