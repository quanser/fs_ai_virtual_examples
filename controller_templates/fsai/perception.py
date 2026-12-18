"""
Cone detection for the QCar 2 front camera.

Pipeline
    1. Colour segmentation in HSV space (one mask per cone colour).
    2. Blob extraction with contour filtering (size, shape).
    3. Striped cones show up as two blobs (body above and below the stripe);
       blobs stacked on top of each other are merged into one cone.
    4. The bottom-centre pixel of each cone is its ground contact point. A
       calibrated model (see camera.py and tools/calibrate_camera.py) turns that
       pixel into a position on the ground, in metres, in the car's frame:
       x forward, y to the left.

Things teams usually improve here: HSV thresholds for real lighting, a learned
detector (e.g. YOLO) in place of colour thresholds, depth from the RealSense
camera, and tracking cones over time.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import cv2 as cv
import numpy as np

BLUE = "blue"
YELLOW = "yellow"
ORANGE = "orange"  # large start/finish gate cones


@dataclass
class Cone:
    """One detected cone."""

    color: str
    u: int          # ground contact pixel (column)
    v: int          # ground contact pixel (row)
    height_px: int  # blob height, a rough distance cue
    x: float = float("nan")  # metres ahead of the car
    y: float = float("nan")  # metres to the left of the car


@dataclass
class DetectorConfig:
    # HSV ranges (OpenCV: H 0-179, S 0-255, V 0-255). Measured on the QLabs
    # cones spawned by spawn_world/; real cones will need different values.
    hsv_ranges: Dict[str, Tuple[Tuple[int, int, int], Tuple[int, int, int]]] = field(
        default_factory=lambda: {
            BLUE: ((90, 60, 90), (125, 255, 255)),
            YELLOW: ((22, 60, 120), (38, 255, 255)),
            ORANGE: ((0, 70, 120), (16, 255, 255)),
        })
    horizon_row_frac: float = 0.52   # ignore everything above this row (sky)
    min_area_px: int = 6
    max_area_px: int = 20000
    min_aspect: float = 0.25         # width / height of a plausible blob
    max_aspect: float = 4.0
    merge_gap_frac: float = 1.2      # vertical gap allowed between the two
                                     # halves of a striped cone (x blob height)


class ConeDetector:
    def __init__(self, config: DetectorConfig | None = None):
        self.cfg = config or DetectorConfig()
        self._kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (3, 3))

    def masks(self, img_bgr: np.ndarray) -> Dict[str, np.ndarray]:
        hsv = cv.cvtColor(img_bgr, cv.COLOR_BGR2HSV)
        top = int(img_bgr.shape[0] * self.cfg.horizon_row_frac)
        out = {}
        for color, (lo, hi) in self.cfg.hsv_ranges.items():
            mask = cv.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask[:top, :] = 0
            mask = cv.morphologyEx(mask, cv.MORPH_OPEN, self._kernel)
            out[color] = mask
        return out

    def detect(self, img_bgr: np.ndarray) -> List[Cone]:
        found = []  # (color, box)
        for color, mask in self.masks(img_bgr).items():
            for box in self._merge_stacked(self._blobs(mask)):
                found.append((color, box))
        # A small blob inside a bigger cone of another colour is a reflection
        # or stripe of that cone, not a cone of its own.
        cones: List[Cone] = []
        for color, (x, y, w, h) in found:
            inside_other = any(
                c2 != color and h2 > h
                and x2 <= x + w / 2 <= x2 + w2 and y2 <= y + h / 2 <= y2 + h2
                for c2, (x2, y2, w2, h2) in found)
            if not inside_other:
                cones.append(Cone(color, x + w // 2, y + h - 1, h))
        return cones

    # ---- internals ---------------------------------------------------------

    def _blobs(self, mask: np.ndarray) -> List[List[int]]:
        contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        boxes = []
        for c in contours:
            area = cv.contourArea(c)
            if not (self.cfg.min_area_px <= area <= self.cfg.max_area_px):
                continue
            x, y, w, h = cv.boundingRect(c)
            if h == 0 or not (self.cfg.min_aspect <= w / h <= self.cfg.max_aspect):
                continue
            boxes.append([x, y, w, h])
        return boxes

    def _merge_stacked(self, boxes: List[List[int]]) -> List[List[int]]:
        """Merge blobs that are vertically stacked (one striped cone)."""
        boxes = sorted(boxes, key=lambda b: b[1])  # top to bottom
        merged: List[List[int]] = []
        for b in boxes:
            for m in merged:
                overlap_x = min(m[0] + m[2], b[0] + b[2]) - max(m[0], b[0])
                gap_y = b[1] - (m[1] + m[3])
                if (overlap_x > 0.3 * min(m[2], b[2])
                        and gap_y <= self.cfg.merge_gap_frac * max(m[3], b[3])):
                    x0, y0 = min(m[0], b[0]), min(m[1], b[1])
                    x1 = max(m[0] + m[2], b[0] + b[2])
                    y1 = max(m[1] + m[3], b[1] + b[3])
                    m[:] = [x0, y0, x1 - x0, y1 - y0]
                    break
            else:
                merged.append(list(b))
        return merged


def draw_cones(img: np.ndarray, cones: List[Cone]) -> None:
    """Mark detections on a camera image (in place)."""
    colors = {BLUE: (255, 80, 0), YELLOW: (0, 220, 255), ORANGE: (0, 90, 255)}
    for c in cones:
        cv.circle(img, (c.u, c.v), 4, colors.get(c.color, (255, 255, 255)), -1)
        cv.circle(img, (c.u, c.v), 6, (255, 255, 255), 1)
