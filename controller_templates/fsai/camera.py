"""
Pixel -> ground conversion.

The ground is flat, so every ground pixel (u, v) of a fixed camera
corresponds to exactly one point (x, y) on the ground in the car frame
(x forward, y left, metres, origin at the car's QLabs reference point).
tools/calibrate_camera.py measures that mapping by placing cones at known
positions and stores it in camera_calibration_<camera>.json.

Two models are supported:
  homography  a 3x3 matrix. Exact for a pinhole camera (the RealSense RGB).
  poly        1/x and y/x written as polynomials of the pixel coordinates.
              Handles lens distortion, used for the wide-angle CSI camera.
"""

from __future__ import annotations

import json
import os
from typing import Iterable, List, Tuple

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))


def calibration_file(camera: str) -> str:
    return os.path.join(_HERE, f"camera_calibration_{camera}.json")


def poly_features(pixels: np.ndarray, norm, degree: int) -> np.ndarray:
    u = (pixels[:, 0] - norm[0]) / norm[2]
    v = (pixels[:, 1] - norm[1]) / norm[3]
    return np.stack([u ** i * v ** j
                     for i in range(degree + 1) for j in range(degree + 1 - i)], 1)


class GroundProjection:
    def __init__(self, camera: str):
        path = calibration_file(camera)
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"{path} not found. Run: python tools/calibrate_camera.py "
                f"--camera {camera}")
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        self.model = data["model"]
        self.image_size = tuple(data["image_size"])  # (width, height)
        self.x_range = tuple(data["x_range"])  # distances covered by calibration
        if self.model == "homography":
            self.H = np.array(data["image_to_ground"], dtype=np.float64)
        else:
            self.degree = data["degree"]
            self.norm = data["norm"]
            self.inv_x = np.array(data["inv_x"])
            self.y_over_x = np.array(data["y_over_x"])

    def to_ground(self, pixels: Iterable[Tuple[float, float]]) -> List[Tuple[float, float]]:
        pts = np.array(list(pixels), dtype=np.float64).reshape(-1, 2)
        if len(pts) == 0:
            return []
        if self.model == "homography":
            hom = np.hstack([pts, np.ones((len(pts), 1))]) @ self.H.T
            xy = hom[:, :2] / hom[:, 2:3]
        else:
            f = poly_features(pts, self.norm, self.degree)
            inv_x = f @ self.inv_x
            with np.errstate(divide="ignore"):
                x = np.where(inv_x > 1e-3, 1.0 / inv_x, np.inf)
            xy = np.stack([x, (f @ self.y_over_x) * x], 1)
        return [(float(x), float(y)) for x, y in xy]

    def locate(self, cones) -> list:
        """Fill in x, y (metres, car frame) for perception.Cone objects and
        return only the cones inside the calibrated distance range."""
        kept = []
        lo, hi = self.x_range
        for cone, (x, y) in zip(cones, self.to_ground((c.u, c.v) for c in cones)):
            cone.x, cone.y = x, y
            if 0.8 * lo <= x <= 1.1 * hi:
                kept.append(cone)
        return kept
