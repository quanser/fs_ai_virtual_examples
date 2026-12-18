"""
Debug window: camera view with detections next to a top-down view of what the
controller believes (cones in the car frame, the planned path, the point the
steering aims at).

Press q or Esc in the window to stop the car.
With record="file.mp4" every frame is also saved to a video (works without
the window too), which helps to find out what went wrong after a run.
"""

from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

import cv2 as cv
import numpy as np

from .perception import BLUE, ORANGE, YELLOW, Cone, draw_cones

BGR = {BLUE: (255, 120, 0), YELLOW: (0, 215, 255), ORANGE: (0, 90, 255)}

Point = Tuple[float, float]


class Dashboard:
    def __init__(self, title: str, enabled: bool = True, size: int = 420,
                 x_max: float = 18.0, y_half: float = 10.0, record: str = None):
        self.title = title
        self.enabled = enabled
        self.record = record
        self._writer = None
        self.size = size
        self.x_max = x_max
        self.y_half = y_half

    def _to_px(self, x: float, y: float) -> Tuple[int, int]:
        """Top-down view: car at the bottom centre, x up, y left."""
        s = self.size
        col = int(s / 2 - y / self.y_half * s / 2)
        row = int(s - 10 - x / self.x_max * (s - 20))
        return col, row

    def show(self, image: Optional[np.ndarray], cones: Sequence[Cone],
             path: Optional[Sequence[Point]], target: Optional[Point],
             lines: List[str]) -> bool:
        """Draw the window. Returns False when the user asked to stop."""
        if not self.enabled and not self.record:
            return True
        panel = self.render(image, cones, path, target, lines)
        if self.record:
            if self._writer is None:
                self._writer = cv.VideoWriter(self.record, cv.VideoWriter_fourcc(*"mp4v"),
                                              20.0, (panel.shape[1], panel.shape[0]))
            self._writer.write(panel)
        if not self.enabled:
            return True
        cv.imshow(self.title, panel)
        key = cv.waitKey(1) & 0xFF
        return key not in (ord("q"), 27)

    def render(self, image: Optional[np.ndarray], cones: Sequence[Cone],
               path: Optional[Sequence[Point]], target: Optional[Point],
               lines: List[str]) -> np.ndarray:
        """The dashboard as an image: camera with detections, top-down view.

        path: points (x forward, y left, metres) of the path the controller
        plans to follow, drawn in green. target: the point the steering aims
        at, drawn in red.
        """
        s = self.size
        top = np.full((s, s, 3), 30, np.uint8)
        # car and 5 m grid
        for d in range(5, int(self.x_max) + 1, 5):
            cv.line(top, self._to_px(d, self.y_half), self._to_px(d, -self.y_half), (60, 60, 60), 1)
            cv.putText(top, f"{d} m", (4, self._to_px(d, 0)[1] - 3),
                       cv.FONT_HERSHEY_SIMPLEX, 0.35, (120, 120, 120), 1)
        cv.rectangle(top, self._to_px(2.0, 0.9), self._to_px(-2.0, -0.9), (200, 200, 200), 1)

        for c in cones:
            cv.circle(top, self._to_px(c.x, c.y), 4, BGR.get(c.color, (255, 255, 255)), -1)
        if path is not None and len(path) >= 2:
            pts = np.array([self._to_px(x, y) for x, y in path], np.int32)
            cv.polylines(top, [pts], False, (0, 220, 0), 2)
        if target is not None:
            cv.line(top, self._to_px(0, 0), self._to_px(*target), (0, 0, 255), 1)
            cv.circle(top, self._to_px(*target), 6, (0, 0, 255), 2)

        if image is None:
            cam = np.zeros((s, int(s * 4 / 3), 3), np.uint8)
        else:
            cam = image.copy()
            draw_cones(cam, cones)
            cam = cv.resize(cam, (int(cam.shape[1] * s / cam.shape[0]), s))
        panel = np.hstack([cam, top])
        for i, text in enumerate(lines):
            cv.putText(panel, text, (8, 18 + 18 * i), cv.FONT_HERSHEY_SIMPLEX, 0.5,
                       (0, 0, 0), 3)
            cv.putText(panel, text, (8, 18 + 18 * i), cv.FONT_HERSHEY_SIMPLEX, 0.5,
                       (255, 255, 255), 1)
        return panel

    def close(self) -> None:
        if self._writer is not None:
            self._writer.release()
        if self.enabled:
            cv.destroyAllWindows()
