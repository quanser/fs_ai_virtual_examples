"""
Deliberately naive placeholders so the templates can drive from the first run.

They are here to show the shape of the data at each step, not to solve the
events. Expect them to cut corners, wander in curves and lose the track.
Replace them with your own planning and control.
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .perception import BLUE, YELLOW, Cone
from .vehicle import MAX_STEERING, WHEELBASE

Point = Tuple[float, float]


def naive_path(cones: Sequence[Cone], track_width: float = 3.0,
               max_range: float = 15.0) -> List[Point]:
    """Midpoints between blue (left) and yellow (right) cones, nearest first.

    Each blue cone is paired with the closest yellow cone. If only one colour
    is visible, its cones are shifted half a track width towards the inside.
    No outlier rejection, no memory between frames, no smoothing.
    """
    blue = [(c.x, c.y) for c in cones if c.color == BLUE and 0 < c.x < max_range]
    yellow = [(c.x, c.y) for c in cones if c.color == YELLOW and 0 < c.x < max_range]
    points = []
    if blue and yellow:
        for bx, by in blue:
            yx, yy = min(yellow, key=lambda p: math.hypot(p[0] - bx, p[1] - by))
            points.append(((bx + yx) / 2, (by + yy) / 2))
    elif blue:
        points = [(x, y - track_width / 2) for x, y in blue]
    elif yellow:
        points = [(x, y + track_width / 2) for x, y in yellow]
    return sorted(points)


def point_at_distance(path: Sequence[Point], distance: float) -> Optional[Point]:
    """The first path point at least `distance` metres from the car."""
    for x, y in path:
        if math.hypot(x, y) >= distance:
            return (x, y)
    return path[-1] if path else None


def steer_towards(point: Point) -> float:
    """Front-wheel angle (rad) of the arc from the car through `point`."""
    x, y = point
    curvature = 2.0 * y / max(x * x + y * y, 1e-6)
    return float(np.clip(math.atan(WHEELBASE * curvature), -MAX_STEERING, MAX_STEERING))
