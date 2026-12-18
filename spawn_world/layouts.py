"""
Cone layouts for the three FS-AI practice challenges.

This module is pure geometry: it does not talk to QLabs, so you can import it
to plot or modify a layout without the simulator running.

Coordinate frame (QLabs world):
    x forward along the start straight, y to the left, z up, yaw about +z.
    Distances are QLabs world units. The QCar 2 is about 4 units long in these
    units, so the layouts below use Formula Student style dimensions
    (3 m wide lanes, small cones) and call the units "metres".

Cone colours follow the Formula Student convention:
    blue   = left track boundary (in the direction of travel)
    yellow = right track boundary
    orange = start / finish markers (large cones)
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from typing import List, Sequence, Tuple

Point = Tuple[float, float]

BLUE = "blue"
YELLOW = "yellow"
ORANGE = "orange"


@dataclass
class Cone:
    x: float
    y: float
    kind: str  # BLUE, YELLOW or ORANGE


@dataclass
class Layout:
    """Everything needed to build a challenge and to score a run on it."""

    name: str
    cones: List[Cone]
    start_pose: Tuple[float, float, float]  # x, y, yaw (rad)
    centerline: List[Point]  # reference path, used by tools/run_monitor.py
    closed: bool  # True if the centerline is a loop
    track_width: float
    notes: str = ""
    extra: dict = field(default_factory=dict)

    def save(self, path: str) -> None:
        data = asdict(self)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=1)

    @staticmethod
    def load(path: str) -> "Layout":
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        data["cones"] = [Cone(**c) for c in data["cones"]]
        data["centerline"] = [tuple(p) for p in data["centerline"]]
        data["start_pose"] = tuple(data["start_pose"])
        return Layout(**data)


# =============================================================================
# Small geometry helpers
# =============================================================================


def _cones_along(points: Sequence[Point], spacing: float, kind: str,
                 closed: bool) -> List[Cone]:
    """Place cones every `spacing` metres of arc length along a polyline."""
    pts = list(points)
    if closed:
        pts = pts + [pts[0]]
    seg = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
    total = sum(seg)
    count = max(1, int(round(total / spacing)))
    step = total / count
    n_out = count if closed else count + 1

    cones: List[Cone] = []
    i, travelled = 0, 0.0
    for k in range(n_out):
        target = k * step
        while i < len(seg) - 1 and travelled + seg[i] < target:
            travelled += seg[i]
            i += 1
        frac = 0.0 if seg[i] == 0 else (target - travelled) / seg[i]
        frac = min(max(frac, 0.0), 1.0)
        x = pts[i][0] + frac * (pts[i + 1][0] - pts[i][0])
        y = pts[i][1] + frac * (pts[i + 1][1] - pts[i][1])
        cones.append(Cone(x, y, kind))
    return cones


def _offset(points: Sequence[Point], distance: float, closed: bool) -> List[Point]:
    """Offset a polyline sideways. Positive distance = left of travel."""
    n = len(points)
    out: List[Point] = []
    for i in range(n):
        if closed:
            a, b = points[(i - 1) % n], points[(i + 1) % n]
        else:
            a, b = points[max(i - 1, 0)], points[min(i + 1, n - 1)]
        tx, ty = b[0] - a[0], b[1] - a[1]
        norm = math.hypot(tx, ty) or 1.0
        out.append((points[i][0] - distance * ty / norm,
                    points[i][1] + distance * tx / norm))
    return out


def _circle(cx: float, cy: float, r: float, n: int = 360) -> List[Point]:
    return [(cx + r * math.cos(2 * math.pi * k / n),
             cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def turn_radii(points: Sequence[Point], closed: bool = True) -> List[float]:
    """Radius of the circle through each point and its two neighbours."""
    n = len(points)
    radii = []
    rng = range(n) if closed else range(1, n - 1)
    for i in rng:
        (x0, y0), (x1, y1), (x2, y2) = points[i - 1], points[i], points[(i + 1) % n]
        a = math.dist((x0, y0), (x1, y1))
        b = math.dist((x1, y1), (x2, y2))
        c = math.dist((x0, y0), (x2, y2))
        area2 = abs((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0))
        radii.append(float("inf") if area2 < 1e-9 else a * b * c / (2.0 * area2))
    return radii


# =============================================================================
# Challenge 1: straight line (acceleration)
# =============================================================================


def straight_line(length: float = 75.0,
                  braking_zone: float = 40.0,
                  track_width: float = 3.0,
                  cone_spacing: float = 5.0) -> Layout:
    """A straight lane: accelerate from the start line, cross the finish line
    `length` metres later, then stop before the cones run out."""
    half = track_width / 2.0
    end = length + braking_zone
    center = [(x, 0.0) for x in range(0, int(end) + 1)]

    cones: List[Cone] = []
    cones += _cones_along([(0.0, half), (end, half)], cone_spacing, BLUE, False)
    cones += _cones_along([(0.0, -half), (end, -half)], cone_spacing, YELLOW, False)
    for x in (0.0, length):  # start and finish gates
        cones += [Cone(x, half + 1.0, ORANGE), Cone(x, -half - 1.0, ORANGE)]

    return Layout(
        name="straight_line",
        cones=cones,
        start_pose=(-3.0, 0.0, 0.0),
        centerline=[(float(x), float(y)) for x, y in center],
        closed=False,
        track_width=track_width,
        notes=(f"{length:.0f} m from the start gate to the finish gate, then a "
               f"{braking_zone:.0f} m braking zone. Stop before the cones end."),
        extra={"start_x": 0.0, "finish_x": length, "end_x": end},
    )


# =============================================================================
# Challenge 2: figure 8 (skidpad)
# =============================================================================


def figure_8(inner_radius: float = 7.625,
             track_width: float = 3.0,
             cone_spacing: float = 2.5,
             lane_length: float = 15.0) -> Layout:
    """Two circles that touch at the origin, with straight entry and exit lanes
    along the x axis (Formula Student skidpad style).

    Driving order: enter along +x, two laps of the RIGHT circle (clockwise),
    two laps of the LEFT circle (counter-clockwise), then leave along +x.

    Colours stay consistent with the direction of travel on every part of the
    path: the right circle has yellow inside / blue outside, the left circle
    has blue inside / yellow outside. Outer cones that would sit inside the
    other circle's lane are left out, so through the crossing the car sees
    blue on its left and yellow on its right.
    """
    half = track_width / 2.0
    rc = inner_radius + half          # centerline radius
    r_out = inner_radius + track_width
    right_c = (0.0, -rc)
    left_c = (0.0, rc)

    def ring(center, radius, kind, other_center):
        ring_cones = _cones_along(_circle(*center, radius), cone_spacing, kind, True)
        # drop cones that fall inside the other circle's lane, or on the
        # straight entry/exit path along the x axis
        return [c for c in ring_cones
                if math.dist((c.x, c.y), other_center) > r_out + 0.5
                and abs(c.y) > half + 0.5]

    cones: List[Cone] = []
    cones += _cones_along(_circle(*right_c, inner_radius), cone_spacing, YELLOW, True)
    cones += ring(right_c, r_out, BLUE, left_c)
    cones += _cones_along(_circle(*left_c, inner_radius), cone_spacing, BLUE, True)
    cones += ring(left_c, r_out, YELLOW, right_c)

    # entry and exit lanes; lane cones that would stand inside either circle's
    # lane are left out
    gap = 4.0
    for x0, x1 in ((-gap - lane_length, -gap), (gap, gap + lane_length)):
        lane = (_cones_along([(x0, half), (x1, half)], cone_spacing, BLUE, False)
                + _cones_along([(x0, -half), (x1, -half)], cone_spacing, YELLOW, False))
        cones += [c for c in lane
                  if min(math.dist((c.x, c.y), right_c),
                         math.dist((c.x, c.y), left_c)) > r_out + 0.5]
    for x in (-gap - lane_length, gap + lane_length):
        cones += [Cone(x, half + 1.0, ORANGE), Cone(x, -half - 1.0, ORANGE)]

    # reference path: entry, 2x right (clockwise), 2x left (ccw), exit
    path: List[Point] = [(x, 0.0) for x in range(int(-gap - lane_length), 0)]
    for _ in range(2):
        path += [(rc * math.sin(t), -rc + rc * math.cos(t))
                 for t in [2 * math.pi * k / 120 for k in range(120)]]
    for _ in range(2):
        path += [(rc * math.sin(t), rc - rc * math.cos(t))
                 for t in [2 * math.pi * k / 120 for k in range(120)]]
    path += [(float(x), 0.0) for x in range(0, int(gap + lane_length) + 1)]

    return Layout(
        name="figure_8",
        cones=cones,
        start_pose=(-gap - lane_length - 3.0, 0.0, 0.0),
        centerline=path,
        closed=False,
        track_width=track_width,
        notes="Enter, 2 laps right (clockwise), 2 laps left, exit, stop.",
        extra={"centerline_radius": rc, "right_center": right_c,
               "left_center": left_c, "exit_x": gap + lane_length},
    )


# =============================================================================
# Challenge 3: track drive (closed circuit)
# =============================================================================

# Control points of the circuit centreline, driven counter-clockwise starting
# on the bottom straight. Edit these to make your own circuit; track_drive()
# checks that no corner is tighter than `min_radius`.
TRACK_CONTROL_POINTS: List[Point] = [
    (0.0, 0.0), (20.0, 0.0), (40.0, 0.0),      # start straight
    (54.0, 4.0), (60.0, 16.0),                  # turn 1 (left)
    (54.0, 28.0), (42.0, 30.0),                 # turn 2
    (32.0, 26.0), (22.0, 30.0),                 # S-bend
    (18.0, 42.0), (8.0, 50.0),                  # turn 5 (right, then left)
    (-8.0, 52.0), (-22.0, 48.0),                # top-left sweeper
    (-27.0, 39.0), (-26.0, 26.0),               # kink
    (-30.0, 14.0), (-26.0, 3.0),                # final corner
    (-14.0, 0.0),                               # back onto the straight
]


def _catmull_rom_closed(points: Sequence[Point], samples: int = 40) -> List[Point]:
    """Sample a closed centripetal Catmull-Rom spline through `points`."""
    n = len(points)
    out: List[Point] = []
    for i in range(n):
        p0, p1, p2, p3 = (points[(i + k) % n] for k in (-1, 0, 1, 2))

        def tj(ti, a, b):
            return ti + max(math.dist(a, b), 1e-6) ** 0.5

        t0 = 0.0
        t1 = tj(t0, p0, p1)
        t2 = tj(t1, p1, p2)
        t3 = tj(t2, p2, p3)
        for s in range(samples):
            t = t1 + (t2 - t1) * s / samples

            def lerp(a, b, ta, tb):
                wa, wb = (tb - t) / (tb - ta), (t - ta) / (tb - ta)
                return (wa * a[0] + wb * b[0], wa * a[1] + wb * b[1])

            a1, a2, a3 = lerp(p0, p1, t0, t1), lerp(p1, p2, t1, t2), lerp(p2, p3, t2, t3)
            b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
            out.append(lerp(b1, b2, t1, t2))
    return out


def _resample(points: Sequence[Point], step: float, closed: bool) -> List[Point]:
    return [(c.x, c.y) for c in _cones_along(points, step, "", closed)]


def track_drive(track_width: float = 3.0,
                cone_spacing: float = 3.0,
                control_points: Sequence[Point] = TRACK_CONTROL_POINTS,
                min_radius: float = 6.0) -> Layout:
    """A closed circuit with blue cones on the left and yellow on the right."""
    center = _resample(_catmull_rom_closed(control_points), 0.5, True)
    tightest = min(turn_radii(_resample(center, 2.0, True)))
    if tightest < min_radius:
        raise ValueError(
            f"Tightest corner has a {tightest:.1f} m radius, below the "
            f"{min_radius:.1f} m limit. Move the control points apart.")

    half = track_width / 2.0
    cones: List[Cone] = []
    cones += _cones_along(_offset(center, +half, True), cone_spacing, BLUE, True)
    cones += _cones_along(_offset(center, -half, True), cone_spacing, YELLOW, True)
    cones += [Cone(10.0, half + 1.0, ORANGE), Cone(10.0, -half - 1.0, ORANGE)]

    lap = sum(math.dist(center[i], center[(i + 1) % len(center)])
              for i in range(len(center)))
    return Layout(
        name="track_drive",
        cones=cones,
        start_pose=(4.0, 0.0, 0.0),
        centerline=center,
        closed=True,
        track_width=track_width,
        notes=f"Closed circuit, {lap:.0f} m per lap, tightest corner "
              f"radius {tightest:.1f} m. Start/finish gate at x = 10.",
        extra={"lap_length": lap, "min_radius": tightest, "finish_x": 10.0},
    )


LAYOUTS = {
    "straight_line": straight_line,
    "figure_8": figure_8,
    "track_drive": track_drive,
}


def plot(layout: Layout, ax=None):
    """Top-down plot of a layout (needs matplotlib)."""
    import matplotlib.pyplot as plt

    colours = {BLUE: "tab:blue", YELLOW: "gold", ORANGE: "tab:orange"}
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 8))
    for kind, col in colours.items():
        xs = [c.x for c in layout.cones if c.kind == kind]
        ys = [c.y for c in layout.cones if c.kind == kind]
        ax.scatter(xs, ys, s=12 if kind != ORANGE else 40, c=col, label=kind)
    cx, cy = zip(*layout.centerline)
    ax.plot(cx, cy, "k:", lw=0.8, label="reference path")
    sx, sy, syaw = layout.start_pose
    ax.arrow(sx, sy, 3 * math.cos(syaw), 3 * math.sin(syaw), width=0.4,
             color="red", label="start")
    ax.set_aspect("equal")
    ax.set_title(f"{layout.name}: {layout.notes}", fontsize=9)
    ax.legend(loc="best", fontsize=8)
    return ax


if __name__ == "__main__":
    # Preview every layout without QLabs:  python spawn_world/layouts.py
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    for ax, build in zip(axes, LAYOUTS.values()):
        layout = build()
        plot(layout, ax)
        print(f"{layout.name:14s} {len(layout.cones):4d} cones  {layout.notes}")
    plt.tight_layout()
    plt.show()
