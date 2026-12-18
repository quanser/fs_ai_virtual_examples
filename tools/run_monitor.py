"""
Watch a run from outside the car and score it.

Start this in a second terminal right after a spawn script, then run a
controller template in the first terminal:

    python tools/run_monitor.py
    python tools/run_monitor.py --duration 90

It reads the car's true position from QLabs (information the controller does
not have) and reports, when the car has stopped or the time is up:
  * elapsed time, distance and laps along the reference path,
  * lateral error from the reference path (mean / max),
  * time spent with the car's centre outside the lane,
  * cones that were knocked out of place.
A CSV log and a top-down plot are saved in runs/.
"""

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "spawn_world"))

from layouts import ORANGE, Layout  # noqa: E402
from qvl.qcar2 import QLabsQCar2  # noqa: E402
from qvl.qlabs import QuanserInteractiveLabs  # noqa: E402
from qvl.traffic_cone import QLabsTrafficCone  # noqa: E402
from world import CURRENT_LAYOUT_FILE, QCAR_ACTOR_NUMBER  # noqa: E402


class PathReference:
    """Nearest-point queries on the layout's reference path."""

    def __init__(self, layout: Layout):
        pts = np.array(layout.centerline, float)
        if layout.closed:
            pts = np.vstack([pts, pts[:1]])
        self.pts = pts
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = self.s[-1]
        self.closed = layout.closed
        self._last = 0

    def project(self, x: float, y: float, retry: bool = True):
        """(arc length, signed lateral error, + = left of the path).

        Searches near the previous match first, so on the figure 8 the car is
        matched to the part of the path it is actually driving."""
        n = len(self.pts) - 1
        window = np.arange(self._last - 40, self._last + 120)
        idx = np.mod(window, n) if self.closed else np.clip(window, 0, n - 1)
        a, b = self.pts[idx], self.pts[idx + 1]
        ab = b - a
        t = np.clip(np.einsum("ij,ij->i", np.array([x, y]) - a, ab)
                    / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-9), 0, 1)
        proj = a + ab * t[:, None]
        d = np.linalg.norm(proj - np.array([x, y]), axis=1)
        k = int(np.argmin(d))
        if d[k] > 6.0 and retry:  # lost the match: search the whole path
            self._last = int(np.argmin(np.linalg.norm(self.pts[:-1] - [x, y], axis=1)))
            return self.project(x, y, retry=False)
        self._last = int(idx[k])
        seg = ab[k] / max(np.linalg.norm(ab[k]), 1e-9)
        rel = np.array([x, y]) - proj[k]
        lateral = float(seg[0] * rel[1] - seg[1] * rel[0])
        return float(self.s[idx[k]] + t[k] * np.linalg.norm(ab[k])), lateral


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--duration", type=float, default=180.0,
                        help="stop monitoring after this many seconds")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--rate", type=float, default=20.0, help="samples per second")
    args = parser.parse_args()

    if not os.path.exists(CURRENT_LAYOUT_FILE):
        sys.exit("No layout found. Run a spawn_world script first.")
    layout = Layout.load(CURRENT_LAYOUT_FILE)
    ref = PathReference(layout)
    half = layout.track_width / 2.0

    qlabs = QuanserInteractiveLabs()
    if not qlabs.open(args.host):
        sys.exit("Could not connect to QLabs.")
    car = QLabsQCar2(qlabs)
    car.actorNumber = QCAR_ACTOR_NUMBER

    print(f"Monitoring {layout.name}. Waiting for the car to move ... (Ctrl+C to end)")
    log = []
    t_start = None
    still_since = None
    progress, prev_s, laps = 0.0, None, 0
    t0 = time.time()
    _, p0, _, _ = car.get_world_transform()
    try:
        while time.time() - t0 < args.duration:
            ok, loc, rot, _ = car.get_world_transform()
            now = time.time()
            if not ok:
                time.sleep(1.0 / args.rate)
                continue
            x, y, yaw = loc[0], loc[1], rot[2]
            if t_start is None:
                if math.dist((x, y), p0[:2]) < 0.05:
                    time.sleep(1.0 / args.rate)
                    continue
                t_start = now
                print("Car is moving.")
            s, lat = ref.project(x, y)
            if prev_s is not None:
                ds = s - prev_s
                if ref.closed and ds < -ref.length / 2:
                    ds += ref.length
                    laps += 1
                    print(f"  lap {laps} complete at {now - t_start:.1f} s")
                elif ref.closed and ds > ref.length / 2:
                    ds -= ref.length
                progress += ds
            prev_s = s
            speed = 0.0
            if log:
                dt = now - log[-1][0]
                speed = math.dist((x, y), log[-1][1:3]) / max(dt, 1e-3)
            log.append((now, x, y, yaw, s, lat, speed))

            # finished: stopped for 2 s after moving
            if speed < 0.05 and now - t_start > 3.0:
                still_since = still_since or now
                if now - still_since > 2.0:
                    print("Car has stopped.")
                    break
            else:
                still_since = None
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass

    # cones knocked out of place
    hit = []
    cone = QLabsTrafficCone(qlabs)
    for i, c in enumerate(layout.cones):
        cone.actorNumber = i
        ok, loc, _, _ = cone.get_world_transform()
        if ok and math.dist(loc[:2], (c.x, c.y)) > 0.15:
            hit.append((c.x, c.y, c.kind))
    qlabs.close()

    if not log:
        sys.exit("The car never moved.")
    arr = np.array(log)
    t = arr[:, 0] - arr[0, 0]
    lat = arr[:, 5]
    dt = np.diff(arr[:, 0], prepend=arr[0, 0])
    outside = float(np.sum(dt[np.abs(lat) > half]))
    print("\n========== run summary ==========")
    print(f"layout            {layout.name}")
    print(f"time              {t[-1]:.1f} s")
    print(f"progress          {progress:.1f} m of path"
          + (f" ({laps} full laps)" if ref.closed else f" (path length {ref.length:.0f} m)"))
    print(f"top speed         {arr[:, 6].max():.1f} m/s")
    print(f"lateral error     mean {np.mean(np.abs(lat)):.2f} m, max {np.max(np.abs(lat)):.2f} m"
          f" (lane half width {half:.2f} m)")
    print(f"centre outside    {outside:.1f} s")
    print(f"cones displaced   {len(hit)}"
          + (f" ({sum(1 for h in hit if h[2] == ORANGE)} orange)" if hit else ""))
    if layout.name == "straight_line":
        start, finish = layout.extra["start_x"], layout.extra["finish_x"]
        xs = arr[:, 1]
        if xs.max() >= finish:
            t_a = np.interp(start, xs, arr[:, 0])
            t_b = np.interp(finish, xs, arr[:, 0])
            print(f"start->finish     {t_b - t_a:.2f} s")
        print(f"stopped at        x = {xs[-1]:.1f} m (cones end at x = {layout.extra['end_x']:.0f} m)")

    out_dir = os.path.join(ROOT, "runs")
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(out_dir, f"{layout.name}_{stamp}.csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "yaw", "path_s", "lateral_error", "speed"])
        for row, tt in zip(arr, t):
            w.writerow([f"{tt:.3f}"] + [f"{v:.4f}" for v in row[1:]])
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from layouts import plot

        fig, ax = plt.subplots(figsize=(9, 9))
        plot(layout, ax)
        sc = ax.scatter(arr[:, 1], arr[:, 2], c=arr[:, 6], s=4, cmap="viridis")
        plt.colorbar(sc, ax=ax, label="speed (m/s)", shrink=0.7)
        for hx, hy, _ in hit:
            ax.plot(hx, hy, "rx", ms=10, mew=2)
        cx = [c.x for c in layout.cones]
        cy = [c.y for c in layout.cones]
        ax.set_xlim(min(cx) - 8, max(cx) + 8)
        ax.set_ylim(min(cy) - 8, max(cy) + 8)
        png_path = csv_path.replace(".csv", ".png")
        fig.savefig(png_path, dpi=90, bbox_inches="tight")
        print(f"\nSaved {csv_path}\n      {png_path}")
    except ImportError:
        print(f"\nSaved {csv_path} (install matplotlib for a plot)")


if __name__ == "__main__":
    main()
