"""
The control loop shared by the templates. You normally do not need to change
this file: put your code in the functions of the template you are working on.

Every cycle the loop
    1. reads the car (speed, yaw rate, odometry) and the front camera,
    2. calls your perceive(), plan() and control() functions,
    3. asks your finished() function whether the event is over,
    4. brakes to a stop when the event is over, when no path has been
       planned for LOST_TIME seconds, or when TIMEOUT is reached,
    5. sends throttle and steering to the car and draws the debug window.

Your functions all receive `state`, a dictionary that is kept between
cycles. Use it for anything your code has to remember (lap count, previous
path, filter states, ...).
"""

from __future__ import annotations

import argparse
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .camera import GroundProjection
from .perception import Cone, ConeDetector
from .vehicle import QCar2Interface
from .viz import Dashboard

Point = Tuple[float, float]

LOST_TIME = 1.0        # s without a path before the car stops
BRAKE_THROTTLE = -0.05  # throttle used to brake to a stop
TIMEOUT = 180.0        # s, safety stop


def arguments(description: str) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=description,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-window", action="store_true", help="no debug window")
    parser.add_argument("--record", metavar="FILE.mp4", help="save the debug view to a video")
    return parser.parse_args()


def run(title: str,
        perceive: Callable[[object, ConeDetector, GroundProjection, Dict], List[Cone]],
        plan: Callable[[List[Cone], QCar2Interface, Dict], Sequence[Point]],
        control: Callable[[Sequence[Point], QCar2Interface, Dict],
                          Tuple[float, float, Optional[Point]]],
        finished: Callable[[List[Cone], QCar2Interface, Dict], bool],
        camera: str = "csi",
        no_window: bool = False,
        record: Optional[str] = None,
        timeout: float = TIMEOUT) -> None:
    detector = ConeDetector()
    projection = GroundProjection(camera)
    dash = Dashboard(title, enabled=not no_window, record=record)
    state: Dict = {}

    with QCar2Interface(camera=camera) as car:
        car.read()
        t0 = time.time()
        stop_reason = None
        last_path_time = t0
        last_print = 0.0
        while True:
            dt = car.read()
            state["dt"] = dt
            state["time"] = time.time() - t0
            img = car.read_camera()

            # ---- your code ------------------------------------------------
            cones = perceive(img, detector, projection, state) if img is not None else []
            path = plan(cones, car, state)
            throttle, steering, target = control(path, car, state)
            if stop_reason is None and finished(cones, car, state):
                stop_reason = "event finished"

            # ---- safety -----------------------------------------------------
            now = time.time()
            if path:
                last_path_time = now
            elif stop_reason is None and now - last_path_time > LOST_TIME:
                stop_reason = f"no path for {LOST_TIME:.0f} s"
            if stop_reason is None and now - t0 > timeout:
                stop_reason = "timeout"
            if stop_reason is not None:
                throttle = BRAKE_THROTTLE if car.speed > 0.5 else 0.0

            car.write(throttle, steering)

            status = [f"{title}  t {now - t0:5.1f} s  "
                      + (f"STOPPING: {stop_reason}" if stop_reason else "running"),
                      f"speed {car.speed:5.1f} m/s  distance {car.distance:6.1f} m  "
                      f"heading {car.yaw * 57.3:7.1f} deg",
                      f"throttle {throttle:+.3f}  steering {steering:+.3f} rad  "
                      f"cones {len(cones)}"]
            if not dash.show(img, cones, path, target, status):
                stop_reason = stop_reason or "stopped from the window"
                break
            if now - last_print > 1.0:
                print(" | ".join(status))
                last_print = now
            if stop_reason is not None and car.speed < 0.2:
                break
        print(f"Stopped ({stop_reason}) after {time.time() - t0:.1f} s, "
              f"{car.distance:.1f} m.")
    dash.close()
