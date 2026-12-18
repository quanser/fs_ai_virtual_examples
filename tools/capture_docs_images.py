"""
Capture the documentation images in docs/images/ from QLabs.

    python tools/capture_docs_images.py                 # all worlds
    python tools/capture_docs_images.py --only figure_8

For each world this builds the layout (it clears the QLabs world first),
takes pictures with a QLabs free camera, and for the track also saves what
the car's own camera sees with the templates' baseline cone detection
drawn on top. Rerun it after changing a layout so the docs stay current.
"""

import argparse
import math
import os
import sys
import time

import cv2 as cv
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "spawn_world"))
sys.path.insert(0, os.path.join(ROOT, "controller_templates"))

import layouts  # noqa: E402
import world as W  # noqa: E402
from qvl.free_camera import QLabsFreeCamera  # noqa: E402

OUT_DIR = os.path.join(ROOT, "docs", "images")
WIDTH, HEIGHT = 1600, 900
FOV = 60.0                 # horizontal field of view, degrees
CAMERA_ACTOR = 20


def look_at(eye, target):
    """QLabs rotation [roll, pitch, yaw] for a camera at eye looking at target."""
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))  # positive pitch looks down
    return [0.0, pitch, yaw]


def overhead_height(x0, x1, y0, y1, margin=1.15):
    """Height that fits the box in a straight-down view."""
    half_h = math.radians(FOV) / 2
    half_v = math.atan(math.tan(half_h) * HEIGHT / WIDTH)
    # image right = world -y and image up = world +x when looking down with yaw 0,
    # so the layout's y extent spans the image width
    return margin * max((y1 - y0) / 2 / math.tan(half_h), (x1 - x0) / 2 / math.tan(half_v))


class Photographer:
    def __init__(self, qlabs):
        self.cam = QLabsFreeCamera(qlabs)
        self.cam.spawn_id(actorNumber=CAMERA_ACTOR, location=[0, 0, 50],
                          rotation=[0, math.pi / 2, 0])
        self.cam.set_camera_properties(fieldOfView=int(FOV), depthOfField=False,
                                       aperture=2.3, focusDistance=10.0)
        self.cam.set_image_capture_resolution(WIDTH, HEIGHT)

    def shot(self, name, location, rotation):
        self.cam.set_transform(location=list(location), rotation=list(rotation))
        time.sleep(1.0)              # let the view and lighting settle
        img = None
        for _ in range(3):           # the first frame can be stale
            ok, img = self.cam.get_image()
            time.sleep(0.2)
        if not ok or img is None:
            print(f"  {name}: no image")
            return
        path = os.path.join(OUT_DIR, name + ".png")
        cv.imwrite(path, img)
        print(f"  saved {os.path.relpath(path, ROOT)}")

    def overhead(self, name, layout, yaw=0.0):
        """Straight down. yaw 0: +x up the image; yaw pi/2: +x to the right."""
        x0, x1, y0, y1 = W.bounds(layout)
        if abs(math.sin(yaw)) > 0.5:  # rotated 90 degrees: swap the extents
            x0, x1, y0, y1 = y0, y1, x0, x1
        h = overhead_height(x0, x1, y0, y1)
        cx, cy = (sum(W.bounds(layout)[:2]) / 2, sum(W.bounds(layout)[2:]) / 2)
        self.shot(name, (cx, cy, h), (0, math.pi / 2, yaw))

    def view(self, name, eye, target):
        self.shot(name, eye, look_at(eye, target))


def build(layout):
    w = W.World()
    w.reset()
    x0, x1, y0, y1 = W.bounds(layout)
    w.add_ground(x0, x1, y0, y1)
    w.add_cones(layout.cones)
    w.add_qcar(*layout.start_pose)
    layout.save(W.CURRENT_LAYOUT_FILE)
    return w


def car_view(name, layout):
    """What the car sees at the start, as drawn by the templates' debug window
    (baseline detector and placeholder path)."""
    from fsai.baseline import naive_path, point_at_distance
    from fsai.camera import GroundProjection
    from fsai.perception import ConeDetector
    from fsai.vehicle import QCar2Interface
    from fsai.viz import Dashboard

    W.start_qcar_model()
    time.sleep(2.0)
    detector, projection = ConeDetector(), GroundProjection("csi")
    with QCar2Interface(camera="csi") as car:
        img, cones = None, []
        for _ in range(30):
            car.read()
            car.write(0.0, 0.0)
            frame = car.read_camera()
            if frame is not None:
                img = frame
                cones = projection.locate(detector.detect(img))
            time.sleep(0.05)
    W.stop_qcar_model()
    if img is None:
        print(f"  {name}: no camera image")
        return
    path_points = naive_path(cones)
    target = point_at_distance(path_points, 5.0)
    panel = Dashboard(name, enabled=False, size=410).render(
        img, cones, path_points, target, [])
    out = os.path.join(OUT_DIR, name + ".png")
    cv.imwrite(out, panel)
    print(f"  saved {os.path.relpath(out, ROOT)}")


def straight_line():
    layout = layouts.straight_line()
    w = build(layout)
    p = Photographer(w.qlabs)
    p.view("straight_line_start", eye=(-14, 0, 5), target=(25, 0, 0))
    p.view("straight_line_braking_zone", eye=(60, 9, 9), target=(95, 0, 0))
    w.close()


def track_drive():
    layout = layouts.track_drive()
    w = build(layout)
    p = Photographer(w.qlabs)
    p.overhead("track_drive_overhead", layout, yaw=math.pi / 2)
    p.view("track_drive_start", eye=(-6, -1, 6), target=(20, 0, 0))
    w.close()
    car_view("track_drive_car_view", layout)


def figure_8():
    layout = layouts.figure_8()
    w = build(layout)
    p = Photographer(w.qlabs)
    p.overhead("figure_8_overhead", layout, yaw=math.pi / 2)
    p.view("figure_8_entry", eye=(-30, 0, 7), target=(0, 0, 0))
    p.view("figure_8_perspective", eye=(-30, -34, 22), target=(0, -1, 0))
    w.close()


WORLDS = {"straight_line": straight_line, "track_drive": track_drive, "figure_8": figure_8}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--only", choices=sorted(WORLDS))
    args = parser.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    for name, fn in WORLDS.items():
        if args.only in (None, name):
            print(name)
            fn()
    print("Done. Rerun a spawn_world script before driving.")


if __name__ == "__main__":
    main()
