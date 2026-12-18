"""
Measure a camera's pixel -> ground mapping in QLabs.

    python tools/calibrate_camera.py --camera csi
    python tools/calibrate_camera.py --camera realsense

WARNING: this clears the QLabs world. Rerun a spawn script afterwards.

How it works: the car is spawned at the origin, then one cone at a time is
placed at a known ground position in front of it. The cone's ground contact
pixel is found with the same detector the controllers use. Two models are
fitted to the pixel/ground pairs (see controller_templates/fsai/camera.py):
a homography and a polynomial model that tolerates lens distortion. The one
with the lower leave-one-out error is saved to
controller_templates/fsai/camera_calibration_<camera>.json.

Teams using a physical QCar 2 can do the same with real cones on a measured
grid in front of the car.
"""

import argparse
import json
import math
import os
import sys
import time

import cv2 as cv
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "spawn_world"))
sys.path.insert(0, os.path.join(ROOT, "controller_templates"))

import world  # noqa: E402
from qvl.traffic_cone import QLabsTrafficCone  # noqa: E402

from fsai.camera import calibration_file, poly_features  # noqa: E402
from fsai.perception import BLUE, ConeDetector  # noqa: E402
from fsai.vehicle import QCar2Interface  # noqa: E402

GRID_X = [4.0, 4.5, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.5, 13.0,
          15.0, 17.5, 20.0]
GRID_Y = [-10.0, -8.0, -6.5, -5.0, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0,
          3.0, 4.0, 5.0, 6.5, 8.0, 10.0]


def grab(car, frames=4):
    img = None
    for _ in range(frames):
        new = car.read_camera()
        if new is not None:
            img = new.copy()
        time.sleep(0.04)
    return img


def collect(camera):
    w = world.World()
    print("Clearing the world and spawning the car at the origin ...")
    w.reset()
    w.add_ground(-5, 30, -15, 15)
    qcar = w.add_qcar(0.0, 0.0, 0.0)
    world.start_qcar_model()
    time.sleep(4.0)
    _, loc, rot, _ = qcar.get_world_transform()
    cx, cy, cyaw = loc[0], loc[1], rot[2]

    detector = ConeDetector()
    style = world.CONE_STYLE[world.BLUE]
    pixels, ground = [], []
    with QCar2Interface(camera=camera) as car:
        grab(car, 10)
        h, wd = car.read_camera().shape[:2]
        for gx in GRID_X:
            for gy in GRID_Y:
                wx = cx + gx * math.cos(cyaw) - gy * math.sin(cyaw)
                wy = cy + gx * math.sin(cyaw) + gy * math.cos(cyaw)
                cone = QLabsTrafficCone(w.qlabs)
                cone.spawn(location=[wx, wy, 0.01], configuration=2)
                cone.set_material_properties(0, list(style["body"]), 0.6, False)
                cone.set_material_properties(1, list(style["stripe"]), 0.6, False)
                time.sleep(0.2)
                found = [c for c in detector.detect(grab(car)) if c.color == BLUE]
                cone.destroy()
                _, now, _, _ = qcar.get_world_transform()
                if math.dist(now[:2], loc[:2]) > 0.2:
                    sys.exit("The car moved during calibration (a cone probably "
                             "touched it). Increase the first GRID_X value.")
                if len(found) == 1:
                    pixels.append((found[0].u, found[0].v))
                    ground.append((gx, gy))
            print(f"  x = {gx:4.1f} m: {sum(1 for g in ground if g[0] == gx)} cones seen")
    w.close()
    return np.array(pixels, float), np.array(ground, float), (wd, h)


def fit_poly(px, gr, norm, degree):
    f = poly_features(px, norm, degree)
    a = np.linalg.lstsq(f, 1.0 / gr[:, 0], rcond=None)[0]
    b = np.linalg.lstsq(f, gr[:, 1] / gr[:, 0], rcond=None)[0]
    return a, b


def eval_poly(px, a, b, norm, degree):
    f = poly_features(px, norm, degree)
    x = 1.0 / (f @ a)
    return np.stack([x, (f @ b) * x], 1)


def loo_error(px, gr, fit, predict):
    """Leave-one-out ground error, relative to the distance of each cone."""
    errs = []
    for k in range(len(px)):
        keep = np.arange(len(px)) != k
        model = fit(px[keep], gr[keep])
        p = predict(px[k:k + 1], model)[0]
        errs.append(np.linalg.norm(p - gr[k]) / gr[k, 0])
    return np.array(errs)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera", choices=("csi", "realsense"), default="csi")
    args = parser.parse_args()

    px, gr, size = collect(args.camera)
    print(f"{len(px)} cones seen.")
    if len(px) < 20:
        sys.exit("Too few cones were seen to calibrate.")

    norm = [size[0] / 2, size[1] / 2, size[0] / 2, size[1] / 2]
    candidates = {
        "homography": (
            lambda p, g: cv.findHomography(p, g, 0)[0],
            lambda p, H: cv.perspectiveTransform(p.reshape(-1, 1, 2), H).reshape(-1, 2)),
    }
    for degree in (2, 3, 4):
        if len(px) > 3 * (degree + 1) * (degree + 2) / 2:
            candidates[f"poly{degree}"] = (
                lambda p, g, d=degree: fit_poly(p, g, norm, d),
                lambda p, m, d=degree: eval_poly(p, m[0], m[1], norm, d))

    best, best_err = None, np.inf
    for name, (fit, predict) in candidates.items():
        err = loo_error(px, gr, fit, predict)
        print(f"  {name:10s} leave-one-out error: median {100 * np.median(err):.1f}%"
              f", 90th percentile {100 * np.percentile(err, 90):.1f}% of distance")
        if np.median(err) < best_err:
            best, best_err = name, np.median(err)
    print(f"Using the {best} model.")

    data = {"camera": args.camera, "image_size": list(size),
            "x_range": [float(gr[:, 0].min()), float(gr[:, 0].max())]}
    if best == "homography":
        data.update(model="homography",
                    image_to_ground=candidates[best][0](px, gr).tolist())
    else:
        degree = int(best[-1])
        a, b = fit_poly(px, gr, norm, degree)
        data.update(model="poly", degree=degree, norm=norm,
                    inv_x=a.tolist(), y_over_x=b.tolist())
    data["samples"] = [{"pixel": p.tolist(), "ground": g.tolist()}
                       for p, g in zip(px, gr)]

    path = calibration_file(args.camera)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    print(f"Saved {path}")
    print("Rerun a spawn_world script before driving.")


if __name__ == "__main__":
    main()
