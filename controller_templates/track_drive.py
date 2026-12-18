"""
TRACK DRIVE template.

    python spawn_world/track_drive.py             # 1. build the world
    python controller_templates/track_drive.py     # 2. drive

Goal: drive LAPS laps of an unknown closed circuit marked by blue (left) and
yellow (right) cones, then stop after the start/finish gate (orange cones).

Where your code goes
  The four functions below marked YOUR CODE are called every cycle by
  fsai/runner.py, which handles the car, the camera, the safety stop and the
  debug window. Each one has a working but deliberately naive placeholder,
  so the car drives from the first run. Replace them.

  1. perceive()  camera image -> cones on the ground (car frame)
  2. plan()      cones -> path to follow (points in the car frame)
  3. control()   path -> throttle and steering
  4. finished()  have the laps been completed?

Car frame: x forward, y to the left, metres, origin at the car. The car
object gives car.speed (m/s), car.yaw_rate (rad/s), car.yaw (rad, integrated
since the start) and car.distance (m, odometry). See docs/vehicle_model.md
for the units and limits.
"""

from fsai import runner
from fsai.baseline import naive_path, point_at_distance, steer_towards

CAMERA = "csi"           # or "realsense"
TRACK_WIDTH = 3.0
LAPS = 2


# =============================================================================
# YOUR CODE 1: perception
# Placeholder: the baseline colour detector and the calibrated ground
# projection. Ideas: better colour thresholds, a learned detector, the
# RealSense depth image, tracking cones from frame to frame, building a map
# of the cones during the first lap.
# =============================================================================
def perceive(image, detector, projection, state):
    return projection.locate(detector.detect(image))


# =============================================================================
# YOUR CODE 2: path planning
# Placeholder: midpoints between blue and yellow cones, nothing remembered
# between frames. It struggles in tight corners, where cones of the other
# side of the track come into view. Ideas: fit the two boundaries, reject
# cones that do not belong to the current lane, keep the path from the
# previous frame and move it with the car's motion, plan a racing line once
# the track is mapped.
# =============================================================================
def plan(cones, car, state):
    return naive_path(cones, TRACK_WIDTH)


# =============================================================================
# YOUR CODE 3: control
# Placeholder: aim at the path point 5 m ahead, constant throttle (about
# 3 m/s). Ideas: a speed controller, slowing down for curvature, a lookahead
# that grows with speed, smoothing the steering.
# Return (throttle, steering in rad, point aimed at or None).
# =============================================================================
def control(path, car, state):
    target = point_at_distance(path, 5.0)
    steering = steer_towards(target) if target else 0.0
    throttle = 0.05
    return throttle, steering, target


# =============================================================================
# YOUR CODE 4: event logic
# Placeholder: assumes the lap length (248 m) is known, which it is not in a
# real event. Ideas: count passes through the orange start/finish gate, or
# recognise the start area from the cone map.
# Return True once the car should brake to a stop.
# =============================================================================
def finished(cones, car, state):
    return car.distance > LAPS * 248.0 + 6.0


if __name__ == "__main__":
    args = runner.arguments(__doc__)
    runner.run("track_drive", perceive, plan, control, finished,
               camera=CAMERA, no_window=args.no_window, record=args.record, timeout=240.0)
