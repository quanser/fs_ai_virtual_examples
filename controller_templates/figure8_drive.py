"""
FIGURE 8 (skidpad) template.

    python spawn_world/figure_8.py                 # 1. build the world
    python controller_templates/figure8_drive.py    # 2. drive

Goal: drive in along the entry lane, do two laps of the RIGHT circle
(clockwise), two laps of the LEFT circle (counter-clockwise), then leave
along the exit lane and stop after the exit gate. See docs/challenges.md for
the geometry: unlike the track drive, the layout is known in advance.

Where your code goes
  The four functions below marked YOUR CODE are called every cycle by
  fsai/runner.py, which handles the car, the camera, the safety stop and the
  debug window. Each one has a working but deliberately naive placeholder,
  so the car drives from the first run. Replace them.

  1. perceive()  camera image -> cones on the ground (car frame)
  2. plan()      cones -> path to follow (points in the car frame)
  3. control()   path -> throttle and steering
  4. finished()  is the event over?

  The placeholders do NOT solve this event: following the midpoints of the
  visible cones does not tell the car which circle to take at the crossing,
  or when to change circles. That decision logic is the main thing to add.

Car frame: x forward, y to the left, metres, origin at the car. The car
object gives car.speed (m/s), car.yaw_rate (rad/s), car.yaw (rad, integrated
since the start) and car.distance (m, odometry). See docs/vehicle_model.md
for the units and limits.
"""

import math

from fsai import runner
from fsai.baseline import naive_path, point_at_distance, steer_towards

CAMERA = "csi"           # or "realsense"
TRACK_WIDTH = 3.0
CIRCLE_RADIUS = 9.125    # centreline radius of both circles (from the rules)


# =============================================================================
# YOUR CODE 1: perception
# Placeholder: the baseline colour detector and the calibrated ground
# projection.
# =============================================================================
def perceive(image, detector, projection, state):
    return projection.locate(detector.detect(image))


# =============================================================================
# YOUR CODE 2: path planning
# Placeholder: midpoints between blue and yellow cones. Near the crossing
# the cones of both circles and of the straight lanes are in view at once,
# so this path is ambiguous there. Ideas: keep track of which phase you are
# in (entry, right laps, left laps, exit), fit the known circle geometry to
# the cones, count laps from the heading (car.yaw) or from the crossing.
# =============================================================================
def plan(cones, car, state):
    return naive_path(cones, TRACK_WIDTH)


# =============================================================================
# YOUR CODE 3: control
# Placeholder: aim at the path point 5 m ahead, constant throttle (about
# 3 m/s). Ideas: a speed controller, a steering feedforward for the known
# circle radius, a yaw-rate loop with the gyroscope.
# Return (throttle, steering in rad, point aimed at or None).
# =============================================================================
def control(path, car, state):
    target = point_at_distance(path, 5.0)
    steering = steer_towards(target) if target else 0.0
    throttle = 0.05
    return throttle, steering, target


# =============================================================================
# YOUR CODE 4: event logic
# Placeholder: stops after roughly the length of the full event (22 m entry,
# four laps of the centreline circle, 19 m to the exit gate). Ideas: a phase
# sequence driven by laps counted from the heading, then detect the orange
# exit gate.
# Return True once the car should brake to a stop.
# =============================================================================
def finished(cones, car, state):
    return car.distance > 22.0 + 4 * 2 * math.pi * CIRCLE_RADIUS + 19.0


if __name__ == "__main__":
    args = runner.arguments(__doc__)
    runner.run("figure8_drive", perceive, plan, control, finished,
               camera=CAMERA, no_window=args.no_window, record=args.record, timeout=150.0)
