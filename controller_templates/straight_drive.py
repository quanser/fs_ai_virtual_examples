"""
STRAIGHT LINE (acceleration) template.

    python spawn_world/straight_line.py           # 1. build the world
    python controller_templates/straight_drive.py  # 2. drive

Goal: accelerate from the start gate, stay between the blue (left) and yellow
(right) cones, cross the finish gate 75 m later, then stop before the cones
run out (40 m braking zone).

Where your code goes
  The four functions below marked YOUR CODE are called every cycle by
  fsai/runner.py, which handles the car, the camera, the safety stop and the
  debug window. Each one has a working but deliberately naive placeholder,
  so the car drives from the first run. Replace them.

  1. perceive()  camera image -> cones on the ground (car frame)
  2. plan()      cones -> path to follow (points in the car frame)
  3. control()   path -> throttle and steering
  4. finished()  has the car crossed the finish line?

Car frame: x forward, y to the left, metres, origin at the car. The car
object gives car.speed (m/s), car.yaw_rate (rad/s), car.yaw (rad, integrated
since the start) and car.distance (m, odometry). See docs/vehicle_model.md
for the units and limits.
"""

from fsai import runner
from fsai.baseline import naive_path, point_at_distance, steer_towards

CAMERA = "csi"           # or "realsense"
TRACK_WIDTH = 3.0


# =============================================================================
# YOUR CODE 1: perception
# Placeholder: the baseline colour detector and the calibrated ground
# projection. Ideas: better colour thresholds, a learned detector, the
# RealSense depth image, tracking cones from frame to frame.
# =============================================================================
def perceive(image, detector, projection, state):
    return projection.locate(detector.detect(image))


# =============================================================================
# YOUR CODE 2: path planning
# Placeholder: midpoints between blue and yellow cones, nothing remembered
# between frames. Ideas: fit the two boundaries, reject stray cones, keep the
# path from the previous frame and move it with the car's motion.
# =============================================================================
def plan(cones, car, state):
    return naive_path(cones, TRACK_WIDTH)


# =============================================================================
# YOUR CODE 3: control
# Placeholder: aim at the path point 6 m ahead, constant throttle (about
# 4 m/s). Ideas: a speed controller with a speed target, launch control,
# a lookahead that grows with speed, late braking.
# Return (throttle, steering in rad, point aimed at or None).
# =============================================================================
def control(path, car, state):
    target = point_at_distance(path, 6.0)
    steering = steer_towards(target) if target else 0.0
    throttle = 0.06
    return throttle, steering, target


# =============================================================================
# YOUR CODE 4: event logic
# Placeholder: odometry only, assuming the finish is 78 m from the start
# pose. Ideas: detect the orange finish gate in the camera, then brake as
# late as the braking zone allows.
# Return True once the car should brake to a stop.
# =============================================================================
def finished(cones, car, state):
    return car.distance > 78.0


if __name__ == "__main__":
    args = runner.arguments(__doc__)
    runner.run("straight_drive", perceive, plan, control, finished,
               camera=CAMERA, no_window=args.no_window, record=args.record, timeout=60.0)
