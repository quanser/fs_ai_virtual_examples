"""
GETTING STARTED: drive the QCar 2 in a circle.

    python getting_started/drive_in_a_circle.py

This is the smallest complete program for the virtual QCar 2. It shows the
three things every controller in this repository is built on:

    1. Build a world in QLabs and start the car's real-time model.
    2. Read the car's sensors (speed, yaw rate) every cycle.
    3. Send throttle and steering commands, then stop the car safely.

The car drives with a fixed throttle and a fixed steering angle, so it goes
round in a circle, and prints what it measures once per second. Try changing
THROTTLE and STEERING and see how the circle changes. When this makes sense,
move on to the templates in controller_templates/, which add the camera,
cone detection and a debug window.

Before running: open QLabs with the Plane open world for the QCar 2, and see
the Setup section of the README.
"""

import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "spawn_world"))
sys.path.insert(0, os.path.join(ROOT, "controller_templates"))

import world  # noqa: E402  (spawn_world/world.py)
from fsai.vehicle import QCar2Interface  # noqa: E402

THROTTLE = 0.05      # PWM duty cycle, -0.3 to 0.3 (positive drives forward)
STEERING = 0.3       # front wheel angle in radians, -0.6 to 0.6 (positive = left)
DURATION = 30.0      # seconds of driving


def build_world():
    """An empty patch of ground with the QCar 2 at the origin, facing +x."""
    w = world.World()
    w.reset()                                  # clear whatever was spawned before
    w.add_ground(-25, 25, -10, 30)
    w.add_qcar(0.0, 0.0, 0.0)
    w.view_overhead(0.0, 8.0, 45.0)            # watch from above in QLabs
    w.close()
    world.start_qcar_model()                   # gives the car its sensors and motors
    time.sleep(2.0)


def main():
    print("Building the world ...")
    build_world()

    print(f"Driving for {DURATION:.0f} s with throttle {THROTTLE} "
          f"and steering {STEERING} rad. Ctrl+C stops the car.")
    # The `with` block makes sure the car is stopped and released at the end,
    # even if the program is interrupted.
    with QCar2Interface(camera="csi") as car:
        start = time.time()
        last_print = 0.0
        while time.time() - start < DURATION:
            car.read()                          # 2. sensors
            car.write(THROTTLE, STEERING)       # 3. commands

            if time.time() - last_print >= 1.0:
                last_print = time.time()
                print(f"t {time.time() - start:5.1f} s | "
                      f"speed {car.speed:4.1f} m/s | "
                      f"yaw rate {car.yaw_rate:+.2f} rad/s | "
                      f"distance {car.distance:6.1f} m | "
                      f"heading {math.degrees(car.yaw):7.1f} deg")
            time.sleep(0.01)
    print("Stopped. Run a spawn_world script to set up an event.")


if __name__ == "__main__":
    main()
