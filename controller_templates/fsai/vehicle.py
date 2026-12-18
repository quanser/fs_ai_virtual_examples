"""
Access to the QCar 2: a forward camera, motor/steering commands and the IMU.

    with QCar2Interface() as car:
        img = car.read_camera()
        car.read()                 # updates car.speed and car.yaw_rate
        car.write(throttle, steering)

On exit (normal end, Ctrl+C or an exception) the car is always commanded to
stop and the hardware handles are released. The real-time model started by
the spawn script keeps running, so you can rerun a controller right away;
rerun the spawn script to put the car back on the start line.
"""

from __future__ import annotations

import builtins
import time

import numpy as np

# Steering limit enforced by the QCar 2 driver (radians at the front wheels)
MAX_STEERING = 0.6
# Throttle limit enforced by the QCar driver (PWM duty cycle)
MAX_THROTTLE = 0.3

# From the QLabs QCar 2 documentation (see docs/vehicle_model.md):
# virtual distances and speeds are 10x those of the physical QCar 2, and the
# encoder speed is reported at the physical car's scale.
SPEED_SCALE = 10.0
# QCar 2 wheelbase: 0.256 m on the physical car, so 2.56 m in the world.
WHEELBASE = 2.56


def _import_pal_qcar():
    """Import pal.products.qcar without the interactive car-type question.

    For a virtual car, importing pal.products.qcar asks "QCar1 or QCar2?" on
    the console. These templates are for the QCar 2, so answer "2" for it.
    """
    real_input = builtins.input
    builtins.input = lambda *args, **kwargs: "2"
    try:
        from pal.products import qcar
    finally:
        builtins.input = real_input
    return qcar


class QCar2Interface:
    def __init__(self, camera: str = "realsense"):
        """camera: "realsense" (RGB, 640x480) or "csi" (front CSI, 820x410)."""
        qcar = _import_pal_qcar()
        self.camera_name = camera
        self.car = qcar.QCar(readMode=0)
        if camera == "csi":
            self.camera = qcar.QCarCameras(enableFront=True)
        elif camera == "realsense":
            self.camera = qcar.QCarRealSense(mode="RGB")
        else:
            raise ValueError(f"unknown camera {camera!r}")
        self.speed = 0.0      # world m/s, from the motor encoder
        self.yaw_rate = 0.0   # rad/s from the gyroscope, + = turning left
        self.distance = 0.0   # world metres driven since start (odometry)
        self.yaw = 0.0        # rad turned since start (integrated gyro)
        self._last_read = None

    # ---- sensors -------------------------------------------------------------

    def read_camera(self):
        """Latest camera frame (BGR) or None if there is no image yet."""
        if self.camera_name == "csi":
            self.camera.readAll()
            img = self.camera.csiFront.imageData
        else:
            self.camera.read_RGB()
            img = self.camera.imageBufferRGB
        if img is None or img.size == 0:
            return None
        return img

    def read(self) -> float:
        """Read speed and yaw rate, update odometry. Returns dt (s)."""
        self.car.read()
        now = time.time()
        dt = 0.0 if self._last_read is None else now - self._last_read
        self._last_read = now
        self.speed = float(self.car.motorTach) * SPEED_SCALE
        self.yaw_rate = float(self.car.gyroscope[2])
        self.distance += self.speed * dt
        self.yaw += self.yaw_rate * dt
        return dt

    # ---- actuators -------------------------------------------------------------

    def write(self, throttle: float, steering: float) -> None:
        """throttle: -0.3..0.3 (PWM), steering: radians, + = left."""
        self.car.write(throttle=float(np.clip(throttle, -MAX_THROTTLE, MAX_THROTTLE)),
                       steering=float(np.clip(steering, -MAX_STEERING, MAX_STEERING)))

    def stop(self, duration: float = 0.5) -> None:
        end = time.time() + duration
        while time.time() < end:
            self.car.write(throttle=0.0, steering=0.0)
            time.sleep(0.02)

    # ---- context manager -------------------------------------------------

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        finally:
            self.car.terminate()
            self.camera.terminate()
        return False
