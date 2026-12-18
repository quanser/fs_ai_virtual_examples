# The virtual QCar 2

Values from the QLabs QCar 2 library documentation:
<https://qlabs.quanserdocs.com/en/latest/Objects/qcar2_library.html>

## Scale

Distances of the QCar 2 in its virtual environment are 10 times larger than
on the physical system: a QCar 2 spawned at scale 1 (as in these worlds) is
the size of a full-scale automobile. Multiply physical QCar locations and
speeds by 10 to get full-scale values. All layouts, distances and speeds in
this repository are in these full-scale (world) units.

## Body frame and wheelbase

The body frame is on the ground plane, centred between the front and rear
axles. x points forward, y to the left, z up.

| Component  | x (m) | y (m) | z (m) |
|------------|-------|-------|-------|
| CG         | -0.11 | 0.029 | 0.814 |
| Front axle | 1.30  | 0     | 0.31  |
| Rear axle  | -1.30 | 0     | 0.31  |
| CSI front  | 1.83  | 0     | 1.10  |
| CSI left   | 0.12  | 0.33  | 1.10  |
| CSI rear   | -1.52 | 0     | 1.10  |
| CSI right  | 0.12  | -0.53 | 1.10  |
| IMU        | 0.11  | 0     | 0.89  |
| RealSense  | 0.95  | 0.32  | 1.72  |
| RPLIDAR    | -0.12 | 0     | 1.93  |

The QCar 2 wheelbase is 0.256 m on the physical car, so 2.56 m in the world.

The RealSense position is measured from the front face of the camera, at the
RGB sensor.

## Cameras

| Camera                                 | Resolution |
|----------------------------------------|------------|
| CSI cameras (front, left, rear, right) | 820x410    |
| RealSense RGB and depth                | 640x480    |

The templates use the front CSI camera by default. Their ground projection
(pixel to position on the ground) comes from a calibration made in QLabs,
stored in `controller_templates/fsai/camera_calibration_*.json`; rebuild it
with `python tools/calibrate_camera.py --camera csi` (or `realsense`).

## More detail

For the transformation matrices between the body frame and the sensor
frames, see the QCar 2 system hardware user manual
(`src/user_manuals/qcar2/user_manual_system_hardware.pdf` in the resources
zip linked from the QLabs documentation).
