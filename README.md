# FS-AI QCar 2 practice environments

Practice environments for the Formula Student AI dynamic events, built in
Quanser Interactive Labs (QLabs) with the QCar 2, plus controller templates
that show where your own code goes for each event.

![Track drive world, chase view at the start line](docs/images/track_drive_start.png)

| Event          | World script                     | Controller template                        |
|----------------|----------------------------------|--------------------------------------------|
| Straight line  | `spawn_world/straight_line.py`   | `controller_templates/straight_drive.py`    |
| Track drive    | `spawn_world/track_drive.py`     | `controller_templates/track_drive.py`       |
| Figure 8       | `spawn_world/figure_8.py`        | `controller_templates/figure8_drive.py`     |

The worlds are the main part of this repository. The controller templates are
not solutions: they handle the car, the camera and safety, and leave clearly
marked functions for your perception, planning, control and event logic. Each
of those functions has a deliberately naive placeholder so the car moves on
the first run (see [Writing your controller](#writing-your-controller)).

## Repository layout

```
getting_started/
    drive_in_a_circle.py  the smallest complete program: start here
spawn_world/            build the worlds in QLabs
    layouts.py          cone layouts as pure geometry (no QLabs needed)
    world.py            spawns ground, cones and the QCar 2, starts the car model
    straight_line.py    \
    track_drive.py       > one script per event
    figure_8.py         /
controller_templates/    one template per event: put your code here
    fsai/               shared code: car access, baseline cone detection,
                        ground projection, naive placeholders, control loop,
                        debug window
tools/
    run_monitor.py      scores a run from QLabs ground truth
    calibrate_camera.py rebuilds the camera ground-projection calibration
    capture_docs_images.py  regenerates the pictures in docs/images
docs/
    images/             pictures used by the documentation
    challenges.md       the three events as built here
    vehicle_model.md    QCar 2 scale, dimensions and sensors (from the QLabs docs)
```

## Configure your PC for QLabs

Before using this repository, set up your computer with the Quanser Academic
Resources. Follow the
[Computer Setup guide](https://github.com/quanser/Quanser_Academic_Resources/blob/dev-windows/docs/pc_setup.md)
and the scripts in the
[`1_setup` folder](https://github.com/quanser/Quanser_Academic_Resources/tree/dev-windows/1_setup).
In short, on Windows:

1. Install Quanser Interactive Labs (QLabs) and a standalone Python 3.11 to
   3.14 installer (with "Add Python to PATH" selected).
2. Run `step_1_check_requirements.bat` to confirm what is installed.
3. Run `configure_python.bat`. It installs `quanser-api` and the Python
   requirements, and sets the `QAL_DIR`, `RTMODELS_DIR` and `PYTHONPATH`
   environment variables that make `qvl`, `pal` and the QLabs real-time
   models available.
4. Restart the computer.

The guide is the reference for these steps; check it for the current
supported versions.

## Setup

1. Complete [Configure your PC for QLabs](#configure-your-pc-for-qlabs). After
   it, `import qvl` and `import pal` work in Python and `RTMODELS_DIR` points
   to the folder the spawn scripts start the QCar 2 model from.
2. Open QLabs and choose the **Plane** open world for the QCar 2.
3. Install the remaining packages:

   ```
   python -m pip install -r requirements.txt
   ```

Tested with Python 3.12, numpy 2.5, OpenCV 5.1 and matplotlib 3.11 on
Windows 11.

## Getting started

Start with one short program that drives the QCar 2 in a circle:

```
python getting_started/drive_in_a_circle.py
```

It builds an empty world, starts the car, drives for 30 s with a fixed
throttle and steering angle while printing the speed, yaw rate, distance and
heading once per second, then stops the car. Change `THROTTLE` and `STEERING`
at the top of the file and run it again to see how the car responds. The
loop it uses (read the sensors, send commands, stop safely at the end) is
the same one the event templates are built on.

## Quick start: the events

Terminal 1, build a world (this clears anything already spawned in QLabs):

```
python spawn_world/track_drive.py
```

Terminal 2 (optional), start the monitor before the car moves:

```
python tools/run_monitor.py
```

Terminal 1, drive:

```
python controller_templates/track_drive.py
```

Run the spawn script again at any time to put the car back on the start
line. Press `q` or `Esc` in the debug window to stop the car.

Useful options:

* World scripts: `--view overhead` for a top-down camera, `--track-width`,
  and event-specific options (`--length`, `--braking-zone`, `--inner-radius`,
  `--cone-spacing`). Run with `--help` for the full list.
* Controller templates: `--no-window` to run without the debug window,
  `--record run.mp4` to save the debug view.
* `python spawn_world/layouts.py` plots all three layouts without QLabs.

## The worlds

All three follow the FS cone conventions: blue cones on the left of the
driving direction, yellow on the right, tall orange cones for start, finish
and timing lines. The track is 3 m wide. See
[docs/challenges.md](docs/challenges.md) for the exact geometry.

| Straight line | Track drive | Figure 8 |
|---|---|---|
| ![Straight line](docs/images/straight_line_start.png) | ![Track drive from above](docs/images/track_drive_overhead.png) | ![Figure 8 from above](docs/images/figure_8_overhead.png) |

Each spawn script also writes `spawn_world/current_layout.json` with the cone
positions, start pose and reference path, which the run monitor uses.

### World scale

The QCar 2 is a 1/10-scale car, but in QLabs distances are 10 times larger
than on the physical car, so it is the size of a full-scale automobile and
the cones are full-size FS cones. Everything in this repository (layouts,
speeds, distances, controller settings) is in these **world** metres. The
car's encoder reports speed at the physical car's scale, so `fsai/vehicle.py`
multiplies it by 10. See [docs/vehicle_model.md](docs/vehicle_model.md) for
the dimensions and sensor positions published in the QLabs documentation.

## The run monitor

`tools/run_monitor.py` reads the car's true pose from QLabs, which a
controller is not allowed to use, and reports when the car has stopped:
elapsed time, progress and laps along the reference path, lateral error,
time with the car's centre outside the lane, and cones knocked out of place.
A CSV log and a top-down plot of the run are saved in `runs/`.

## Documentation images

The pictures in `docs/images/` are taken in QLabs with a free camera:

```
python tools/capture_docs_images.py
```

It rebuilds each world (clearing QLabs first), so run a spawn script again
before driving. Rerun it after changing a layout to keep the docs current.

## Writing your controller

Each template in `controller_templates/` has four functions marked
`YOUR CODE`. The control loop in `fsai/runner.py` calls them every cycle:

| Function     | Input                        | Output                                    |
|--------------|------------------------------|-------------------------------------------|
| `perceive()` | camera image                 | cones on the ground, in the car frame     |
| `plan()`     | cones, car state             | path to follow, as points in the car frame |
| `control()`  | path, car state              | throttle, steering (rad), point aimed at  |
| `finished()` | cones, car state             | `True` when the car should stop           |

Car frame: x forward, y to the left, in metres. All four functions also get
`state`, a dictionary kept between cycles for anything your code needs to
remember. The car object provides `speed`, `yaw_rate`, `yaw` (integrated
heading) and `distance` (odometry).

The runner takes care of the rest:

* reading the QCar 2 and the front camera (`fsai/vehicle.py`),
* braking to a stop when `finished()` returns `True`, when no path has been
  planned for 1 s, or after a timeout,
* the debug window and `--record` videos (`fsai/viz.py`).

![Debug view of the track drive template at the start line](docs/images/track_drive_car_view.png)

The debug window shows the front camera with the detected cones (left) and,
from above, the cones in the car frame, the path returned by `plan()` (green)
and the point `control()` aims at (red circle) (right).

### What is provided

* **Cone detection** (`fsai/perception.py`): a baseline HSV colour detector
  tuned for the QLabs lighting. It works in these worlds but is simple: you
  may want to replace it.
* **Ground projection** (`fsai/camera.py`): pixel to car-frame position on
  the ground, from a calibration measured in QLabs. The front CSI camera
  (820x410) is the default; the RealSense colour camera also works
  (`CAMERA = "realsense"` at the top of each template). Rebuild the
  calibration with `tools/calibrate_camera.py`.
* **Naive placeholders** (`fsai/baseline.py`): midpoints between blue and
  yellow cones as the path, steering towards a point a few metres ahead,
  constant throttle, and odometry for the end of the event.

### What the placeholders do

They are there so you can see the data flow, not to solve the events.
Measured in QLabs with `tools/run_monitor.py`:

| Event         | Placeholder behaviour |
|---------------|-----------------------|
| Straight line | About 4 m/s, stops by odometry at 78 m. No finish-gate detection, no launch or braking strategy. |
| Track drive   | About 3 m/s, completes 2 laps in about 175 s, stopping by odometry because the lap length is hard-coded. No lap counting, no speed control. |
| Figure 8      | Loses the path at the crossing after about 40 m and stops. The circle selection and lap sequence are left to you. |

### Notes on the virtual QCar 2

* Importing `pal.products.qcar` on a virtual car asks interactively whether
  it is a QCar 1 or QCar 2. `fsai/vehicle.py` answers the question so the
  templates can start without input.
* The driver limits steering to +/-0.6 rad and throttle to 0.3.

## License

Copyright (C) 2026, Quanser Consulting Inc. Licensed under the BSD 3-Clause
License: see [LICENSE](LICENSE). You may use, modify and redistribute this
code, including in your team's own software, as long as you keep the
copyright notice and do not use Quanser's name to endorse or promote your
work without permission.

The license covers the code, data and images in this repository. The Quanser
libraries it uses (`qvl`, `pal`, `quanser-api`) are not part of this
repository and are distributed under their own terms.
