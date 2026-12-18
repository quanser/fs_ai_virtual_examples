"""
QLabs helpers shared by the spawn_world scripts.

A spawn script does four things:
    1. stops any QCar 2 real-time model that is still running,
    2. clears everything previously spawned in the QLabs open world,
    3. spawns the ground, the cones and the QCar 2,
    4. starts the QCar 2 real-time model so the controller templates can
       read the car's sensors and command it.

Run a spawn script again at any time to reset the car to the start.
"""

from __future__ import annotations

import math
import os
import sys
import time
from typing import Iterable, Tuple

from qvl.basic_shape import QLabsBasicShape
from qvl.free_camera import QLabsFreeCamera
from qvl.qcar2 import QLabsQCar2
from qvl.qlabs import QuanserInteractiveLabs
from qvl.real_time import QLabsRealTime
from qvl.traffic_cone import QLabsTrafficCone

from layouts import BLUE, ORANGE, YELLOW, Cone, Layout

# The real-time model looks for the QCar 2 with this actor number.
QCAR_ACTOR_NUMBER = 0

# Cone appearance. configuration 2 = small cone, 3 = tall cone (see the QLabs
# traffic cone documentation). Slot 0 is the body, slot 1 the stripe.
CONE_STYLE = {
    BLUE:   dict(configuration=2, body=(0.0, 0.15, 1.0), stripe=(1.0, 1.0, 1.0)),
    YELLOW: dict(configuration=2, body=(1.0, 0.85, 0.0), stripe=(0.05, 0.05, 0.05)),
    # a deep red-orange: lighter oranges render close to yellow in QLabs
    ORANGE: dict(configuration=3, body=(1.0, 0.02, 0.0), stripe=(1.0, 1.0, 1.0)),
}
GROUND_COLOR = (0.08, 0.08, 0.09)

# Where spawn scripts record the layout they built (read by tools/run_monitor.py)
CURRENT_LAYOUT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "current_layout.json")


def _rtmodel_path() -> str:
    """Path of the QCar 2 real-time model (needs the RTMODELS_DIR variable)."""
    try:
        import pal.resources.rtmodels as rtmodels
        return rtmodels.QCAR2
    except KeyError:
        sys.exit("RTMODELS_DIR is not set. Install the Quanser SDK / QLabs "
                 "resources so the QCar 2 real-time model can be found.")


class World:
    """Thin wrapper around a QLabs connection."""

    def __init__(self, host: str = "localhost"):
        self.qlabs = QuanserInteractiveLabs()
        print(f"Connecting to QLabs on {host} ...")
        if not self.qlabs.open(host):
            sys.exit("Could not connect to QLabs. Open QLabs, load the "
                     "'Plane' open world for the QCar 2, then run this again.")
        self.qcar = None

    # ---- world management -------------------------------------------------

    def reset(self) -> None:
        """Stop the QCar 2 model and delete everything previously spawned."""
        stop_qcar_model()
        self.qlabs.destroy_all_spawned_actors()

    def add_ground(self, x_min: float, x_max: float, y_min: float, y_max: float,
                   margin: float = 20.0) -> None:
        """A flat dark surface under the track, so cones stand out."""
        ground = QLabsBasicShape(self.qlabs)
        ground.spawn_id(
            actorNumber=0,
            location=[(x_min + x_max) / 2, (y_min + y_max) / 2, 0.005],
            rotation=[0, 0, 0],
            scale=[x_max - x_min + 2 * margin, y_max - y_min + 2 * margin, 0.01],
            configuration=QLabsBasicShape.SHAPE_CUBE,
        )
        ground.set_material_properties(color=list(GROUND_COLOR), roughness=1.0,
                                       metallic=False)

    def add_cones(self, cones: Iterable[Cone]) -> int:
        """Spawn cones. Cone i gets actor number i, so tools/run_monitor.py
        can check afterwards which cones were knocked over."""
        count = 0
        for i, cone in enumerate(cones):
            style = CONE_STYLE[cone.kind]
            actor = QLabsTrafficCone(self.qlabs)
            actor.spawn_id(actorNumber=i, location=[cone.x, cone.y, 0.01],
                           configuration=style["configuration"])
            actor.set_material_properties(materialSlot=0, color=list(style["body"]),
                                          roughness=0.6, metallic=False)
            # matte stripe: a shiny black stripe reflects the sky and looks blue
            actor.set_material_properties(materialSlot=1, color=list(style["stripe"]),
                                          roughness=1.0, metallic=False)
            count += 1
        return count

    def add_qcar(self, x: float, y: float, yaw: float) -> QLabsQCar2:
        self.qcar = QLabsQCar2(self.qlabs)
        status = self.qcar.spawn_id(actorNumber=QCAR_ACTOR_NUMBER,
                                    location=[x, y, 0.05], rotation=[0, 0, yaw])
        if status != 0:
            sys.exit(f"Could not spawn the QCar 2 (status {status}).")
        return self.qcar

    # ---- what the person at the screen sees ------------------------------

    def view_chase(self) -> None:
        """Follow the car from behind (scroll wheel zooms in QLabs)."""
        if self.qcar is not None:
            self.qcar.possess(QLabsQCar2.CAMERA_TRAILING)

    def view_overhead(self, x: float, y: float, height: float) -> None:
        """Look straight down on the whole layout."""
        cam = QLabsFreeCamera(self.qlabs)
        cam.spawn_id(actorNumber=0, location=[x, y, height],
                     rotation=[0, math.pi / 2, 0])
        cam.possess()

    def close(self) -> None:
        self.qlabs.close()


def start_qcar_model() -> None:
    """Start the QCar 2 real-time model (gives the car its sensors/actuators)."""
    QLabsRealTime().start_real_time_model(_rtmodel_path(),
                                          actorNumber=QCAR_ACTOR_NUMBER)


def stop_qcar_model() -> None:
    QLabsRealTime().terminate_real_time_model(_rtmodel_path())
    time.sleep(1.0)


def bounds(layout: Layout) -> Tuple[float, float, float, float]:
    xs = [c.x for c in layout.cones] + [layout.start_pose[0]]
    ys = [c.y for c in layout.cones] + [layout.start_pose[1]]
    return min(xs), max(xs), min(ys), max(ys)


def build(layout: Layout, host: str = "localhost", view: str = "chase") -> None:
    """Build a layout in QLabs and start the QCar 2 model."""
    world = World(host)
    print("Clearing the world ...")
    world.reset()

    x0, x1, y0, y1 = bounds(layout)
    world.add_ground(x0, x1, y0, y1)
    n = world.add_cones(layout.cones)
    print(f"Spawned {n} cones.")

    sx, sy, syaw = layout.start_pose
    world.add_qcar(sx, sy, syaw)
    if view == "overhead":
        span = max(x1 - x0, y1 - y0)
        world.view_overhead((x0 + x1) / 2, (y0 + y1) / 2, 1.1 * span)
    else:
        world.view_chase()
    world.close()

    layout.save(CURRENT_LAYOUT_FILE)
    print("Starting the QCar 2 real-time model ...")
    start_qcar_model()
    time.sleep(2.0)
    print(f"\n{layout.name} is ready. {layout.notes}")
    print("Now run the matching script in controller_templates/.")


def common_arguments(parser) -> None:
    parser.add_argument("--host", default="localhost",
                        help="machine running QLabs (default: localhost)")
    parser.add_argument("--view", choices=("chase", "overhead"), default="chase",
                        help="camera shown in the QLabs window")
    parser.add_argument("--track-width", type=float, default=3.0,
                        help="distance between the blue and yellow cones (m)")
