"""
Spawn the TRACK DRIVE (closed circuit) challenge in QLabs.

    python spawn_world/track_drive.py
    python spawn_world/track_drive.py --track-width 4 --view overhead

To design your own circuit, edit TRACK_CONTROL_POINTS in layouts.py and
preview it with:  python spawn_world/layouts.py

Then run:  python controller_templates/track_drive.py
"""

import argparse

import layouts
import world


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    world.common_arguments(parser)
    parser.add_argument("--cone-spacing", type=float, default=3.0,
                        help="distance between cones along each edge (m)")
    args = parser.parse_args()

    layout = layouts.track_drive(track_width=args.track_width,
                                 cone_spacing=args.cone_spacing)
    world.build(layout, host=args.host, view=args.view)


if __name__ == "__main__":
    main()
