"""
Spawn the STRAIGHT LINE (acceleration) challenge in QLabs.

    python spawn_world/straight_line.py
    python spawn_world/straight_line.py --length 100 --track-width 4

Then run:  python controller_templates/straight_drive.py
"""

import argparse

import layouts
import world


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    world.common_arguments(parser)
    parser.add_argument("--length", type=float, default=75.0,
                        help="start gate to finish gate (m)")
    parser.add_argument("--braking-zone", type=float, default=40.0,
                        help="lane length after the finish gate (m)")
    args = parser.parse_args()

    layout = layouts.straight_line(length=args.length,
                                   braking_zone=args.braking_zone,
                                   track_width=args.track_width)
    world.build(layout, host=args.host, view=args.view)


if __name__ == "__main__":
    main()
