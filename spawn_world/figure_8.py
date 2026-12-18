"""
Spawn the FIGURE 8 (skidpad) challenge in QLabs.

    python spawn_world/figure_8.py
    python spawn_world/figure_8.py --inner-radius 9 --view overhead

Then run:  python controller_templates/figure8_drive.py
"""

import argparse

import layouts
import world


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    world.common_arguments(parser)
    parser.add_argument("--inner-radius", type=float, default=7.625,
                        help="radius of the inner cone circles (m)")
    args = parser.parse_args()

    layout = layouts.figure_8(inner_radius=args.inner_radius,
                              track_width=args.track_width)
    world.build(layout, host=args.host, view=args.view)


if __name__ == "__main__":
    main()
