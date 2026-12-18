# The three events

All distances are in QLabs world metres (see
[vehicle_model.md](vehicle_model.md) for the scale). The world origin is the
start of the event. +x points along the initial driving direction and +y to
the car's left. All geometry lives in `spawn_world/layouts.py`, and running
that file plots the layouts without QLabs.

Cone colours follow the FS rules:

| Cone             | Meaning                                   | QLabs cone          |
|------------------|-------------------------------------------|---------------------|
| Blue             | left boundary in the driving direction    | small cone, white stripe |
| Yellow           | right boundary in the driving direction   | small cone, black stripe |
| Orange (tall)    | start, finish and timing lines            | tall cone, white stripe  |

The orange cones are a deep red-orange. Lighter oranges render close to
yellow under the QLabs lighting.

## Straight line (acceleration)

```
python spawn_world/straight_line.py [--length 75] [--braking-zone 40] [--track-width 3]
```

* The car starts at x = -3, behind the start gate.
* Start gate: a pair of orange cones at x = 0, finish gate at x = 75.
* Braking zone: blue and yellow boundaries continue for another 40 m. The car
  has to stop before x = 115.
* Boundary cones every 5 m. 52 cones in total.

Task: cross the finish as fast as possible and stop inside the braking zone
without hitting cones.

![Straight line: the car behind the start gate](images/straight_line_start.png)

![Straight line: the finish gate and the braking zone after it](images/straight_line_braking_zone.png)

## Track drive (autocross / trackdrive)

```
python spawn_world/track_drive.py [--cone-spacing 3] [--track-width 3]
```

* Closed circuit, 248 m per lap. The centreline is a smooth curve through
  fixed control points, and the tightest corner has a radius of 6.8 m (the
  script refuses layouts with corners tighter than 6 m).
* Start/finish gate of orange cones at x = 10. The car starts at x = 4.
* Boundary cones about every 3 m. 168 cones in total.

Task: drive a set number of laps (the track template uses 2) and stop after the
finish gate.

![Track drive from above; the car starts at the bottom, driving to the right](images/track_drive_overhead.png)

![Track drive: the start/finish gate in front of the car](images/track_drive_start.png)

## Figure 8 (skidpad)

```
python spawn_world/figure_8.py [--inner-radius 7.625] [--track-width 3]
```

* Two circles that touch at the crossing at the origin. The inner radius is
  7.625 m and the centreline radius is 9.125 m, as in the FS skidpad.
* Right circle centre (0, -9.125): yellow inner boundary, blue outer.
  Left circle centre (0, +9.125): blue inner boundary, yellow outer.
* A straight entry lane comes in from x = -22 and a straight exit lane
  continues to x = 22. Orange gates at x = -19 and x = +19.
* Near the crossing, the cones of the outer circles are left out where they
  would sit inside the other circle or inside the straight lane, so the lane
  through the crossing is clear.

Order: enter, 2 laps of the right circle (clockwise), 2 laps of the left
circle (counter-clockwise), exit, stop after the exit gate.

![Figure 8 from above; the car enters from the left, the right circle is the lower one](images/figure_8_overhead.png)

![Figure 8: looking along the entry lane towards the crossing](images/figure_8_entry.png)

![Figure 8: three-quarter view with the car at the start](images/figure_8_perspective.png)

## Scoring with the run monitor

`tools/run_monitor.py` follows the reference path stored in
`spawn_world/current_layout.json` and reports:

* time, progress along the path and completed laps,
* mean and maximum lateral error from the path,
* time with the car's centre outside the lane,
* cones that moved more than 0.15 m (knocked over or pushed),
* for the straight line, the start-to-finish time and where the car stopped.

The monitor uses QLabs ground truth. A controller must only use the car's
own sensors.
