# Assembly patterns

Mined from 248 library models (163 designs) on November 26, 2026 by `scripts/mine_patterns.py`. Only models that import with no errors and at least 70% of their parts connected are used. Pins, axles and bushes count as fasteners. A joint is two other parts held together by fasteners, by a direct connection or by meshing gears. A neighborhood is a motor, hub, sensor, wheel, gear or turntable with two of the parts joined to it. The orientation gives whether the x and z axes of the second part are parallel (par) or perpendicular (perp) to the first part's.

The general tables group parts into families: straight, thin, L, T, H and bent beams, frames, connector blocks, pins, 3L pins, axle pins, axles and bushes, and medium or large motors. Gears, wheels, sensors and other parts keep their own names. The exact tables use catalog part names.

Several sources carry copies of the same robot, so models whose part lists overlap by 80% or more count as one design. Designs counts the designs a pattern appears in, not counting the CrispStrobe models, which may be generated. A pattern needs 3 such designs to be listed. CrispStrobe gives the count in those models, and Uses counts every occurrence. Each file is cut from the smallest model that has the pattern.

## General neighborhoods

| Pattern | Designs | CrispStrobe | Uses | File | Check |
|---|---:|---:|---:|---|---|
| medium motor with frame via 3x pin and straight beam via 2x pin | 4 | 0 | 8 | [medium-motor-with-frame-via-3x-pin-and-straight-beam-via-2x-pin.tdl.yaml](general/neighborhoods/medium-motor-with-frame-via-3x-pin-and-straight-beam-via-2x-pin.tdl.yaml) | valid |
| hub with medium motor via 2x pin and medium motor via 2x pin | 4 | 0 | 4 | [hub-with-medium-motor-via-2x-pin-and-medium-motor-via-2x-pin.tdl.yaml](general/neighborhoods/hub-with-medium-motor-via-2x-pin-and-medium-motor-via-2x-pin.tdl.yaml) | valid |
| large motor with straight beam via 2x pin and straight beam via 2x pin | 3 | 0 | 22 | [large-motor-with-straight-beam-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml](general/neighborhoods/large-motor-with-straight-beam-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml) | valid |
| hub with straight beam via 2x pin and straight beam via 2x pin | 3 | 0 | 16 | [hub-with-straight-beam-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml](general/neighborhoods/hub-with-straight-beam-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml) | valid |
| hub with straight beam via 2x 3L pin and straight beam via 2x pin | 3 | 0 | 6 | [hub-with-straight-beam-via-2x-3l-pin-and-straight-beam-via-2x-pin.tdl.yaml](general/neighborhoods/hub-with-straight-beam-via-2x-3l-pin-and-straight-beam-via-2x-pin.tdl.yaml) | valid |
| medium motor with frame via 3x pin and hub via 2x pin | 3 | 0 | 6 | [medium-motor-with-frame-via-3x-pin-and-hub-via-2x-pin.tdl.yaml](general/neighborhoods/medium-motor-with-frame-via-3x-pin-and-hub-via-2x-pin.tdl.yaml) | valid |
| medium motor with hub via 2x pin and straight beam via 2x pin | 3 | 0 | 6 | [medium-motor-with-hub-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml](general/neighborhoods/medium-motor-with-hub-via-2x-pin-and-straight-beam-via-2x-pin.tdl.yaml) | valid |
| medium motor with gear-12-double-bevel via axle and pin-connector-3-4pins via 2x direct | 3 | 0 | 5 | [medium-motor-with-gear-12-double-bevel-via-axle-and-pin-connector-3-4pins-via-2x.tdl.yaml](general/neighborhoods/medium-motor-with-gear-12-double-bevel-via-axle-and-pin-connector-3-4pins-via-2x.tdl.yaml) | valid |

## General joints

| Pattern | Designs | CrispStrobe | Uses | File | Check |
|---|---:|---:|---:|---|---|
| straight beam to straight beam with 2x 3L pin, x-par z-par | 12 | 32 | 353 | [straight-beam-to-straight-beam-with-2x-3l-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-2x-3l-pin-x-par-z-par.tdl.yaml) | valid |
| straight beam to straight beam with 2x pin, x-par z-par | 7 | 57 | 557 | [straight-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml) | valid |
| L beam to straight beam with 2x pin, x-par z-par | 7 | 4 | 75 | [l-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml](general/joints/l-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml) | valid |
| pin-connector-3-4pins to straight beam with 2x direct, x-par z-perp | 7 | 0 | 26 | [pin-connector-3-4pins-to-straight-beam-with-2x-direct-x-par-z-perp.tdl.yaml](general/joints/pin-connector-3-4pins-to-straight-beam-with-2x-direct-x-par-z-perp.tdl.yaml) | valid |
| straight beam to straight beam with 3L pin, x-perp z-perp | 6 | 74 | 1602 | [straight-beam-to-straight-beam-with-3l-pin-x-perp-z-perp.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-3l-pin-x-perp-z-perp.tdl.yaml) | valid |
| frame to straight beam with pin, x-perp z-perp | 6 | 2 | 49 | [frame-to-straight-beam-with-pin-x-perp-z-perp.tdl.yaml](general/joints/frame-to-straight-beam-with-pin-x-perp-z-perp.tdl.yaml) | valid |
| straight beam to straight beam with pin, x-skew z-skew | 5 | 28 | 146 | [straight-beam-to-straight-beam-with-pin-x-skew-z-skew.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-pin-x-skew-z-skew.tdl.yaml) | valid |
| straight beam to straight beam with axle, x-par z-par | 5 | 4 | 40 | [straight-beam-to-straight-beam-with-axle-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-axle-x-par-z-par.tdl.yaml) | valid |
| pin-connector-bent-4pins to straight beam with 2x direct, x-par z-perp | 5 | 0 | 8 | [pin-connector-bent-4pins-to-straight-beam-with-2x-direct-x-par-z-perp.tdl.yaml](general/joints/pin-connector-bent-4pins-to-straight-beam-with-2x-direct-x-par-z-perp.tdl.yaml) | valid |
| H beam to straight beam with 2x 3L pin, x-perp z-par | 4 | 4 | 19 | [h-beam-to-straight-beam-with-2x-3l-pin-x-perp-z-par.tdl.yaml](general/joints/h-beam-to-straight-beam-with-2x-3l-pin-x-perp-z-par.tdl.yaml) | valid |
| frame to straight beam with pin, x-par z-perp | 4 | 0 | 19 | [frame-to-straight-beam-with-pin-x-par-z-perp.tdl.yaml](general/joints/frame-to-straight-beam-with-pin-x-par-z-perp.tdl.yaml) | valid |
| frame to straight beam with 2x 3L pin, x-par z-par | 4 | 1 | 13 | [frame-to-straight-beam-with-2x-3l-pin-x-par-z-par.tdl.yaml](general/joints/frame-to-straight-beam-with-2x-3l-pin-x-par-z-par.tdl.yaml) | valid |
| connector block to straight beam with 2x pin, x-perp z-par | 4 | 0 | 12 | [connector-block-to-straight-beam-with-2x-pin-x-perp-z-par.tdl.yaml](general/joints/connector-block-to-straight-beam-with-2x-pin-x-perp-z-par.tdl.yaml) | valid |
| hub to straight beam with 2x pin, x-perp z-perp | 4 | 0 | 11 | [hub-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/hub-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| H beam to ball-19 with direct, x-par z-par | 4 | 2 | 10 | [h-beam-to-ball-19-with-direct-x-par-z-par.tdl.yaml](general/joints/h-beam-to-ball-19-with-direct-x-par-z-par.tdl.yaml) | valid |
| frame to medium motor with 3x pin, x-perp z-perp | 4 | 0 | 8 | [frame-to-medium-motor-with-3x-pin-x-perp-z-perp.tdl.yaml](general/joints/frame-to-medium-motor-with-3x-pin-x-perp-z-perp.tdl.yaml) | valid |
| hub to medium motor with 2x pin, x-perp z-par | 4 | 0 | 8 | [hub-to-medium-motor-with-2x-pin-x-perp-z-par.tdl.yaml](general/joints/hub-to-medium-motor-with-2x-pin-x-perp-z-par.tdl.yaml) | valid |
| straight beam to straight beam with pin, x-perp z-perp | 3 | 91 | 1956 | [straight-beam-to-straight-beam-with-pin-x-perp-z-perp.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-pin-x-perp-z-perp.tdl.yaml) | valid |
| straight beam to straight beam with 3L pin, x-par z-par | 3 | 35 | 314 | [straight-beam-to-straight-beam-with-3l-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-3l-pin-x-par-z-par.tdl.yaml) | valid |
| medium motor to straight beam with 2x pin, x-perp z-perp | 3 | 53 | 269 | [medium-motor-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/medium-motor-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| straight beam to straight beam with pin, x-par z-par | 3 | 15 | 125 | [straight-beam-to-straight-beam-with-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-pin-x-par-z-par.tdl.yaml) | valid |
| frame to straight beam with 2x pin, x-perp z-perp | 3 | 6 | 81 | [frame-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/frame-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| medium motor to straight beam with 2x pin, x-perp z-par | 3 | 10 | 78 | [medium-motor-to-straight-beam-with-2x-pin-x-perp-z-par.tdl.yaml](general/joints/medium-motor-to-straight-beam-with-2x-pin-x-perp-z-par.tdl.yaml) | valid |
| straight beam to straight beam with 4x 3L pin, x-par z-par | 3 | 4 | 29 | [straight-beam-to-straight-beam-with-4x-3l-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-4x-3l-pin-x-par-z-par.tdl.yaml) | valid |
| medium motor to wheel-56 with axle, x-perp z-perp | 3 | 5 | 22 | [medium-motor-to-wheel-56-with-axle-x-perp-z-perp.tdl.yaml](general/joints/medium-motor-to-wheel-56-with-axle-x-perp-z-perp.tdl.yaml) | valid |
| L beam to straight beam with axle, x-perp z-perp | 3 | 0 | 16 | [l-beam-to-straight-beam-with-axle-x-perp-z-perp.tdl.yaml](general/joints/l-beam-to-straight-beam-with-axle-x-perp-z-perp.tdl.yaml) | valid |
| L beam to straight beam with axle, x-par z-par | 3 | 0 | 14 | [l-beam-to-straight-beam-with-axle-x-par-z-par.tdl.yaml](general/joints/l-beam-to-straight-beam-with-axle-x-par-z-par.tdl.yaml) | valid |
| ldraw:64782 to straight beam with 2x pin, x-perp z-perp | 3 | 0 | 11 | [ldraw-64782-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/ldraw-64782-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| pin-connector-3-4pins to straight beam with direct, x-perp z-perp | 3 | 0 | 10 | [pin-connector-3-4pins-to-straight-beam-with-direct-x-perp-z-perp.tdl.yaml](general/joints/pin-connector-3-4pins-to-straight-beam-with-direct-x-perp-z-perp.tdl.yaml) | valid |
| T beam to straight beam with 2x 3L pin, x-perp z-perp | 3 | 0 | 9 | [t-beam-to-straight-beam-with-2x-3l-pin-x-perp-z-perp.tdl.yaml](general/joints/t-beam-to-straight-beam-with-2x-3l-pin-x-perp-z-perp.tdl.yaml) | valid |
| T beam to straight beam with 2x pin, x-par z-par | 3 | 0 | 9 | [t-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml](general/joints/t-beam-to-straight-beam-with-2x-pin-x-par-z-par.tdl.yaml) | valid |
| straight beam to straight beam with axle + 2x pin, x-par z-par | 3 | 0 | 8 | [straight-beam-to-straight-beam-with-axle-2x-pin-x-par-z-par.tdl.yaml](general/joints/straight-beam-to-straight-beam-with-axle-2x-pin-x-par-z-par.tdl.yaml) | valid |
| axle-joiner to axle-joiner with axle, x-par z-par | 3 | 0 | 7 | [axle-joiner-to-axle-joiner-with-axle-x-par-z-par.tdl.yaml](general/joints/axle-joiner-to-axle-joiner-with-axle-x-par-z-par.tdl.yaml) | valid |
| frame to straight beam with 2x 3L pin, x-perp z-perp | 3 | 0 | 7 | [frame-to-straight-beam-with-2x-3l-pin-x-perp-z-perp.tdl.yaml](general/joints/frame-to-straight-beam-with-2x-3l-pin-x-perp-z-perp.tdl.yaml) | valid |
| ldraw:32556 to straight beam with direct, x-perp z-par | 3 | 0 | 7 | [ldraw-32556-to-straight-beam-with-direct-x-perp-z-par.tdl.yaml](general/joints/ldraw-32556-to-straight-beam-with-direct-x-perp-z-par.tdl.yaml) | valid |
| pin-connector-3-4pins to straight beam with 2x pin, x-perp z-perp | 3 | 0 | 7 | [pin-connector-3-4pins-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/pin-connector-3-4pins-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| cable-clip to straight beam with axle pin, x-perp z-perp | 3 | 0 | 6 | [cable-clip-to-straight-beam-with-axle-pin-x-perp-z-perp.tdl.yaml](general/joints/cable-clip-to-straight-beam-with-axle-pin-x-perp-z-perp.tdl.yaml) | valid |
| large motor to straight beam with 2x pin, x-perp z-perp | 3 | 0 | 6 | [large-motor-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/large-motor-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| L beam to frame with 2x pin, x-par z-par | 3 | 0 | 5 | [l-beam-to-frame-with-2x-pin-x-par-z-par.tdl.yaml](general/joints/l-beam-to-frame-with-2x-pin-x-par-z-par.tdl.yaml) | valid |
| medium motor to pin-connector-3-4pins with 2x direct, x-perp z-perp | 3 | 0 | 5 | [medium-motor-to-pin-connector-3-4pins-with-2x-direct-x-perp-z-perp.tdl.yaml](general/joints/medium-motor-to-pin-connector-3-4pins-with-2x-direct-x-perp-z-perp.tdl.yaml) | valid |
| ldraw:37316 to straight beam with 2x pin, x-perp z-perp | 3 | 1 | 4 | [ldraw-37316-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml](general/joints/ldraw-37316-to-straight-beam-with-2x-pin-x-perp-z-perp.tdl.yaml) | valid |
| ldraw:32556 to straight beam with direct, x-perp z-skew | 3 | 0 | 3 | [ldraw-32556-to-straight-beam-with-direct-x-perp-z-skew.tdl.yaml](general/joints/ldraw-32556-to-straight-beam-with-direct-x-perp-z-skew.tdl.yaml) | valid |

## Exact neighborhoods

| Pattern | Designs | CrispStrobe | Uses | File | Check |
|---|---:|---:|---:|---|---|
| spike-hub with beam-9 via 2x pin-friction-2 and beam-9 via 2x pin-friction-2 | 3 | 0 | 16 | [spike-hub-with-beam-9-via-2x-pin-friction-2-and-beam-9-via-2x-pin-friction-2.tdl.yaml](exact/neighborhoods/spike-hub-with-beam-9-via-2x-pin-friction-2-and-beam-9-via-2x-pin-friction-2.tdl.yaml) | valid |
| spike-medium-motor with beam-15 via 2x pin-friction and frame-7x11 via 3x pin-friction | 3 | 0 | 6 | [spike-medium-motor-with-beam-15-via-2x-pin-friction-and-frame-7x11-via-3x-pin-fr.tdl.yaml](exact/neighborhoods/spike-medium-motor-with-beam-15-via-2x-pin-friction-and-frame-7x11-via-3x-pin-fr.tdl.yaml) | valid |
| spike-medium-motor with beam-15 via 2x pin-friction and spike-hub via 2x pin-friction | 3 | 0 | 6 | [spike-medium-motor-with-beam-15-via-2x-pin-friction-and-spike-hub-via-2x-pin-fri.tdl.yaml](exact/neighborhoods/spike-medium-motor-with-beam-15-via-2x-pin-friction-and-spike-hub-via-2x-pin-fri.tdl.yaml) | valid |
| spike-medium-motor with frame-7x11 via 3x pin-friction and spike-hub via 2x pin-friction | 3 | 0 | 6 | [spike-medium-motor-with-frame-7x11-via-3x-pin-friction-and-spike-hub-via-2x-pin-.tdl.yaml](exact/neighborhoods/spike-medium-motor-with-frame-7x11-via-3x-pin-friction-and-spike-hub-via-2x-pin-.tdl.yaml) | valid |
| spike-medium-motor with gear-12-double-bevel via axle-2 and pin-connector-3-4pins via 2x direct | 3 | 0 | 5 | [spike-medium-motor-with-gear-12-double-bevel-via-axle-2-and-pin-connector-3-4pin.tdl.yaml](exact/neighborhoods/spike-medium-motor-with-gear-12-double-bevel-via-axle-2-and-pin-connector-3-4pin.tdl.yaml) | valid |
| spike-hub with spike-medium-motor via 2x pin-friction and spike-medium-motor via 2x pin-friction | 3 | 0 | 3 | [spike-hub-with-spike-medium-motor-via-2x-pin-friction-and-spike-medium-motor-via.tdl.yaml](exact/neighborhoods/spike-hub-with-spike-medium-motor-via-2x-pin-friction-and-spike-medium-motor-via.tdl.yaml) | valid |

## Exact joints

| Pattern | Designs | CrispStrobe | Uses | File | Check |
|---|---:|---:|---:|---|---|
| beam-5 to beam-5 with 2x pin-3-friction, x-par z-par | 4 | 5 | 38 | [beam-5-to-beam-5-with-2x-pin-3-friction-x-par-z-par.tdl.yaml](exact/joints/beam-5-to-beam-5-with-2x-pin-3-friction-x-par-z-par.tdl.yaml) | valid |
| beam-3 to pin-connector-3-4pins with 2x direct, x-par z-perp | 4 | 0 | 11 | [beam-3-to-pin-connector-3-4pins-with-2x-direct-x-par-z-perp.tdl.yaml](exact/joints/beam-3-to-pin-connector-3-4pins-with-2x-direct-x-par-z-perp.tdl.yaml) | valid |
| ball-19 to beam-H-3x5-ball-socket with direct, x-par z-par | 4 | 2 | 10 | [ball-19-to-beam-h-3x5-ball-socket-with-direct-x-par-z-par.tdl.yaml](exact/joints/ball-19-to-beam-h-3x5-ball-socket-with-direct-x-par-z-par.tdl.yaml) | valid |
| beam-15 to pin-connector-3-4pins with 2x direct, x-par z-perp | 4 | 0 | 8 | [beam-15-to-pin-connector-3-4pins-with-2x-direct-x-par-z-perp.tdl.yaml](exact/joints/beam-15-to-pin-connector-3-4pins-with-2x-direct-x-par-z-perp.tdl.yaml) | valid |
| frame-7x11 to spike-medium-motor with 3x pin-friction, x-perp z-perp | 4 | 0 | 8 | [frame-7x11-to-spike-medium-motor-with-3x-pin-friction-x-perp-z-perp.tdl.yaml](exact/joints/frame-7x11-to-spike-medium-motor-with-3x-pin-friction-x-perp-z-perp.tdl.yaml) | valid |
| beam-15 to spike-medium-motor with 2x pin-friction, x-perp z-par | 3 | 5 | 48 | [beam-15-to-spike-medium-motor-with-2x-pin-friction-x-perp-z-par.tdl.yaml](exact/joints/beam-15-to-spike-medium-motor-with-2x-pin-friction-x-perp-z-par.tdl.yaml) | valid |
| beam-9 to beam-9 with 2x pin-3-friction, x-par z-par | 3 | 1 | 14 | [beam-9-to-beam-9-with-2x-pin-3-friction-x-par-z-par.tdl.yaml](exact/joints/beam-9-to-beam-9-with-2x-pin-3-friction-x-par-z-par.tdl.yaml) | valid |
| beam-9 to spike-hub with 2x pin-friction-2, x-perp z-perp | 3 | 0 | 10 | [beam-9-to-spike-hub-with-2x-pin-friction-2-x-perp-z-perp.tdl.yaml](exact/joints/beam-9-to-spike-hub-with-2x-pin-friction-2-x-perp-z-perp.tdl.yaml) | valid |
| beam-3 to beam-T-3x3 with 2x pin-3-friction, x-perp z-perp | 3 | 0 | 9 | [beam-3-to-beam-t-3x3-with-2x-pin-3-friction-x-perp-z-perp.tdl.yaml](exact/joints/beam-3-to-beam-t-3x3-with-2x-pin-3-friction-x-perp-z-perp.tdl.yaml) | valid |
| beam-11 to beam-11 with 2x pin-3-friction, x-par z-par | 3 | 0 | 6 | [beam-11-to-beam-11-with-2x-pin-3-friction-x-par-z-par.tdl.yaml](exact/joints/beam-11-to-beam-11-with-2x-pin-3-friction-x-par-z-par.tdl.yaml) | valid |
| spike-hub to spike-medium-motor with 2x pin-friction, x-perp z-par | 3 | 0 | 6 | [spike-hub-to-spike-medium-motor-with-2x-pin-friction-x-perp-z-par.tdl.yaml](exact/joints/spike-hub-to-spike-medium-motor-with-2x-pin-friction-x-perp-z-par.tdl.yaml) | valid |
| spike-medium-motor to wheel-56 with axle-3, x-perp z-perp | 3 | 0 | 6 | [spike-medium-motor-to-wheel-56-with-axle-3-x-perp-z-perp.tdl.yaml](exact/joints/spike-medium-motor-to-wheel-56-with-axle-3-x-perp-z-perp.tdl.yaml) | valid |
| beam-11 to ldraw:64782 with 2x pin-friction, x-perp z-perp | 3 | 0 | 5 | [beam-11-to-ldraw-64782-with-2x-pin-friction-x-perp-z-perp.tdl.yaml](exact/joints/beam-11-to-ldraw-64782-with-2x-pin-friction-x-perp-z-perp.tdl.yaml) | valid |
| beam-5 to beam-H-3x5-ball-socket with 2x pin-3-friction, x-perp z-par | 3 | 0 | 5 | [beam-5-to-beam-h-3x5-ball-socket-with-2x-pin-3-friction-x-perp-z-par.tdl.yaml](exact/joints/beam-5-to-beam-h-3x5-ball-socket-with-2x-pin-3-friction-x-perp-z-par.tdl.yaml) | valid |
| pin-connector-3-4pins to spike-medium-motor with 2x direct, x-perp z-perp | 3 | 0 | 5 | [pin-connector-3-4pins-to-spike-medium-motor-with-2x-direct-x-perp-z-perp.tdl.yaml](exact/joints/pin-connector-3-4pins-to-spike-medium-motor-with-2x-direct-x-perp-z-perp.tdl.yaml) | valid |
| beam-5 to ldraw:32556 with direct, x-perp z-par | 3 | 0 | 4 | [beam-5-to-ldraw-32556-with-direct-x-perp-z-par.tdl.yaml](exact/joints/beam-5-to-ldraw-32556-with-direct-x-perp-z-par.tdl.yaml) | valid |
| beam-7 to beam-7 with 2x pin-3-friction, x-par z-par | 3 | 0 | 4 | [beam-7-to-beam-7-with-2x-pin-3-friction-x-par-z-par.tdl.yaml](exact/joints/beam-7-to-beam-7-with-2x-pin-3-friction-x-par-z-par.tdl.yaml) | valid |
