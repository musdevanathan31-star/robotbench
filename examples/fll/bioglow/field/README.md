# BIOGLOW robot game field

This folder holds the FIRST LEGO League Challenge BIOGLOW (2026-27) field: the table, the mat, the launch and home areas, the 16 mission model files and where each one sits on the mat. It follows the environment format planned in `docs/virtual-environment.md`.

| File | What it holds |
|---|---|
| `environment.yaml` | Table and wall sizes, mat image and size, launch and home areas, model poses, docks, start variations and match rules |
| `models/` | One TDL file per mission model |
| `make_field.py` | Builds `field.tdl.yaml` and `field-top.png` from `environment.yaml` |
| `field.tdl.yaml` | Every model placed on the mat in one TDL file (generated) |
| `field-top.png` | Top view of the table at 1 pixel per mm (generated) |
| `fit_poses.py` | Fits a model's pose to FIRST's wireframe sheet |
| `library-requests.md` | Library work needed before a robot can run on the field |

![Top view of the field](field-top.png)

## Table and mat

The numbers come from FIRST's table building instructions and the wireframe sheet.

- The inside of the border walls is 2362 x 1143 mm. The walls are 38 mm thick and 64 mm high, on a 2438 x 1219 mm board.
- The mat is 2000 x 1143 mm. It lies against the south wall, centered east to west, which leaves 181 mm of bare table on each side. The rulebook gives this strip as about 171 mm.
- Each launch area is a quarter circle of radius 483 mm in a south corner of the mat. Home is the launch area plus the strip of table beside the mat on that side.

## Coordinates

Positions are in millimeters from the mat's south-west corner, the corner inside the red launch area. x runs east along the south wall, and y runs north.

A model's pose `at: [x, y, heading]` puts the model's TDL origin at (x, y). At heading 0 the model's LDraw +X points east, +Z points north and -Y points up. Heading turns counterclockwise seen from above.

`field.tdl.yaml` uses the same origin in LDraw units and axes: +X east, +Z north, -Y up, and the mat surface at Y = 0. Each model comes in with `use ... pose`.

## Mission models

The models come from the `martijas/fll-sim` project, which rebuilt each mission model from FIRST's building instructions as an LDraw file. This repository imported them into TDL in `examples/library/github-martijas--fll-sim/`, and `models/` copies those imports. Every model except M05 places all its parts where the LDraw file has them, within 1 LDU. In M01, two round tiles sit 12 LDU off.

The M05 import moves 63 of its 77 parts, because some axles sit at 36.87 degrees in axle holes and some linkage loops don't close. `models/m05.tdl.yaml` places every part where the LDraw file has it instead, and it has no joints until the import is fixed.

The fll-sim repository states no license, and the mission models are FIRST and LEGO designs, so keep this folder private.

M13, M14 and M15 are interchangeable models. The three docks (farm, city and mine) have the same outline, and the team chooses which model sits on which dock. `environment.yaml` gives each dock's pose and each model's offset on a dock. The default setup puts M13 on the mine dock, M14 on the farm dock and M15 on the city dock, as in the team videos that `../handouts/` follows. To draw another dock setup, run:

```
uv run python examples/fll/bioglow/field/make_field.py --docks farm=m15,city=m13,mine=m14
```

## How the poses were found

Page 2 of FIRST's wireframe sheet prints the outline of each model's base and its Dual Lock squares. `fit_poses.py` takes the outline of each model's parts that touch the floor and searches positions and headings for the closest match to the printed lines. `fit_mm` in `environment.yaml` is the mean distance between the two, from 0.1 mm (M10 spider habitat) to 5.0 mm (M03). Headings within half a degree of a multiple of 45 were rounded to it.

A base with a symmetric outline fits the wireframe equally well at more than one heading. M11's base is a square set at 45 degrees, and its four headings score between 1.7 and 2.2 mm. Its heading of 315 comes from FIRST's setup photo, which matches `technik render models/m11.tdl.yaml --view iso` and looks north at the model. M01, M06-07 and M08-09 also match their photos. M03, M05, M12, the M12 post and the three docks haven't been checked against photos, so one of them may be turned 180 degrees.

fll-sim's own poses can't be reused. That project maps LDraw X to west, which draws every model as its mirror image, so its fitted headings fit the mirrored outlines. You can see this on the M01 survey stand, whose orange axle points north-east in fll-sim's layout and south-west in FIRST's setup photo.

The spider habitat in M10 stands on two Dual Lock squares, and the rest of its floor outline isn't printed. Its pose was fitted to the squares alone:

```
uv run --with pypdfium2 python examples/fll/bioglow/field/fit_poses.py models/m10b.tdl.yaml --near 1039,720 --window 30 --u-below -80
```

## Rebuilding

```
uv run python examples/fll/bioglow/field/make_field.py
```

The top view takes about a minute to draw, and `--no-image` writes only `field.tdl.yaml`.

`technik render` and `technik validate` read `field.tdl.yaml`, but loading the whole field didn't finish in 25 minutes, while each model loads alone in under 2 seconds. A field file with a few models loads in seconds and places every part within 0.001 LDU of its pose. `library-requests.md` lists this and the other library work the field needs. Each model also carries the overlap and loop errors of its import (see `technik validate models/m08-09.tdl.yaml`).

## Not done yet

The library can't run a robot on this field yet. These parts are missing:

- A loader that reads `environment.yaml` and builds the table, walls, mat and models in the physics world and in the studio.
- Collision shapes for the walls and the mission models, Dual Lock mounts and loose pieces. The loose pieces (M04 leaves and katydid, M02 seeds and others) are parts inside the model files and aren't marked as loose.
- Joint names and scoring conditions for each mission.
- Joints for M05, from a fixed import.
