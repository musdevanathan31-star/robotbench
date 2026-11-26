# BIOGLOW robot game field

The BIOGLOW (2026-27) field definition is `examples/environments/bioglow-2026/environment.yaml`, loaded with `technik.environment`. It holds the table, the mat, the home and launch areas, the 16 mission model files with their poses, the docks, the rules and the scoring. This folder holds the tools that built the poses and drew the field from it.

| File | What it holds |
|---|---|
| `make_field.py` | Builds `field.tdl.yaml` and `field-top.png` from the environment |
| `field.tdl.yaml` | Every model placed on the mat in one TDL file (generated) |
| `field-top.png` | Top view of the table at 1 pixel per mm (generated) |
| `fit_poses.py` | Fits a model's pose to FIRST's wireframe sheet |
| `library-requests.md` | Library work the field needed, as sent to the main session |
| `check_routes.py` (in `../handouts/`) | Checks every mission-page route against these models |

![Top view of the field](field-top.png)

## Table and mat

The numbers come from FIRST's table building instructions and the wireframe sheet.

- The inside of the border walls is 2362 x 1143 mm. The walls are 38 mm thick and 64 mm high, on a 2438 x 1219 mm board.
- The mat is 2000 x 1143 mm. It lies against the south wall, centered east to west, which leaves 181 mm of bare table on each side. The rulebook gives this strip as about 171 mm.
- Home is the launch area plus the strip of table beside the mat on that side.

## Coordinates

Positions are in millimeters from the mat's south-west corner, the corner inside the red launch area. x runs east along the south wall, and y runs north.

A model's pose `at: [x, y, heading]` puts the model's TDL origin at (x, y). At heading 0 the model's LDraw +X points east, +Z points north and -Y points up. Heading turns counterclockwise seen from above.

`field.tdl.yaml` uses the same origin in LDraw units and axes: +X east, +Z north, -Y up, and the mat surface at Y = 0. Each model comes in with `use ... pose`.

## Mission models

The models come from the `martijas/fll-sim` project, which rebuilt each mission model from FIRST's building instructions as an LDraw file. This repository imported them into TDL in `examples/library/github-martijas--fll-sim/`, and the environment's `models/` copies those imports. Every model except M05 places all its parts where the LDraw file has them, within 1 LDU. In M01, two round tiles sit 12 LDU off.

The M05 import moves 63 of its 77 parts, because some axles sit at 36.87 degrees in axle holes and some linkage loops don't close. `m05.tdl.yaml` places every part where the LDraw file has it instead, and it has no joints until the import is fixed.

The fll-sim repository states no license, and the mission models are FIRST and LEGO designs, so keep these folders private.

M13, M14 and M15 are interchangeable models. The three docks (farm, city and mine) have the same outline, and the team chooses which model sits on which dock. `make_field.py` draws the environment's default setup: M13 on the mine dock, M14 on the city dock and M15 on the farm dock. The team videos that `../handouts/` follows put M14 on the farm dock and M15 on the city dock. To draw that setup, run:

```
uv run python examples/fll/bioglow/field/make_field.py --docks mine=m13,farm=m14,city=m15
```

## How the poses were found

Page 2 of FIRST's wireframe sheet prints the outline of each model's base and its Dual Lock squares. `fit_poses.py` takes the outline of each model's parts that touch the floor and searches positions and headings for the closest match to the printed lines. The mean distance between the two runs from 0.1 mm (M10 spider habitat) to 5.0 mm (M03). Headings within half a degree of a multiple of 45 were rounded to it.

A base with a symmetric outline fits the wireframe equally well at more than one heading. M11's base is a square set at 45 degrees, and its four headings score between 1.7 and 2.2 mm. Its heading of 315 comes from FIRST's setup photo, which matches `technik render m11.tdl.yaml --view iso` and looks north at the model, and the team's M11 video confirms it. M01, M03, M06-07 and M08-09 also match their photos. M05 was first fitted at heading 180, where its root reaches 16 mm past the north wall. Heading 0 fits the wireframe better (1.8 mm against 2.6 mm) and matches the photo, so the environment uses 0. The tree in M12 has a round base, and only headings within 5 degrees of 265 fit its Dual Lock squares. The M12 post and the three docks fit 2 to 6 times worse when turned 180 degrees, so the wireframe settles them.

fll-sim's own poses can't be reused. That project maps LDraw X to west, which draws every model as its mirror image, so its fitted headings fit the mirrored outlines. You can see this on the M01 survey stand, whose orange axle points north-east in fll-sim's layout and south-west in FIRST's setup photo.

The spider habitat in M10 stands on two Dual Lock squares, and the rest of its floor outline isn't printed. Its pose was fitted to the squares alone:

```
uv run --with pypdfium2 python examples/fll/bioglow/field/fit_poses.py m10b.tdl.yaml --near 1039,720 --window 30 --u-below -80
```

## Rebuilding

```
uv run python examples/fll/bioglow/field/make_field.py
```

The top view takes about a minute to draw, and `--no-image` writes only `field.tdl.yaml`.

`field.tdl.yaml` imports each model under a `field-` name. TDL import names are shared with the files they import, and `m12-forest-elder.tdl.yaml` and `m15-on-dock.tdl.yaml` import files named `tree` and `m15`, so plain names would load the wrong file or never finish.

`technik render` and `technik validate` read `field.tdl.yaml`. Loading the whole field took more than 25 minutes on November 25, 2026, while each model loads alone in under 2 seconds. A field file with a few models loads in seconds and places every part within 0.001 LDU of its pose. Each model also carries the overlap and loop errors of its import (see `technik validate ../../../environments/bioglow-2026/models/m08-09.tdl.yaml`).
