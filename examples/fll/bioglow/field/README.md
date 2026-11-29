# BIOGLOW robot game field

The BIOGLOW field for the 2026-27 season is described in `examples/environments/bioglow-2026/environment.yaml`, and the app loads it with `robotbench.environment`. That file has the table, the mat, the home and launch areas, the docks, the rules and the scoring. It also lists the 16 mission model files with a pose for each one. A pose is the spot where a model sits on the mat plus the direction it faces. This folder holds the tools that worked out those poses and that draw the field from the file.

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

These sizes come from FIRST's instructions for building the table and from the wireframe sheet. The wireframe sheet is a printed page from FIRST that shows the outline of every model's base on the mat.

- The space inside the border walls is 2362 x 1143 mm. The walls are 38 mm thick and 64 mm high, and they stand on a 2438 x 1219 mm board.
- The mat is 2000 x 1143 mm. It's pushed against the south wall and centered from east to west, which leaves 181 mm of bare table on each side. The rulebook says this strip is about 171 mm.
- The home area is the launch area plus the strip of bare table next to the mat on that side.

## Coordinates

All positions are in millimeters, measured from the mat's south-west corner, which is the corner inside the red launch area. The x value grows as you move east along the south wall, and the y value grows as you move north.

Each model's pose is written as `at: [x, y, heading]`. The model file has its own zero point, called its TDL origin, and the pose puts that point at (x, y) on the mat. The heading is how far the model is turned, counterclockwise when you look down from above.

LDraw is the file format most LEGO building programs use, and in LDraw the up direction is -Y. At heading 0, a model's LDraw +X axis points east, its +Z axis points north and its -Y axis points up.

`field.tdl.yaml` measures from the same corner, but it uses LDraw units (LDU) and LDraw's directions. One LDU is 0.4 mm. In this file +X is east, +Z is north, -Y is up and the mat's surface is at Y = 0. Each model is added to the file with a `use ... pose` line.

## Mission models

The models come from `martijas/fll-sim`, a project on GitHub that rebuilt each mission model as an LDraw file by following FIRST's building instructions. This repository converted those files to TDL in `examples/library/github-martijas--fll-sim/`, and the `models/` folder of the environment holds copies of the converted files. In every model except M05, each part ends up within 1 LDU of where the LDraw file puts it. In M01, two round tiles sit 12 LDU away from their spots.

The M05 import moves 63 of its 77 parts. Some of its axles sit at 36.87 degrees inside axle holes, and some of its linkage loops don't close, which means a chain of linked parts doesn't meet back up where it should. For that reason `m05.tdl.yaml` places every part exactly where the LDraw file has it, and it won't have any joints until the import is fixed.

The fll-sim repository doesn't state a license, and the mission models are designed by FIRST and LEGO, so keep these folders private.

M13, M14 and M15 can swap places. The three docks (farm, city and mine) all have the same outline, and the team chooses which model goes on which dock. `make_field.py` draws the environment's default setup, which puts M13 on the mine dock, M14 on the city dock and M15 on the farm dock. This command draws a different setup, with M14 on the farm dock and M15 on the city dock.

```
uv run python examples/fll/bioglow/field/make_field.py --docks mine=m13,farm=m14,city=m15
```

## How the poses were found

Page 2 of FIRST's wireframe sheet prints the outline of each model's base and its Dual Lock squares. Dual Lock is a reusable fastener from 3M that holds the models to the mat.

`fit_poses.py` takes the outline of the parts of each model that touch the floor. It tries many positions and headings and keeps the one that lines up best with the printed lines. The average distance between the model's outline and the printed outline ranges from 0.1 mm for the M10 spider habitat to 5.0 mm for M03. Any heading that came out within half a degree of a multiple of 45 was rounded to that multiple.

When a base has a symmetric outline, it fits the wireframe just as well at more than one heading. M11's base is a square turned 45 degrees, and its four possible headings score between 1.7 and 2.2 mm. Its heading of 315 comes from FIRST's setup photo, which looks north at the model and shows it the same way as `robotbench render m11.tdl.yaml --view iso`. M01, M03, M06-07 and M08-09 also match their photos.

M05 was first fitted at heading 180, but at that heading its root sticks 16 mm past the north wall. Heading 0 fits the wireframe better, at 1.8 mm compared with 2.6 mm, and it matches the photo, so the environment uses 0. The tree in M12 has a round base, and only headings within 5 degrees of 265 line up with its Dual Lock squares. The M12 post and the three docks fit 2 to 6 times worse when they're turned 180 degrees, so the wireframe alone is enough to pick their headings.

The poses from fll-sim can't be reused here. That project maps LDraw's X axis to west, so every model comes out as a mirror image, and its headings were fitted to those mirrored outlines. You can see this on the M01 survey stand, where the orange axle points north-east in fll-sim's layout and south-west in FIRST's setup photo.

The spider habitat in M10 stands on two Dual Lock squares, and the sheet doesn't print the rest of its floor outline. Its pose was fitted to the two squares alone with this command.

```
uv run --with pypdfium2 python examples/fll/bioglow/field/fit_poses.py m10b.tdl.yaml --near 1039,720 --window 30 --u-below -80
```

## Rebuilding

This command draws the field again.

```
uv run python examples/fll/bioglow/field/make_field.py
```

Drawing the top view takes about a minute, and adding `--no-image` writes only `field.tdl.yaml`.

`robotbench render` and `robotbench validate` both read `field.tdl.yaml`. On November 25, 2026, loading the whole field took more than 25 minutes, while each model loads by itself in under 2 seconds. A field file with only a few models loads in seconds and puts every part within 0.001 LDU of its pose. Each model also keeps the overlap and loop errors from its import, and `robotbench validate ../../../environments/bioglow-2026/models/m08-09.tdl.yaml` shows them for M08-09.
