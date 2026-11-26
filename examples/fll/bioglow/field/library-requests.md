# Library work the BIOGLOW field needs

These items belong in `src/` and are for the main library session. The field data in this folder is ready for them. `environment.yaml` and the files that `make_field.py` writes are generated or fitted, so change them through those files and scripts.

## 1. Environment loader

Read `environment.yaml` and build the scene: the board, four walls, a textured mat plane and every model placed by the pose convention in the file header. Areas come as `quarter_circle`, `rect` and `union`. Interchangeable models go on docks through `docks`, `on_dock` and `dock_setup`. Hook the loader into `robotbench spike run --physics` (for example `--field environment.yaml`) and into the studio.

Check: `field-top.png` and a top render of the loaded scene line up within 2 mm.

## 2. Physics for the field

`docs/virtual-environment.md` lists this under "Simulation requirement for fixture contact": wall colliders, one convex hull per rigid body of each mission model, Dual Lock mounts and loose pieces.

The model files don't separate loose pieces (the M04 leaves and katydid, the M02 seeds and others) from the fixed model. The loader needs a way to mark them, such as a TDL group, a list of part ids in `environment.yaml` or separate files. Once the format is chosen, the BIOGLOW session marks them.

## 3. Load time

`robotbench validate examples/fll/bioglow/field/field.tdl.yaml` loads 16 units with about 2,300 parts, and it ran for 25 minutes without finishing. Each model in `models/` loads alone in 0.1 to 1.9 seconds, 11 seconds for all 16, and a field file with four of them (M01 stand, M03, M12 post and M15) loads in 2.1 seconds. The time grows much faster than the part count somewhere in loading many units together.

## 4. LDraw import of the fll-sim mission models

`examples/library/github-martijas--fll-sim/apps-desktop-resources-missions-m05.tdl.yaml` moves 63 of its 77 parts off their LDraw positions. E204 rejects axles at 36.87 degrees in axle holes, and E401 reports linkage loops that don't close. Until that's fixed, `models/m05.tdl.yaml` places every part from the `.ldr` file and has no joints.

In the M01 import, two 98138 round tiles land 12 LDU off. Every mission import also has E301 overlaps, from 3 in M01-stand to 83 in M08-09.

## Pose conventions

fll-sim maps LDraw X to west, which mirrors every model, so its `mission-models.json` poses don't carry over. The poses in `environment.yaml` were fitted again to FIRST's wireframe with LDraw +X east, +Z north and -Y up.
