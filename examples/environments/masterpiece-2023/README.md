# MASTERPIECE 2023-24 season field

This folder holds the robot game table from the 2023-24 FIRST LEGO League season, which was called MASTERPIECE, so you can drive a virtual robot on it in the app. A mission model is one of the LEGO builds that sit on the mat for the robot to push, lift or carry, and this season has 26 of them. Thirteen of those 26 are loose game pieces that the robot can pick up and move.

Everything is in `environment.yaml`. It describes the table, the home and launch areas in the corners where the robot starts, where each mission model sits on the mat, the rules and the 15 missions. Code loads the file with `robotbench.environment.load.load` and `robotbench.physics.field_env.load_field_environment`.

## Files and sources

Most of this field comes from VirtualSpike, a free FLL robot simulator on GitHub written by Brian Kircher. VirtualSpike stores its models as LDraw files, and LDraw is a common file format that describes a LEGO model one part at a time. This repository turns LDraw files into TDL, its own text format for LEGO models, and the `.tdl.yaml` files in `models/` are those TDL versions.

| File | Source | License |
|---|---|---|
| `environment.yaml`, model positions | `models/2024/field.json` in [VirtualSpike](https://github.com/tools-for-fll/VirtualSpike) by Brian Kircher, read on November 26, 2026 at commit `main`. `robotbench.environment.virtualspike.pose` turns its inches into mat millimeters | BSD-3-Clause (VirtualSpike's `LICENSE.md`, copyright 2025 Brian Kircher). The models it places are FIRST and LEGO designs |
| `models/*.tdl.yaml` | This repository's imports of VirtualSpike's `models/2024/*.ldr` (`examples/library/github-tools-for-fll--VirtualSpike/`), copied unchanged | The LDraw files are BSD-3-Clause as part of VirtualSpike. The mission model designs belong to FIRST and LEGO |
| Home and launch areas | A quarter circle of 483 mm in each bottom corner, measured on the red and blue arcs of VirtualSpike's `models/2024/mat.jpg` (482 to 489 mm) | Measurement only. The image isn't copied |
| Mission names, rules and scoring notes | No MASTERPIECE rulebook is in `refs/`. The mission names are the list in `examples/library/sources/survey-related-sets.yaml`, which matches VirtualSpike's mission numbers and model file names. The rules are the app's defaults | FIRST and LEGO |

## Mat picture

The `mat.image` setting is empty. VirtualSpike includes a `mat.jpg` for this season, but that picture is mat art made by FIRST and LEGO, and VirtualSpike's BSD license only covers the work VirtualSpike's own authors did. You can add a scan or a photo of your own mat in the field editor by choosing "Change the field" in the project menu and then "Mat picture".

## Unfinished work

Each mission model is a single solid piece with no joints, so nothing on it can turn or slide, and the app can't score any mission yet. The `notes` for each mission in `environment.yaml` say "Not scored yet" and don't quote any rulebook text.

There's no copy of the MASTERPIECE rulebook in `refs/`, so the field has no scoring, no precision tokens and no rules that were checked against the book. Precision tokens are the six small pieces a team starts each match with, and the team loses one each time it interrupts the robot. If you add copies of the MASTERPIECE Robot Game Rulebook to `refs/`, those parts can be filled in.

The mission models sit flat on the mat here. VirtualSpike raises a few of them a little off the mat, and this field doesn't copy that.

VirtualSpike shows its six precision tokens lined up on the bottom wall for display, but they aren't models in this field.

## Privacy

The mission models, the mission names and the rules belong to FIRST and LEGO, so keep this folder private. That's the same rule as for the BIOGLOW field and the hand-made copies of building instructions in this repository.

This command writes the folder again from a downloaded copy of VirtualSpike. Replace `<VirtualSpike folder>` with the folder where that copy is.

```
uv run python -m robotbench.environment.virtualspike <VirtualSpike folder>
```
