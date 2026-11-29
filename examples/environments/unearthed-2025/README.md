# UNEARTHED 2025-26 season field

This folder holds the robot game table from the 2025-26 FIRST LEGO League season, which was called UNEARTHED, so you can drive a virtual robot on it in the app. A mission model is one of the LEGO builds that sit on the mat for the robot to push, lift or carry, and this season has 17 of them. Three of those 17 are loose game pieces that the robot can pick up and move.

Everything is in `environment.yaml`. It describes the table, the home and launch areas in the corners where the robot starts, where each mission model sits on the mat, the rules and the 15 missions. Code loads the file with `robotbench.environment.load.load` and `robotbench.physics.field_env.load_field_environment`.

## Files and sources

Most of this field comes from VirtualSpike, a free FLL robot simulator on GitHub written by Brian Kircher. VirtualSpike stores its models as LDraw files, and LDraw is a common file format that describes a LEGO model one part at a time. This repository turns LDraw files into TDL, its own text format for LEGO models, and the `.tdl.yaml` files in `models/` are those TDL versions.

| File | Source | License |
|---|---|---|
| `environment.yaml`, model positions | `models/2026/field.json` in [VirtualSpike](https://github.com/tools-for-fll/VirtualSpike) by Brian Kircher, read on November 26, 2026 at commit `main`. `robotbench.environment.virtualspike.pose` turns its inches into mat millimeters | BSD-3-Clause (VirtualSpike's `LICENSE.md`, copyright 2025 Brian Kircher). The models it places are FIRST and LEGO designs |
| `models/*.tdl.yaml` | This repository's imports of VirtualSpike's `models/2026/*.ldr` (`examples/library/github-tools-for-fll--VirtualSpike/`), copied unchanged | The LDraw files are BSD-3-Clause as part of VirtualSpike. The mission model designs belong to FIRST and LEGO |
| Home and launch areas | A quarter circle of 483 mm in each bottom corner, measured on the red and blue arcs of VirtualSpike's `models/2026/mat.jpg` (482 to 489 mm) | Measurement only. The image isn't copied |
| Mission names, rules and scoring notes | UNEARTHED Robot Game Rulebook (`fll-challenge-unearthed-rgr.pdf` in `refs/library-pdf/related-sets/fll-mission-model/unearthed-element-and-prepack-overview/fll-challenge-unearthed-guidebooks.zip`), pages 8 to 18 | FIRST and LEGO |

## Mat picture

The `mat.image` setting is empty. VirtualSpike includes a `mat.jpg` for this season, but that picture is mat art made by FIRST and LEGO, and VirtualSpike's BSD license only covers the work VirtualSpike's own authors did. You can add a scan or a photo of your own mat in the field editor by choosing "Change the field" in the project menu and then "Mat picture".

## Unfinished work

Each mission model is a single solid piece with no joints, so nothing on it can turn or slide, and the app can't score any mission yet. The `notes` for each mission in `environment.yaml` give its scoring from the rulebook.

The mine model sticks 200 mm out through the top wall into the other team's table, which is how VirtualSpike places it. VirtualSpike also puts the other team's mine in that spot, and this field leaves that second mine out. M04 Careful Recovery uses the same mine model as M03.

Two parts of the rulebook weren't read. One is the Challenge Updates, the rule changes FIRST posts during the season. The other is the No Equipment Constraint symbols, which mark missions that only score when none of the team's equipment touches the model.

The mission models sit flat on the mat here. VirtualSpike raises a few of them a little off the mat, and this field doesn't copy that.

VirtualSpike shows its six precision tokens lined up on the bottom wall for display, but they aren't models in this field. Precision tokens are the six small pieces a team starts each match with, and the team loses one each time it interrupts the robot.

## Privacy

The mission models, the mission names and the rules belong to FIRST and LEGO, so keep this folder private. That's the same rule as for the BIOGLOW field and the hand-made copies of building instructions in this repository.

This command writes the folder again from a downloaded copy of VirtualSpike. Replace `<VirtualSpike folder>` with the folder where that copy is.

```
uv run python -m robotbench.environment.virtualspike <VirtualSpike folder>
```
