# MASTERPIECE 2023-24 season field

`environment.yaml` holds the MASTERPIECE 2023-24 robot game for the app: the table, the home and launch areas, 26 mission models placed on the mat (13 of them loose game pieces), the rules and the 15 missions. It loads with `robotbench.environment.load.load` and `robotbench.physics.field_env.load_field_environment`.

## Files and where they come from

| File | Source | License |
|---|---|---|
| `environment.yaml`, model positions | `models/2024/field.json` in [VirtualSpike](https://github.com/tools-for-fll/VirtualSpike) by Brian Kircher, read on November 26, 2026 at commit `main`. `robotbench.environment.virtualspike.pose` turns its inches into mat millimeters | BSD-3-Clause (VirtualSpike's `LICENSE.md`, copyright 2025 Brian Kircher). The models it places are FIRST and LEGO designs |
| `models/*.tdl.yaml` | This repository's imports of VirtualSpike's `models/2024/*.ldr` (`examples/library/github-tools-for-fll--VirtualSpike/`), copied unchanged | The LDraw files are BSD-3-Clause as part of VirtualSpike. The mission model designs belong to FIRST and LEGO |
| Home and launch areas | A quarter circle of 483 mm in each bottom corner, measured on the red and blue arcs of VirtualSpike's `models/2024/mat.jpg` (482 to 489 mm) | Measurement only. The image isn't copied |
| Mission names, rules and scoring notes | No MASTERPIECE rulebook is in `refs/`. The mission names are the list in `examples/library/sources/survey-related-sets.yaml`, which matches VirtualSpike's mission numbers and model file names. The rules are the app's defaults | FIRST and LEGO |

## Mat image

`mat.image` is empty. VirtualSpike ships a `mat.jpg` for this season, but that picture is FIRST and LEGO's mat art, and VirtualSpike's BSD license covers only VirtualSpike's own work. Add a scan or a photo of your own mat with the field editor ("Change the field" in the project menu, then "Mat picture").

## What's left

- Every model is one piece and has no joints, so no mission is scored yet. Each mission's `notes` in `environment.yaml` give its scoring as "Not scored yet" with no rulebook text.
- No rulebook, so no scoring, no precision tokens and no checked rules. Add `refs/` copies of the MASTERPIECE Robot Game Rulebook to fill them in.
- Models rest on the mat. VirtualSpike lifts a few a little, and the field leaves that out.
- VirtualSpike's six precision tokens sit on the bottom wall as a display. They aren't models here.

## Private

The mission models, the mission names and the rules belong to FIRST and LEGO. Keep this folder private, the same as the BIOGLOW field and the instruction transcriptions in this repository.

To write the folder again from a VirtualSpike checkout:

```
uv run python -m robotbench.environment.virtualspike <VirtualSpike folder>
```
