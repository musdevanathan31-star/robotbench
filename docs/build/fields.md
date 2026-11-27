# Build notes: field editor and past season fields

Branch `worktree-agent-ad4f3e07112dc71da`. Code is in `src/robotbench/environment/` (`virtualspike.py`, `seasons_vs.py`, `footprint.py`, `edit.py`), `src/robotbench/studio/field_editor.py` and `src/robotbench/data/web/fieldeditor.js` and `.css`. Tests are in `tests/test_fields.py`.

## Progress

| Date | Step |
|---|---|
| 2026-11-26 | Three past season folders written from VirtualSpike's `field.json` files: `masterpiece-2023`, `submerged-2024`, `unearthed-2025` |
| 2026-11-26 | `environment.edit`: two-point placement, photo straightening, round-trip saving, field copies, the list of season folders |
| 2026-11-26 | Field editor page at `/fields`, "Change the field" in the project menu, "Make a season field" on the start screen |
| 2026-11-26 | Season picker: the start screen lists every folder in `examples/environments/` by its season name |
| 2026-11-26 | Browser check at 1366x650 and 1093x520 on all three past seasons and a BIOGLOW copy |

## Past seasons

VirtualSpike's `models/2024`, `models/2025` and `models/2026` are MASTERPIECE 2023-24, SUBMERGED 2024-25 and UNEARTHED 2025-26. The model file names (Dragon, SceneChange, CoralNursery, SurfaceBrushing) and the season list in `examples/library/sources/survey-related-sets.yaml` agree.

VirtualSpike's `field.json`, `mat.jpg` and `LICENSE.md` weren't in `refs/library/`, because the library fetch took only the `.ldr` files. They were read from the repository on November 26, 2026 into a scratch folder. The license is BSD-3-Clause, copyright 2025 Brian Kircher.

VirtualSpike's scene is in inches with the origin at the table's center, x east, y up and z south. A model is turned by pi about x, then by `r` about y, so heading = -r and LDraw +X lies along mat +x at r = 0. `virtualspike.pose` does the conversion. The TDL imports keep each LDraw file's origin (checked by comparing the mean part position of every import with its `.ldr`), so the poses carry over unchanged. An overlay of every model's outline on VirtualSpike's mat images put each one on its printed spot.

The SUBMERGED and UNEARTHED rulebooks are in the guidebook zips under `refs/library-pdf/related-sets/fll-mission-model/`. MASTERPIECE has no rulebook in `refs/`. Missions list their rulebook scoring in `notes` and have no conditions, because the models are one piece each with no joints. `Scorer.mission` now reports a mission with no conditions as "isn't scored yet".

Mat images stay empty: the art is FIRST and LEGO's, and VirtualSpike's license covers only its own work.

## Field editor

| Route | What it does |
|---|---|
| `/fields` | Lists the season fields that came with the app (look or copy), the coach's own fields (in a `fields` folder beside the projects folder) and a form for an empty field |
| `/fields?p=<token>` | The project's field. A field from `examples/environments` is look-only, so the page offers "Make a copy for this project", which copies it to `<project>/field/` and points `project.yaml` at it |

The editor draws the table, the mat picture and each model's part outlines from above (`environment.footprint`, cached by file contents). Modes: "Move" (drag, arrows 1 mm, Shift 10 mm, Q and E or [ and ] turn 1 degree), "Place with two marks" (two marks on the model's outline, corners snap, then two on the mat; more than 5 mm difference in distance gives a warning), "Draw an area" (click corners, double-click or Enter), "Check scoring". Tabs: Model, Areas, Rules (match time, height limit, precision tokens and the points table), Scoring. "Mat picture" takes a scan, or a photo with its four corners clicked, and writes `mat.png` at 2 pixels per mm.

"Save changes" sends only the changes. `edit.save_changes` applies them with ruamel's round-trip writer, so comments and untouched entries stay, and nothing is written when the result doesn't parse.

Check scoring starts from `field.start_state` (measured once per folder content), then applies the coach's moves, flips, joint values, touching pairs and tokens left, and scores with `scoring.score`. Nothing it does changes the field.

## Left to do

- Scoring conditions and bodies for the 45 past season missions. They need each model split into its moving parts first.
- Mat images for the three past seasons, from a coach's scan or photo.
- MASTERPIECE rules and scoring, once its rulebook is in `refs/`.
- The No Equipment Constraint symbols and Challenge Updates for SUBMERGED and UNEARTHED.
- From the UX spec, not built: undo and redo, edge points and lens correction for photos, the magnifier, referee setup and dock tabs, scoring condition editing, boxes fixed to models in the area tab.
