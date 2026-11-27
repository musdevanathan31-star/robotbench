# Build notes: field editor and past season fields

Branch `worktree-agent-ad4f3e07112dc71da`. Code is in `src/robotbench/environment/` (`virtualspike.py`, `seasons_vs.py`, `footprint.py`, `edit.py`), `src/robotbench/studio/field_editor.py` and `src/robotbench/data/web/fieldeditor.js` and `.css`. Tests are in `tests/test_fields.py`.

## Progress

| Date | Step |
|---|---|
| 2026-11-26 | Three past season folders written from VirtualSpike's `field.json` files: `masterpiece-2023`, `submerged-2024`, `unearthed-2025` |

## Past seasons

VirtualSpike's `models/2024`, `models/2025` and `models/2026` are MASTERPIECE 2023-24, SUBMERGED 2024-25 and UNEARTHED 2025-26. The model file names (Dragon, SceneChange, CoralNursery, SurfaceBrushing) and the season list in `examples/library/sources/survey-related-sets.yaml` agree.

VirtualSpike's `field.json`, `mat.jpg` and `LICENSE.md` weren't in `refs/library/`, because the library fetch took only the `.ldr` files. They were read from the repository on November 26, 2026 into a scratch folder. The license is BSD-3-Clause, copyright 2025 Brian Kircher.

VirtualSpike's scene is in inches with the origin at the table's center, x east, y up and z south. A model is turned by pi about x, then by `r` about y, so heading = -r and LDraw +X lies along mat +x at r = 0. `virtualspike.pose` does the conversion. The TDL imports keep each LDraw file's origin (checked by comparing the mean part position of every import with its `.ldr`), so the poses carry over unchanged. An overlay of every model's outline on VirtualSpike's mat images put each one on its printed spot.

The SUBMERGED and UNEARTHED rulebooks are in the guidebook zips under `refs/library-pdf/related-sets/fll-mission-model/`. MASTERPIECE has no rulebook in `refs/`. Missions list their rulebook scoring in `notes` and have no conditions, because the models are one piece each with no joints. `Scorer.mission` now reports a mission with no conditions as "isn't scored yet".

Mat images stay empty: the art is FIRST and LEGO's, and VirtualSpike's license covers only its own work.
