# Build package adb: Advanced Driving Base fix (M13)

Branch `build/adb`. The M13 exit criterion for the model is 0 overlaps in the assembled robot, with both wheels and both ball casters touching the floor plane within 1 mm.

## Result

The transcription in `examples/spike/advanced-driving-base/` already meets the criterion, so no TDL file changed. The figures of 25 overlaps and a 16 mm wheel gap in `PLAN.md` (M3 row) and in the gap table of `docs/virtual-environment.md` describe the robot before commit 5ed073e ("Rebuild the Advanced Driving Base from the LEGO books", November 24, 2026). That commit rebuilt every book file step by step. The planning text was written from the older M3 status and never updated.

Measured on this branch with the full LDraw library and the LDCad shadow library:

| File | Parts | Placed | Errors | Overlaps (E301) |
|---|---|---|---|---|
| front.tdl.yaml (book 1) | 73 | 73 | 0 | 0 |
| right.tdl.yaml (book 2) | 39 | 39 | 0 | 0 |
| left.tdl.yaml (book 3) | 39 | 39 | 0 | 0 |
| rear.tdl.yaml (book 4) | 68 | 68 | 0 | 0 |
| robot.tdl.yaml (book 5) | 234 | 234 | 0 | 0 |

Each book file has one W503 warning per unwired motor or sensor. That's expected, because the hub ports are set in `robot.tdl.yaml`.

Lowest points in the assembled robot, in LDraw units (LDU) where larger y is lower and 2.5 LDU is 1 mm:

| Part | Lowest y (LDU) | Gap to the floor plane |
|---|---|---|
| front/left_ball, front/right_ball | 50.00 | 0 mm |
| right/wheel (robot's left), left/wheel (robot's right) | 49.76 | 0.1 mm |

The wheels are 88 mm across in X and Y and 14 mm wide along Z, so they turn about the robot's left-right axis. Their center is at x = -4 studs, which matches `AXLE_X` in `examples/fll/bioglow/handouts/make_handouts.py`. A four-view sheet (`technik render --view sheet`) matches book 5 page 22 (step 19).

## Changes

- `tests/test_adb.py`: new regression test. It validates each of the five files with the overlap check and expects no errors, checks the robot has 234 placed parts, checks both wheels and both caster balls are within 1 mm of the lowest point of the robot, and checks the wheels' size and orientation. It needs the LDraw library and is marked `library` and `slow` (about 3 minutes).
- `PLAN.md`, M3 row: replaced the stale overlap and wheel-gap sentence with the measured result.
- `docs/virtual-environment.md`, gap table, "Reference robot" row: same correction.
- `README.md`: the robot has 234 parts, not 220.

## BIOGLOW attachments

Each mission's attachments were mounted on the robot with `fit_text` from `examples/fll/bioglow/handouts/make_handouts.py`, the same way the handout pages build them, and then checked with placement and the overlap check (`run_checks`). All 16 attachment sets for the 14 missions place every part with 0 errors and 0 overlaps:

| Mission | Attachment file | Parts with the robot |
|---|---|---|
| M01 | m01-drone-survey | 252 |
| M02 | m02-exploding-seeds | 282 |
| M03 | m03-flip-the-rock | 283 |
| M04 | m04-lucky-leaves | 272 |
| M05 | m05-reaching-roots | 270 |
| M06 | m06-leafcutter-frenzy | 240 |
| M07 | m07-humongous-fungus | 267 |
| M08 | lift-arm | 265 |
| M09 | m09-research-platform | 262 |
| M11 | m11-window-to-the-past | 246 |
| M11 | m02-exploding-seeds | 282 |
| M12 | m12-forest-elder | 271 |
| M13 | m13-keystone-species | 263 |
| M14 | m14-seeds-of-renewal-a | 264 |
| M14 | m14-seeds-of-renewal-b | 288 |
| M15 | m15-biocentric-architecture | 281 |

This check isn't in the test suite because it takes about 25 minutes.

## Other findings

- `examples/spike/competition/dozer/dozer-on-adb.tdl.yaml` has 10 overlap errors. Nine are inside the dozer (its gear stack and blade, the known differences listed in `examples/spike/README.md`). One is between the dozer's `front_ring` and the robot's `front/left_post_pin_1`, near (9.0, -6.2, 5.2) studs. That's a dozer placement question, not a robot one, so it's left for whoever fixes the dozer.
- `validate` on the assembled robot takes about 60 s, most of it in the overlap check. Loading alone takes about 16 s. The studio's "TDL edit re-renders in under 1 s" target will need cached placement or an incremental overlap check.

## Next

Nothing left in this package. If the robot's TDL changes later, run `uv run pytest -q tests/test_adb.py`.
