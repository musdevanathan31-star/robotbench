# Build notes: environment package (M16, parts without new physics)

Branch `build/environment`. Code is in `src/robotbench/environment/`, tests in `tests/test_environment_*.py`, environment folders in `examples/environments/`.

`.gitignore` ignores every folder named `build`, so this file was added with `git add -f`. Later edits to it are tracked normally. The worktree that built this package works on `build/environment` directly, so every commit moves that branch.

## Done

| Module | What it holds |
|---|---|
| `geometry.py` | Oriented boxes, their outline seen from above, and the completely in, partly in and outside tests against polygon areas. A point on an outline counts as in (BIOGLOW rule 23). `outside_by` gives how far a shape reaches out of an area. `arc_polygon` makes quarter-circle home areas |
| `state.py` | `BodyState`, `FieldState`, `FieldEvent` and `MatchSetup`, described below |
| `schema.py` | Pydantic models of `environment.yaml` |
| `load.py` | `load(folder)` and `check(loaded, validate_models)`, with the import screen's messages |
| `scoring.py` | `score`, `Scorer`, `watched` and `Watcher` |
| `rules.py` | Inspection, launch checks, home sections, interruptions, precision tokens, match plan checks and `rule_list` with the time each rule applies |
| `boxes.py` | One box per part of an assembly placed on the mat, and the hubs, motors and sensor types it holds |
| `field.py` | `start_state` (the field before the first launch, with boxes measured from each model's TDL file), the `FieldWorld` protocol and `StaticField` |
| `matgen.py` | Draws the training camp mat |
| `cli.py` | `robotbench environment check FOLDER [--models]` |

Environment folders:

- `examples/environments/training-camp/`: the Competition Ready crates, game module, line module and markers on a generated mat (`mat.png`, 2 pixels per mm), with four practice missions (T1 to T4).
- `examples/environments/bioglow-2026/`: BIOGLOW rules and scoring for all 15 missions, read from the rulebook, the field setup guide and the updates of October 14, 2026. No mat image. Every model entry names a TDL file that doesn't exist yet and is marked `transcribed: false`.

Tests: 67 in `tests/test_environment_*.py`. `test_environment_bioglow.py` scores each mission by hand on synthetic field states, including M04 before and after Update 01, the M15 dock bonus on all three docks, the precision token table and a full-field total of 510.

## Coordinates

Mat coordinates are mm from the mat's bottom left corner (the home side), x to the right along the long edge, y toward the top wall and z up. Headings are degrees counterclockwise from +x.

A model's TDL frame maps onto the mat the same way a robot file does: TDL +X points along the heading, TDL +Z is to the model's left and TDL -Y is up. `boxes.TO_ROBOT` holds that map, with 1 LDU = 0.4 mm.

## Field state and events

The physics session produces these. Scoring and rules read nothing else.

`BodyState`

| Field | Meaning |
|---|---|
| `name` | `<model id>.<body>` for mission model bodies and loose pieces (`m03.rock`, `m02.seed-1`), `robot` or `robot.<part>` for the robot, `<attachment>.<part>` for attachments, `piece:<slot>` for a team-built piece |
| `position`, `rotation` | Body frame in mat coordinates. `rotation` is a 3x3 matrix whose columns are the body's axes |
| `half` | Half size of the body's box along its own axes, centered on `position`. The area tests use it |
| `kind` | `model`, `piece`, `robot`, `equipment` or `team-piece`. The last three count as equipment for the No Equipment Constraint |
| `start_position`, `start_rotation` | Pose after the referee setup, before the first launch. "At its start position" compares against these |

`FieldState`: `time_s`, `bodies` (name to `BodyState`), `joints` (`<model id>.<joint>` to degrees or mm, 0 at the start position and growing in the direction the mission moves the part), `contacts` (a set of name pairs; the mat is the body `mat`), `areas` (optional `(body, area)` to `completely`, `partly` or `outside`; when the physics fills it, scoring uses it instead of computing from boxes), `docks` (dock id to model id), `home` and `tipped`.

`FieldEvent`: `time_s`, `kind` (`condition`, `contact`, `stuck`, `tipped`, `launch`, `home`, `interruption`, `dropped`), `key`, `value`, `bodies`, `peak_force_n` and `text`. A `condition` event says a watched "at any time" condition became true (`value` True) or false again. `scoring.watched(env)` lists the watched conditions with their keys, such as `M04.score.1.unless`. A world that reports a `FieldState` every tick can feed `scoring.Watcher` and needs no scoring code of its own.

`MatchSetup`: `docks`, `variant`, `referee_setup` (the setup number) and `team_pieces` (slot to file in the project's `pieces/`).

## environment.yaml

Top level: `environment` (format, `"0.1"`), `season`, `version` (raised by the coach), `update`, `table`, `mat`, `areas`, `models`, `docks`, `referee_setup`, `variants`, `rules`, `team_pieces`, `missions`. A file with a newer format gets "This environment uses format 0.3, and this app reads up to 0.1. Update the app to open it."

- `table`: `inside_mm`, `wall_height_mm`, `wall_thickness_mm`, `mat_align` (`bottom-center`, `bottom-left` or `center`).
- `mat`: `image` (or null), `size_mm`, `reference_marks`.
- `areas`: name to `{kind: home | launch | scoring, name, points | arc | (model + box), home}`. The plan's short form `home-left: [[x, y], ...]` also works. `arc` is a pie slice that becomes points on load. A `box` is fixed to a model body (`model: m06.nest`, or a model id, which uses `<id>.base`), in that body's frame, and moves with it.
- `models`: `id`, `name`, `file`, `at` (x, y, heading), `mount` (`dual-lock`, `loose`, `dock`, `fixed`, `taped`), `release_n` (15 N by default for Dual Lock), `dock`, `transcribed`, `bodies` (body name to the TDL part ids in that rigid body), `joints` (joint name to the TDL part id that moves), `mission`, `notes`.
- `docks`: `id`, `name`, `model` (the dock's own model), `accepts`, `default`.
- `referee_setup`: `body`, `anywhere_mm`, `turn_deg`, `choices`, `text`.
- `variants`: `id`, `name`, `default`, `changes` (model, mount, at), `text`.
- `rules`: `match_seconds`; `inspection` (height limit, all in the launch areas, one-launch-area points, controllers, motors, sensor types); `launch` (robot and moved objects in the launch area); `home` (sections, no handing between sections, interruption costs a token, stop in place is free, the referee takes pieces); `precision_tokens` (start count and a tokens-left table); `notes` (rules the app doesn't check). Each part carries `checked_at`.
- `team_pieces`: `id` (slot), `name`, `mission`, `equipment`.
- `missions`: `id`, `name`, `models`, `no_equipment`, `score` (conditions), `zero_if` (conditions), `notes`.

Condition kinds, picked by key: `joint` (above, below or between), `orientation` (body axis facing up, down or a compass direction), `touching` (`other` is a body, a pattern, a model id, `mat`, `equipment`, `robot` or `anything`; `value: false` for not touching), `in_area` (`how`: completely, partly or outside), `at_start` (within mm and degrees), `count` (body patterns, `where` with `$` for each body, `points_each`, `at_least`, `max`), `at_any_time`, `one_of` (highest passing one counts), `all`, `by_dock`, `team_piece` (slot, `where` with `$` for the piece), `opposing_team` (always "Not scored in the app"). Every condition also takes `id`, `text`, `points`, `bonus_for` (needs that condition to pass) and `unless` (fails when this passes). A key the app doesn't know loads as an unknown condition, `check` reports it, and the mission isn't scored.

## Decisions

- The No Equipment Constraint missions in BIOGLOW are M01, M04, M05, M07, M10, M12 and M15, read from the symbol on rendered rulebook pages 9 to 12. This settles open question 6 in the UX spec.
- BIOGLOW mat size 2000 x 1134 mm comes from the table guide: 2362 mm inside minus about 181 mm on each side, and 1143 mm minus the 9 mm gap at the top wall. The wireframe diagram's ten 200 mm columns agree.
- Home is the quarter circle out to the outer colored arc (485 mm), and the launch area is inside the thin arc (455 mm). Both were measured from the wireframe diagram, to about 5 mm.
- Model positions, the M01 survey area and the M04 marked area were measured from the wireframe diagram to about 10 mm. The dock names come from the mat art: mine top right, farm in the middle, city at the bottom.
- The M04 leaf habitat is the marked mat area plus a box fixed to the nest. Completely outside the habitat means outside both. This follows Update 01, which replaced the rulebook's "completely removed from the nest" and "even partly" outside wording.
- One BIOGLOW model, `tree`, serves M08 and M09, because both missions use bags 11 to 15.
- Joint limits (such as "above 80") and the sizes of boxes fixed to models are first values. Check them with the real models once they're transcribed.
- Counts use body name patterns (`m06.fragment-*`), so the number of pieces lives in the model entry. The M06 fragment count (4) and the M14 seed count (4) are read from photos and still need checking against the building instructions.
- The plan's 6-and-5-tokens table is stored as tokens left to points, with 0 left worth 0.
- Inspection checks every part box: each part has to be completely inside one launch area and under the height limit. One launch area earns the points only when every part fits in the same one.

## Gaps for the physics session

These need `FieldWorld` (SIM-38). `field.StaticField` stands in for it now: models don't move and the robot is set where `place_robot` puts it.

- Contact, Dual Lock release, joints that move and loose pieces (SIM-4 to SIM-12). Scoring reads `contacts`, `joints` and body poses, so it works as soon as a world fills them.
- Per-tick `FieldState` and condition events (SIM-31, SIM-32). Feed each state to `scoring.Watcher` to get the events, or report them directly with the keys from `scoring.watched`.
- Home status at the end of a launch (SIM-33). `rules.launch_ended` computes it from boxes; a world can report `FieldState.home` instead.
- Referee setup and variants at reset (SIM-35). `field.start_state` applies dock choice and variant moves, not the random referee placement.

## Notes for other packages

- Studio shell: `robotbench environment check` is registered in `cli.py` with two lines. No new dependencies.
- Match runner: use `rules.plan_problems`, `rules.interrupt`, `rules.Tokens` and `scoring.score(env, state, events, setup, tokens_left, inspection_points)`.
- Field tab: `rules.launch_checks` and `rules.inspection` take boxes from `boxes.assembly_boxes(asm, x, y, heading)` and electronics from `boxes.electronics(asm)`.
- The editor's "Check scoring" mode: start from `field.start_state`, change joints and poses by hand, and add `FieldEvent(t, "condition", key, True)` for "Mark as happened".

## Next

- Environment editor and import screens (two-mark placement, area drawing, mat straightening). Those belong to the studio app and aren't started here.
- Transcribe the BIOGLOW mission models, fill `bodies` and `joints` with part ids, and tune the joint limits and box sizes with "Check scoring".
