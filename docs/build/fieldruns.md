# Build notes: live runs on an FLL field

Branch `worktree-agent-a14649f02d84e44a8`, built on `milestones`. Live runs in the Program tab now use the physics session's `FieldWorld` when the project has an FLL environment, physics is on and the mat is the environment's. This file records what's done, the speed, and what the app still needs from the physics session.

Branch `worktree-agent-aa7fdcc6418d79c4f` moved the app to the physics session's public `FieldWorld` API on November 26, 2026: events of every kind in the score box, the cached robot load, and no reads of `FieldWorld`'s private fields.

## What a field run does

1. The Program tab finds the environment folder `FieldWorld` reads (`studio.field.physics_folder`). That's the project's environment folder when `robotbench.environment` can read it. The BIOGLOW starting project names `examples/fll/bioglow/field`, which is in the older field format, so the run uses `examples/environments/bioglow-2026`, the folder with the same season. The field on screen then takes its models from `bioglow-2026` too, and keeps the table, the mat image and the area outlines of the project's folder, because `bioglow-2026` has no mat image.
2. The docks come from `docks:` in `project.yaml`, which new BIOGLOW projects get. The BIOGLOW project in `Documents\robotbench\projects` was made before that setting and has no `docks:`, so the run and the field on screen use the team's choice in `studio.field.SEASON_DOCKS`: M13 on the mine dock, M14 on the farm dock and M15 on the city dock, as the handouts and team videos have it. The environment's own defaults (M14 on the city dock, M15 on the farm dock) are only the referee's starting choice.
3. The robot is loaded with the start position's attachments. `live.fit_text` adds each attachment file from `positions.yaml` to the robot's TDL file as an import (`att1`, `att2`), places it with `use`, and adds its mount statements with `ATT` renamed, the way `make_handouts.py` renders a robot with its attachments. The file goes to `<cache>/studio-runs/robot-<hash>.tdl.yaml`. The attachment parts are in `run_started`'s `instances`, so the 3D view shows them during the run. A robot moved by hand ("where you left it") runs without attachments.
4. `live.FieldSim` builds the `FieldWorld` with the robot (base realism `IDEAL`), and the Program tab keeps it for the next run. The field also holds the free bodies of every start position, so picking another position doesn't build it again. An attachment with `mount: []` in `positions.yaml` and no `mount:` block in its file is team equipment the robot pushes, such as M03's push frame: it isn't mounted on the robot, and `FieldWorld` gets it as `equipment`. A start position's `pieces` list (`{slot: keystone-species, file: pieces/keystone-species.tdl.yaml}`, with an optional `on` naming the robot part it rests on) gives `FieldWorld` a `team_pieces` entry, body `piece:<slot>`. Both files use the robot file's axes. Until a run carries them they wait west of the mat's left wall. After the reset, `FieldSim.place_extras` moves each one to where its file draws it against the robot: equipment onto the mat, and a team piece at its height on the part it rests on (by default the robot part right under it), 0.2 mm up, so it starts resting there as a free body. A match places each launch's free bodies when the launch starts, and leaves those of earlier launches where the robot left them. Event lines leave out the robot touching its own equipment or piece. The BIOGLOW starter writes `mount: []` for M03 and adds `examples/fll/bioglow/pieces/keystone-species.tdl.yaml` to the M13 run. Picking a start position, or opening the Program tab at one, starts loading the robot and building the field in the background. A Run that has to wait shows "Building the field. The first run on a field takes about a minute." in the score box at the top left of the view.
5. Before each run, `RunWorld` resets the field with the run's seed and its random changes, and sets the robot down at the start with `FieldWorld.reset(seed, changes, start=...)`. Every model goes back to its start, so a run never starts with the field the last run left. The seed is `settings.seed` when the page sends one, and a new random seed otherwise.
6. Each frame (30 per simulated second) carries the field models' poses as `f` and `fg` (docs/build/shell.md, "Mission models in runs"), and the page moves the field's instances with them.
7. When the run ends, `scoring.score_run` scores the `FieldWorld` state with every event of the run, from the folder `FieldWorld` read, and the score panel shows it.

With physics off, or on a plain mat or the line oval, runs use `MujocoWorld` or `KinematicWorld` as before. With physics off on the field, Run settings says "With physics off, mission models don't block the robot."

## Start pose

A `live.Start` moves the robot's model origin: turned by `heading` about the vertical, then moved `x`, `y` mm. `FieldWorld` puts the middle of the robot's footprint at (x, y) instead. `FieldSim.pose_for` converts with `FieldWorld.origin_pose(x, y, heading)`, so the robot stands where the start position and the start box on the mat put it.

## Random changes

With "Random changes" on in Run settings, `live.field_changes` passes every change `FieldWorld.RandomChanges` has, at its "A little" setting from `testing.changes`:

| Change | Value |
|---|---|
| Start position a bit off | 3 mm and 1 degree |
| Mission models moved a bit | 2 mm and 1 degree |
| Dusty wheels | 90% grip |
| One wheel slips more | 10% less grip on one tire |
| Table not level | 0.5 degrees |
| Low battery | 95% |
| Wobbly gears | 0.05 to 0.1 mm per mesh |
| Worn tires | 0.5% smaller |

`drawn_values()` from the reset goes into `run_started` as `drawn` with `seed`, and into `result.json` as `random_changes: {on, seed, drawn}`. A run with the same seed and program replays the same draw.

## Events

`RunWorld.take_events` reads `FieldWorld.events()` at every frame and keeps them all for the scoring, because `events()` gives each event once. At the end of a run it calls `events(flush=True)`, so a contact still going on when the program ends is logged too, in one more frame.

`live.event_line` turns each event into a short line. Models are named by their `name` in environment.yaml, and a name without a mission number gets "the" ("the mine dock").

| Kind | Line |
|---|---|
| contact | Hit M07 Humongous Fungus at 12.4 s, Hit the wall at 3.0 s |
| stuck | Stuck against the wall from 18.0 s |
| tip | Tipped over at 9.1 s |
| wheel-lift | A wheel came off the mat at 2.4 s |
| snag | Motor C caught on M04 Lucky Leaves at 5.2 s |
| release | M01 Drone Survey came loose at 1.1 s |
| latch | M03 Flip the Rock latch opened at 7.0 s |

Condition and home events have no line. Every line goes to Output. The frame carries it as `ev: [[t, text]]`, and the score box lists the lines up to the time on screen, ordered by the time in the line, because a contact is logged when it ends. The box shows the first three lines and a "4 more" button that opens the rest, and "Show fewer" closes them again. Only the first hit of each model and the first wheel lift go to the score box, and repeats go to Output only. In the M01 run that cut the list from 17 lines to 7.

On a field, `FieldWorld`'s tip event gives the tip line, and the app's own tilt check runs only for runs without a field.

`FieldEvent` in `robotbench.environment.state` takes every kind `FieldWorld` logs: contact, stuck, tipped, wheel-lift, snag, release and latch, next to condition, launch, home, interruption and dropped. The scoring reads only condition events, and a test checks that the robot events change no mission's points.

## Speed

### Robot load and field build

Measured on November 26, 2026 with `uv run python scripts/fieldruns_timing.py` on a copy of the BIOGLOW project, "M01 push bar", two runs of the script each, with the full test suite running on the same machine.

| What | Before | After |
|---|---|---|
| Loading the robot with the M01 push bar, first load | 6.6 s | 5.4 s |
| Loading the robot again, files unchanged | 4.9 s | 0.7 s |
| Building the FieldWorld | 59.1 s and 56.7 s | 49.1 s and 56.6 s |
| Run, 8.2 simulated s, first run on the field | 1.03 to 1.10 s per simulated second | 0.90 to 1.19 s per simulated second |
| Run, second run | 0.66 to 0.72 s per simulated second | 0.72 to 0.81 s per simulated second |

`live.load_robot` now reads the robot from the analyzed-model cache (`tdl.cache.load_analyzed`). The first load builds the entry, and every later load of the same robot and attachment files reads it, so a second launch of the app or a robot swap to attachments used before takes under a second. The field build didn't change, because `FieldWorld` loads its mission models itself. A profile of one build (60.5 s) put 25.2 s in `tdl.assemble.load` for the 15 model files and 28.5 s in `mechanism_xml`, 17.3 s of that in the collision shapes. See request 2 below.

### Run speed before this update

Measured on November 26, 2026 after the merge of `milestones` at 00ab2b9, with other build agents running.

| What | Time |
|---|---|
| Loading the robot with the M01 push bar | 23 to 62 s |
| Building the FieldWorld | 43 to 73 s |
| Reset between runs | under 0.01 s |
| Run, 8.2 simulated s | 1.30 to 1.34 s per simulated second, 0.75x to 0.77x real time |
| Of that, `FieldWorld.step` | 1.22 to 1.25 s per simulated second |

Before that merge the same run took 4.8 to 5.1 s per simulated second. A profile showed 3.8 s of it in `FieldSim.frame_entries`, which called `np.allclose` once per field group (1,559 of them) at every frame. It now compares all groups in two array operations, and the app's share of a simulated second (the program, the hub, the sensors and the frames) is about 0.08 s.

The run-ahead playback covers a run slower than real time: the browser holds 2 s of frames, shows "Waiting for the simulation" when it catches up, and the run bar says the rate. The second and later runs start in about 2 s, because the field world is kept.

## Checked in the browser, first version

`uv run robotbench studio --no-browser --port 8783 "C:\Users\SD4\Documents\robotbench\projects\BIOGLOW 2026-27"`, Start "M01 push bar" with `m01.llsp3`, Run at 1x, in Playwright's Chromium at 1400 x 850, before and after the merge of `milestones`. The field and the robot with its push bar drew. The first Run showed "Building the field" in the score box for about a minute. The robot drove east, the push bar met the scan marker, and the robot turned left away from it. After the merge the run played at 0.7x to 0.9x with "Waiting for the simulation" between stretches, and the score box said "Score 20, M10 Fragile Microhabitats 20". A second Run started in about 2 s with the robot back at its start.

Two fixes came out of it. Frames that arrived while `runStarted` loaded the new scene with the attachment threw in `applyPoses`, so frames now wait for the scene. The score box kept "Building the field" through the run, so `runStarted` clears it.

At that time every M01 model was welded to the mat, the push bar met the scan marker, the robot turned away, and M01 scored 0.

## Checked in the browser, November 26, 2026

`uv run robotbench studio --no-browser --port 8785` on a scratch copy of `Documents\robotbench\projects\BIOGLOW 2026-27`, Start "M01 push bar" with `m01.llsp3`, in Playwright's Chromium at 1400 x 850. The run scored 10: M10 Fragile Microhabitats 10, because the spider habitat came loose and moved 249 mm. The score box listed "M01 Drone Survey came loose at 1.1 s", "Hit M01 Drone Survey at 1.1 s", "A wheel came off the mat at 2.4 s" and "4 more", which opened "Hit M01 survey stand at 3.7 s", "M14 Seeds of Renewal came loose at 6.2 s", "Hit M14 Seeds of Renewal at 6.2 s" and "M10 spider habitat came loose at 6.3 s".

M01 still scores 0. The push bar pulls the whole M01 drone model off its Dual Lock at 1.1 s, and the drone lands on the mat, so "Drone no longer touching the mat" fails. The scan marker ends outside the survey area and the LiDAR map stays flat. environment.yaml names no M01 joints, so the scan marker can't slide on its own and the LiDAR map can't flip.

The first check showed 17 lines for this run, most of them repeat hits on the M01 drone. The score box now shows each model's first hit, and the lines are ordered by their time.

## Tests

`tests/test_fieldruns.py` has 6 tests, 4 of them `slow` with the LDraw library. They build one FieldWorld with the compact driving base on `examples/environments/bioglow-2026` and the team's docks, with the M10 spider habitat made a loose model. The robot drives into the habitat and pushes it more than 20 mm, and the last frame's `f` has it moved. The score after that run has M10 at 10, down from 20, because one habitat left its start. A second run with the same seed starts with the habitat back at its spot and draws the same values. A run with random changes records its seed and drawn values in `result.json`. The fast tests check the line for each event kind, the line's time counted from a launch's start, `FieldEvent` for the new kinds, and the TDL text `fit_text` writes. `tests/test_studio_field.py` checks the field's models, names and dock poses from `bioglow-2026`.

## Requests for the physics session

Done since the last version of this file: attachments mount without a rebuild (`place_robot(pose, attachments)`), the start convention (`origin_pose`), the public field bodies (`field_bodies`, `field_body_poses`), contact, stuck, tip, wheel-lift, snag, release and latch events, Dual Lock release, docks and variant at reset, and `set_mat`.

1. Speed (SIM-41). A run is at 0.9x to 1.4x real time, and `FieldWorld.step` is about 90% of it.
2. Field build time. Building `FieldWorld` takes 49 to 59 s. `_field_owners` loads each model file with `load` and `analyze`, 25 s of a 60.5 s build, and `tdl.cache.load_analyzed` would make that a pickle read after the first build. The collision shapes take another 17 s and could be cached the same way.
3. Building a `FieldWorld` loads the model files in the app's process, so the app holds `studio.scene.PLACE_LOCK` for the whole build to keep Build tab placements from running alongside it. Placements wait up to a minute when a field build is running.

## Requests for the BIOGLOW environment

1. M01 joints. The scan marker needs a slide joint and the LiDAR map a hinge in `joints:`, with their settings in `physics.yaml`, before "M01 push bar" can score. Today the push bar pulls the whole drone model loose.
2. A mat image. `bioglow-2026` has `mat: image: null`, so the app sets the project field's mat image with `set_mat` after building.

## Notes for the studio and environment work

- The starting project's `project.yaml` names `examples/fll/bioglow/field`. Pointing it at `examples/environments/bioglow-2026` would drop the season lookup, but that folder has no mat image, so the mat would have to move there first.
- Start positions whose attachments need the lift arm's pins pushed in (M02, M04, M05 and others marked `pins_pushed_in` in `handouts/missions.yaml`) now place with 0 errors. `live.fit_text` sees a mount statement on `front_frame_pin_1.b` or `front_frame_pin_2.b`, which the robot file inserts into the magenta frame, and inserts that pin by end a instead (`live.pushed_through`), the way `make_handouts.py` does for the pages. Build's robot behind such an attachment gets the same change.
- `app.py` builds the field at startup with `studio_scene(folder, meshes)` and no docks, so it uses the season's team docks. A project with its own `docks` gets a second build when the page asks for the field.
