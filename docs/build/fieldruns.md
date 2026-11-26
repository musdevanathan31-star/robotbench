# Build notes: live runs on an FLL field

Branch `worktree-agent-a14649f02d84e44a8`, built on `milestones`. Live runs in the Program tab now use the physics session's `FieldWorld` when the project has an FLL environment, physics is on and the mat is the environment's. This file records what's done, the speed, and what the app still needs from the physics session.

## What a field run does

1. The Program tab finds the environment folder `FieldWorld` reads (`studio.field.physics_folder`). That's the project's environment folder when `technik.environment` can read it. The BIOGLOW starting project names `examples/fll/bioglow/field`, which is in the older field format, so the run uses `examples/environments/bioglow-2026`, the folder with the same season. The field on screen then takes its models from `bioglow-2026` too, and keeps the table, the mat image and the area outlines of the project's folder, because `bioglow-2026` has no mat image.
2. The docks come from `docks:` in `project.yaml`, which new BIOGLOW projects get. The BIOGLOW project in `Documents\technik\projects` was made before that setting and has no `docks:`, so the run and the field on screen use the team's choice in `studio.field.SEASON_DOCKS`: M13 on the mine dock, M14 on the farm dock and M15 on the city dock, as the handouts and team videos have it. The environment's own defaults (M14 on the city dock, M15 on the farm dock) are only the referee's starting choice.
3. The robot is loaded with the start position's attachments. `live.fit_text` adds each attachment file from `positions.yaml` to the robot's TDL file as an import (`att1`, `att2`), places it with `use`, and adds its mount statements with `ATT` renamed, the way `make_handouts.py` renders a robot with its attachments. The file goes to `<cache>/studio-runs/robot-<hash>.tdl.yaml`. The attachment parts are in `run_started`'s `instances`, so the 3D view shows them during the run. A robot moved by hand ("where you left it") runs without attachments.
4. `live.FieldSim` builds the `FieldWorld` with the robot (base realism `IDEAL`), and the Program tab keeps it for the next run. Picking a start position, or opening the Program tab at one, starts loading the robot and building the field in the background. A Run that has to wait shows "Building the field. The first run on a field takes about a minute." in the score box at the top left of the view.
5. Before each run, `RunWorld` resets the field with the run's seed and its random changes, and sets the robot down at the start with `FieldWorld.reset(seed, changes, start=...)`. Every model goes back to its start, so a run never starts with the field the last run left. The seed is `settings.seed` when the page sends one, and a new random seed otherwise.
6. Each frame (30 per simulated second) carries the field models' poses as `f` and `fg` (docs/build/shell.md, "Mission models in runs"), and the page moves the field's instances with them.
7. When the run ends, `scoring.score_run` scores the `FieldWorld` state with every event of the run, from the folder `FieldWorld` read, and the score panel shows it.

With physics off, or on a plain mat or the line oval, runs use `MujocoWorld` or `KinematicWorld` as before. With physics off on the field, Run settings says "With physics off, mission models don't block the robot."

## Start pose

A `live.Start` moves the robot's model origin: turned by `heading` about the vertical, then moved `x`, `y` mm. `FieldWorld` puts the middle of the robot's footprint at (x, y) instead. `FieldSim.pose_for` converts with the footprint middle as built (`FieldWorld._owners[0].center`), so the robot stands where the start position and the start box on the mat put it.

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

`RunWorld.take_events` reads `FieldWorld.events()` at every frame and keeps them all for the scoring, because `events()` gives each event once. `FieldSim.event_line` turns an unplanned contact into a line such as "Hit M07 at 12.4 s", "Hit the wall at 3.0 s" or "Stuck against the wall from 18.0 s". The frame carries it as `ev: [[t, text]]`, and the page lists the last six up to the time on screen in the score box, under the score. The line also goes to Output. Condition events aren't shown, and a tip isn't shown twice because the run reports "Robot tipped over at 12.4 s" itself. `FieldWorld.events()` returns nothing yet, so no line appears in a run today.

## Speed

Measured on November 26, 2026 with `uv run python scripts/fieldruns_timing.py`, which runs "M01 push bar" from the BIOGLOW project at "As fast as possible": the Advanced Driving Base with the M01 push bar (132 rigid bodies) on the BIOGLOW field (1,692 MuJoCo bodies), after the merge of `milestones` at 00ab2b9. Other build agents were running on the machine, and the build times moved a lot with them.

| What | Time |
|---|---|
| Loading the robot with the M01 push bar | 23 to 62 s |
| Building the FieldWorld | 43 to 73 s |
| Reset between runs | under 0.01 s |
| Run, 8.2 simulated s | 1.30 to 1.34 s per simulated second, 0.75x to 0.77x real time |
| Of that, `FieldWorld.step` | 1.22 to 1.25 s per simulated second |

Before the merge the same run took 4.8 to 5.1 s per simulated second. A profile showed 3.8 s of it in `FieldSim.frame_entries`, which called `np.allclose` once per field group (1,559 of them) at every frame. It now compares all groups in two array operations, and the app's share of a simulated second (the program, the hub, the sensors and the frames) is about 0.08 s. `FieldWorld.step` went from 2.2 to 1.2 s per simulated second with the merge, which brought the physics session's tire and motor changes.

The run is a little slower than real time, so the run-ahead playback does the work: the browser holds 2 s of frames, shows "Waiting for the simulation" when it catches up, and the run bar says the rate. The second and later runs start in about 2 s, because the field world is kept.

A frame's field entries are small. On BIOGLOW no model moved from where it's drawn in the M01 run, and the M12 cane's two bodies swing a little under gravity, so each frame had two `fg` entries, about 300 bytes.

## Checked in the browser

`uv run technik studio --no-browser --port 8783 "C:\Users\SD4\Documents\technik\projects\BIOGLOW 2026-27"`, Start "M01 push bar" with `m01.llsp3`, Run at 1x, in Playwright's Chromium at 1400 x 850, before and after the merge of `milestones`. The field and the robot with its push bar drew. The first Run showed "Building the field" in the score box for about a minute. The robot drove east, the push bar met the scan marker, and the robot turned left away from it. After the merge the run played at 0.7x to 0.9x with "Waiting for the simulation" between stretches, and the score box said "Score 20, M10 Fragile Microhabitats 20". A second Run started in about 2 s with the robot back at its start.

Two fixes came out of it. Frames that arrived while `runStarted` loaded the new scene with the attachment threw in `applyPoses`, so frames now wait for the scene. The score box kept "Building the field" through the run, so `runStarted` clears it.

The M01 model is held to the mat by Dual Lock, which `FieldWorld` welds, and `environment.yaml` names no M01 joint, so the scan marker can't move. The push bar meets it and the robot turns away, and M01 scores 0. See the requests below.

## Tests

`tests/test_fieldruns.py` has 6 tests, 4 of them `slow` with the LDraw library. They build one FieldWorld with the compact driving base on `examples/environments/bioglow-2026` and the team's docks, with the M10 spider habitat made a loose model, because every BIOGLOW model is welded until SIM-8. The robot drives into the habitat and pushes it more than 20 mm, and the last frame's `f` has it moved. The score after that run has M10 at 10, down from 20, because one habitat left its start. A second run with the same seed starts with the habitat back at its spot and draws the same values. A run with random changes records its seed and drawn values in `result.json`. The fast tests check the event lines and the TDL text `fit_text` writes. `tests/test_studio_field.py` checks the field's models, names and dock poses from `bioglow-2026`.

## Requests for the physics session

1. Mount attachments without rebuilding the field. `place_robot(pose)` takes no attachments, so each start position with other attachments builds a new `FieldWorld` (43 to 67 s). SIM-38's `place_robot(pose, attachments)`, or a robot that can be swapped in a built field, would make switching positions take seconds.
2. A public start convention. The app converts its start (the robot's model origin turned and moved) to `FieldWorld`'s footprint middle with `_owners[0].center`. `place_robot` could take a 4x4 for the model origin, or `FieldWorld` could expose the center.
3. A public list of field bodies. The app reads `_owners` (each model's name, `at`, assembly, mechanism and MuJoCo body ids) to send model poses to the page, because `part_poses()` multiplies one matrix per part (2,147 for BIOGLOW) in Python on every call. Something like `field_bodies() -> [(model, group, body id)]` and `field_body_poses() -> (N, 4, 4)` would do.
4. Contact, stuck and tip events (SIM-47). `events()` is always empty. The app shows contact and stuck events as soon as they come, using `kind`, `time_s` and `bodies` (or `model`), and it keeps every event of the run for the scoring.
5. Dual Lock release (SIM-8) and model joints. Every BIOGLOW model is welded, and `environment.yaml` names only the M12 cane joint (the other `joints` are `""`), so in a BIOGLOW run only the cane can move. The M01 scan marker, drone and LiDAR map need their joints named, and the marker needs to slide, before "M01 push bar" can score.
6. Speed (SIM-41). The M01 run is at 0.75x real time, and `FieldWorld.step` is 1.2 of its 1.3 s per simulated second.
7. A mat image for the color sensor. `bioglow-2026` has `mat: image: null`, so the app sets `world.env.mat` to the project field's mat image after building. A `mat` argument to `FieldWorld`, or the image in the environment folder, would make that unnecessary.
8. Docks and variant at reset (SIM-35). `reset` takes no docks or variant, so a dock change builds a new world.
9. Building a `FieldWorld` loads the model files in the app's process, so the app holds `studio.scene.PLACE_LOCK` for the whole build to keep Build tab placements from running alongside it. Placements wait up to a minute when a field build is running.

## Notes for the studio and environment work

- The starting project's `project.yaml` names `examples/fll/bioglow/field`. Pointing it at `examples/environments/bioglow-2026` would drop the season lookup, but that folder has no mat image, so the mat would have to move there first.
- Start positions whose attachments need the lift arm's pins pushed in (M02, M04, M05 and others marked `pins_pushed_in` in `handouts/missions.yaml`) don't place: the mount statements put the attachment on `front_frame_pin_1.b`, which the robot file already has in the frame. The run goes ahead with the robot's problem count in Output. `positions.yaml` needs the pin change, or the robot file a variant with the pins pushed in.
- `app.py` builds the field at startup with `studio_scene(folder, meshes)` and no docks, so it uses the season's team docks. A project with its own `docks` gets a second build when the page asks for the field.
