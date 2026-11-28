# Build notes: live runs (M14)

Branch `build/liveruns`, built on `build/shell`. This file records what's done, what's left, and what the environment, test runner and physics work need to know to build on live runs.

## Status

### Done

- The Program tab from the UX spec: the Blockly word-block editor with the app's category names, the Python editor (CodeMirror 5.65.16 with SPIKE 3 completion on Ctrl+Space and while typing), "Show as Python", "Export for SPIKE app (.llsp3)" and "Import from SPIKE app (.llsp3)". Block programs are saved as `.llsp3` and Python programs as `.py` in `programs/`, 700 ms after the last change.
- Run, Pause and Continue, Step (one 10 ms tick) and "Step to next block", Stop, Reset, and the speeds 0.25x, 0.5x, 1x, 2x, 4x and "As fast as possible". Ctrl+Enter runs, Ctrl+Shift+Enter pauses and Esc stops, from anywhere in the Program tab.
- Poses go to the browser 30 times per simulated second. The browser plays them at the chosen speed. When the simulation is slower than the playback, the browser holds 2 s of frames before it plays, shows "Waiting for the simulation" when it catches up, and the run bar says "running at 0.8x". The timeline shows simulated time in a light bar and played time in a dark bar, and dragging it after a run replays any moment.
- The running block in each running stack is colored in Blockly, with a "Running" label and "Go to running block". A Python run marks the line it's on.
- The hub panel: the light matrix and the text being written, the left, center and right buttons (the center button stops the program), the six ports with each device's values, a "Press" button on a force sensor, the program's `print` output with the simulated time of each line, and up to four plots from the run's port values with a marker at the played time.
- The score panel on the field view says "No environment, so there's no score." and shows "Perfect conditions" or "Random changes on". `window.studio.score.set(total, missions)` fills it.
- The watchdog stops a program whose simulated time hasn't moved for 3 s and says "Add a wait of 10 ms inside the loop", with the line of the loop.
- Python errors stop the run, open the Output tab with the traceback, and mark the line. A syntax error marks the line before the run and turns Run off. A program that uses an empty port gets "The program uses a motor on port C, and nothing is on port C. Assign it in Build, Ports." A robot that tips over gets "Robot tipped over at 12.4 s" in Output.
- Until environments land, the student drags the robot on the mat to set where it starts, or types x, y and heading. The mouse wheel turns the robot while it's dragged. The start position is kept for the session. Run settings has "Mat" with "Plain floor" and "Line oval, 1200 x 900 mm", and "Place on the line" puts the color sensor on the oval the way `physics.linefollow.run` does.
- "Save run" writes `runs/<date>-<time>-<program>/` with `run.glb`, `trace.json` and `result.json`. The ▾ next to it lists saved runs, and picking one replays it from `trace.json`. The server keeps the last 10 runs in memory.
- "Follow robot" and "Show the drive path" in the 3D view.

### Left for later packages or a later pass

- "Compare with run" (a saved run as a transparent copy of the robot) isn't done.
- Clicking the force sensor in the 3D view isn't done. The Ports tab's "Press" button presses it at 5 N.
- "My blocks" (custom blocks) has no category, because the block interpreter has no procedures.
- Block programs lose their workspace layout when saved, because `.llsp3` stacks are written at fixed positions by `to_project`.
- Undo and Redo in the editor header use Blockly's and CodeMirror's own histories.
- The "Program starts" setting (button presses or a force sensor press before the program runs) belongs to start positions in M16.
- "Referee setup" and environment variants in Run settings wait for M16. The "Random changes" switch turns on the `Realism()` defaults (gear play and tire slip). The Random changes panel is M17.
- The context bar's "Start position" shows "Where you left it" only, as the UX spec says for before M16.
- Blockly 10.4.3 loads from unpkg like the shell's libraries, so the page needs a network connection on first load.

## Measurements

Measured on November 25, 2026 on this machine, with about ten other build agents running at the same time, so the numbers are slower than on an idle laptop.

The time per simulated second comes from `uv run python scripts/liveruns_timing.py`. It runs each driving base's line follower on the line oval at "As fast as possible" and counts the program, the world step, the sensor reads and the frame recording, without building the world.

| Robot | Rigid bodies | Physics on (MuJoCo) | Physics off (kinematic) |
|---|---|---|---|
| Compact driving base | 20 | 0.09 to 0.12 s per simulated second, 8.6x to 10.6x real time | 3.9 to 6.2 s per simulated second |
| Advanced Driving Base | 122 | 0.32 to 0.45 s per simulated second, 2.2x to 3.2x real time | 92 to 245 s per simulated second |

The ranges are two runs of the script about 20 minutes apart. Before the pose change in "Notes for the physics session", the Advanced Driving Base ran at 0.8x real time with physics on.

Physics off uses `KinematicWorld`, which is much slower than MuJoCo on a driving base, because it splits each 10 ms tick into steps of at most 2 degrees of wheel turn and solves the joint graph in each one. Physics is on by default in Run settings.

Building the MuJoCo world takes 1 to 5 s per run, most of it in `to_mjcf` computing part inertias (`_part_inertia` calls `_mj` about 600,000 times for the Advanced Driving Base). The first Run in a session also loads the robot and its mechanism, which the page starts when the Program tab opens.

`uv run --with playwright python scripts/liveruns_timing.py --browser` runs the Advanced Driving Base line follower at 1x in headless Edge.

On November 25, 2026 the first frame appeared 2.0 s after Run, the 30.3 simulated seconds played in 30.4 s, and the simulation ran at 3.9x real time, so the run stayed ahead of the playback the whole time.

The checker repeated both measurements on November 25, 2026, after merging `build/liveruns`, with other build agents still running. With physics on, the compact driving base took 0.11 s per simulated second (9.1x real time) and the Advanced Driving Base took 0.34 s (2.9x). With physics off they took 8.4 s and 88 s, and the compact base's 8.4 s is slower than the range above because the machine was busier. In the browser the first frame appeared 1.8 s after Run, and 30.3 simulated seconds played in 30.4 s with the simulation at 4.0x real time. The full test suite passed, 189 tests in 142 s.

## Server module layout

| Module | What it holds |
|---|---|
| `studio/live.py` | `LiveRun`: one run in a thread, with `Control` for pause, step, stop and pacing, frame recording, the watchdog and `save`. `RunWorld` wraps the world. `load_robot`, `line_start`, `devices`, `replay` |
| `studio/programs.py` | Program files in `programs/`, `.llsp3` import and export, `check_python`, the Blockly toolbox with the app's category names, and `to_python` for "Show as Python" |
| `studio/program_tab.py` | `ProgramTab`, one per session: the Program tab's WebSocket messages, the frame pump, the robot cache, and the HTTP routes |

These changes are outside the three modules.

- `studio/app.py`: two lines send the messages in `program_tab.MESSAGES` to `program_tab.handle` and add `program_tab.routes()`.
- `data/web/studio.js`: `window.studio` holds the view, `send`, the token, `handlers` (called with every message after the shell handles it) and `onTab` (called with the tab name). `showTab` moves the 3D view into `#program-view` for the Program tab.
- `data/web/index.html`: the Program tab's markup, Blockly and the CodeMirror Python mode and hint addon from unpkg, `program.css` and `program.js`.
- `spike/editor.py`: `from_blockly` keeps Blockly's block ids in `Block.id`, and `to_blockly` writes them back, so the running block can be found.
- `spike/stubs/hub.py` and `spike/blocks/interp.py`: `button.pressed`, the "is button pressed" block and the "when button" hat read `hub.buttons`, which the hub panel sets.

## HTTP routes

| Route | Use |
|---|---|
| `GET /api/blockly` | `{definitions, toolbox}` for Blockly |
| `GET /api/program-export?p=<token>&name=<file>` | The program as a `.llsp3` download. A `.py` program is wrapped in a SPIKE App Python project |
| `POST /api/program-import?p=<token>&name=<file>` | The body is a `.llsp3`. Returns `{name}` or `{error}`. A SPIKE Python project becomes a `.py` file |
| `GET /mat/line-oval.png` | The line oval mat image, made once in the cache |

## WebSocket messages

### From the page to the server

| Type | Fields | Meaning |
|---|---|---|
| `programs_list` | | Answered with `programs` |
| `program_open` | `name` | Answered with `program` |
| `program_new` | `kind` (`blocks` or `python`), `name` | Makes a new program and opens it |
| `program_copy_example` | `name` | Copies a program from `examples/programs/` and opens it |
| `program_save` | `name`, `text` or `workspace`, `id` | Answered with `program_saved` or `program_save_failed` |
| `program_rename` | `name`, `to` | Renames and opens the program |
| `program_python` | `workspace` | Answered with `program_python` |
| `start_get` | `robot`, `have` | Answered with `start_pose`. With `robot: true` the server also loads the robot and sends `robot_info`, and `program_robot` unless `have` is the key of the robot the page already draws |
| `start_set` | `start` `{x, y, heading}`, `mat` | Sets the start position (mm and degrees) and the mat |
| `start_line` | | Puts the color sensor on the line oval |
| `start_move` | `to` `{x, y, heading}` | A drag step on the environment mat, in mat mm. The robot moves from its start toward `to` and stops where it first touches a wall or a mission model (`studio.placement.clear_along`). Answered with `start_pose` and `drag: true` |
| `start_push_wall` | `to` | `bottom`: turns the robot to the nearest 90 degrees and slides it against the bottom wall. `line`: slides it along the wall until its nearest edge is on the launch area's edge line, inside the area. Without `to`: squares it and slides it against the nearest wall. Answered with `start_pose` |
| `start_measure` | `wall_cm`, `line_cm`, `turn`, `area` | Typed numbers and arrow buttons. `wall_cm` and `line_cm` put the robot's nearest edge that many cm from the bottom wall and from the edge line (red or blue). `turn` turns it to that many degrees left of facing along the wall and keeps both distances. `area` picks the launch area the numbers are measured in. Answered with `start_pose` |
| `start_nudge` | `dx`, `dy`, `turn` | A key press in Move robot. `dx` and `dy` move the point between the wheels that many mm east and north on the mat. `turn` turns the robot that many degrees to the left, keeping both distances like the turn buttons on the FLL mat, or about the point between the wheels off it. A move that would put the robot inside a wall or a mission model it wasn't already inside doesn't happen. Answered with `start_pose` with `nudge: true` and `refused`, the reason when it didn't move, such as "The robot would go into the bottom wall, so it didn't move." |
| `path_preview` | `id`, `name`, `kind`, `text` or `workspace`, `settings` | Where the robot will drive with this program from the start on screen, with no mission models or walls in the way (`studio.preview`). The newest request wins while one is being worked out. Answered with `path_preview` |
| `route_plan` | `id`, `steer`, `spot`, `points` | Draw a route. `steer` is `middle`, `front` or `spot`, `spot` is `[ahead, left]` mm from the point between the wheels, and `points` are `{x, y, back, facing, arm: {port, degrees, speed}}` in mat mm, each where the steering spot goes. Solved from the start on screen by `studio.routes` and `spike.blocks.route`. Answered with `route_plan` |
| `route_make` | `steer`, `spot`, `points`, `name` | "Make the program": writes the route's word blocks as a new block program (`Route.llsp3`, `Route 2.llsp3`, ...), opens it, then runs it on the flat drive preview once per point. Answered with `programs`, `program` and `route_made` |
| `positions_list` | | Answered with `positions` |
| `position_pick` | `name` | Moves the start to a named start position from `positions.yaml`, sets the mat to `field` and saves the name as `last.start_position` in `project.yaml`. The position's attachments, program and launch area stay with the robot when it moves afterward. Writes the position's `place` and `warning` into `positions.yaml` when they changed. Answered with `start_pose` and `program_robot` |
| `position_save` | `name`, `area`, `program` | Saves the start on screen in `positions.yaml` as `{name, area, x, y, heading, attachments, program, place, warning}`, replacing a position with that name. `attachments` are the ones on the robot. Answered with `positions` and `start_pose` |
| `run_start` | `name`, `kind`, `text` or `workspace`, `settings`, `start` | Starts a run. `settings` is `{physics, seconds, mat, random_changes, speed}`, and `speed` 0 is "As fast as possible" |
| `run_played` | `run`, `t` | The simulated time on screen, every 200 ms. The run stays at most its lead ahead of it |
| `run_pause`, `run_continue` | `run` | |
| `run_step` | `run`, `until_block` | One tick, or ticks until the running blocks change |
| `run_stop` | `run`, `t` | Stop, and drop frames after `t`, the time on screen |
| `run_speed` | `run`, `speed` | |
| `run_button` | `run`, `button` (`left`, `center`, `right`), `down` | |
| `run_force` | `run`, `port`, `down` | Press or release a force sensor |
| `run_save` | `run` | Answered with `run_saved {folder}` and `runs` |
| `runs_list` | | Answered with `runs {saved: [{folder, glb}]}` |
| `run_replay` | `folder` | Sends the saved run as `run_started`, `run_frames` and `run_done` |

### From the server to the page

| Type | Fields | Meaning |
|---|---|---|
| `programs` | `files`, `examples` | Each is `{name, kind}` |
| `program` | `name`, `kind`, `text` or `workspace`, `check` | `check` is `{line, message}` for a Python syntax error |
| `program_saved` | `name`, `id`, `check` | |
| `program_python` | `text` | The Python version of a block program |
| `program_error` | `message` | Shown over the field view |
| `start_pose` | `start`, `mat`, `position`, `ref`, `mat_pose`, `blocked`, `measure`, `area`, `areas`, `attachments`, `program` | `position` is the named start position the robot is at, or null. With an environment, `ref` is `{point, forward}`, the robot's start point (midway between the drive wheels, mm) and forward heading as placed, and `mat_pose` is the start as that point and heading in mat mm. `blocked` lists a message for each wall or mission model the robot or its attachment is inside at this start, such as "The robot is in the bottom wall. Move it up 2 cm." While it isn't empty the page disables Run and `run_start` is answered with `run_refused`. `measure` is `placement.Measure.message()`: `{area, line, wall_cm, line_cm, wall_mm, line_mm, turn, facing, text, rulers, outside}`, such as text "5 cm from the bottom wall, 10 cm from the red line", facing "Facing along the wall" or "Turned 15° left", two `rulers` `{what, from, to, cm}` in mat mm from the robot's nearest edges, and `outside`, the warning when part of the robot is out of the launch area. `attachments` names the attachments on the robot and `program` the start position's program |
| `program_robot` | `key`, `instances`, `floor_y`, `attachments` | The robot the Program tab draws: robot.tdl.yaml with the start position's attachments, never the Build tab's file. The bare robot comes first while the one with attachments loads |
| `positions` | `positions`, `position` | The rows of `positions.yaml` |
| `robot_info` | `devices`, `floor_y`, `problems` | `devices` maps a port to `{name, id, label}`, where `label` is what a student calls it, such as "right wheel motor" |
| `path_preview` | `id`, `points`, `t`, `left`, `right`, `end`, `end_heading`, `seconds`, `reason`, `ms`, `start`, or `none`, or `busy` | `points` is the path of the point between the wheels in mat mm, one point every 3 mm or 2 degrees, `t` the time of each, `left` and `right` the robot's leftmost and rightmost points at each, and `end` the robot's outline at the end. `reason` is how the program ended (`finished`, `time-limit`, `stopped`, `error` or `no-wait`) and `ms` how long the preview took. `none` is a message when there's no path to show, and `busy` means a run holds the program lock, so the page asks again |
| `route_plan` | `id`, `offset`, `ports`, `start`, `start_ref`, `legs`, or `none` | `offset` is the steering spot `[ahead, left]` mm from the point between the wheels and `ports` the movement motor ports. `start` is the point between the wheels and the facing at the start, and `start_ref` the steering spot there. Each leg has `center` and `heading` (where the point between the wheels ends and the way the robot faces), `turned` (the wheels' point after the first turn), `ghost` (the robot's outline there), `ref` (where the steering spot ends after rounding) and `note` (a message for the student, or empty) |
| `route_made` | `name`, `text`, the `route_plan` fields, `ref_path`, `center_path`, `ends`, `misses` | `text` is the word-block text. `ref_path` is the steering spot's path in the drive preview of the whole program, `ends` where the spot is once the program has done each point's blocks, and `misses` how far that is from each drawn point in mm |
| `run_preparing` | `run` | The server is building the world |
| `run_refused` | `message`, `line` | The run didn't start |
| `run_started` | `run`, `program`, `kind`, `settings`, `start`, `conditions`, `instances`, `source`, `floor_y`, `problems`, `devices`, `replay`, `replay_match` | `instances` are `{id, part, mesh, group, m}`: the placed matrix and the rigid body it belongs to. `source` is the program as it ran, which a replay shows read-only. `replay_match` is `{launch, name, missions}` for a launch of a saved match, the missions that launch scored |
| `run_frames` | `run`, `frames`, `sim_t`, `rate`, `throttled`, `lead` | New frames since the last message, about every 33 ms |
| `run_done` | `run`, `reason`, `message`, `line`, `block`, `t`, `wall`, `rate` | `reason` is `finished`, `time-limit`, `stopped`, `error` or `no-wait` |

A frame is `{t, g, ports, blocks | line, light, write, out}`. `g` holds one 4x4 matrix per rigid body in glTF axes, column-major, 5 decimals, and the page draws each instance at `g[group] * m`. `ports` maps a port to `{kind: motor, angle, speed, abs}` or `{kind: color, color, reflection}`, `{kind: distance, distance}` or `{kind: force, force}`. `light` is the 5x5 matrix when it changed, `write` the text sent to `light_matrix.write`, and `out` a list of `[t, text, kind]` with kind `print`, `app` or `error`. The Advanced Driving Base has 122 rigid bodies, so a frame is about 14 KB as JSON.

## Environment mat and start positions

With an environment in `project.yaml`, Run settings' "Mat" has a third choice, "<environment name> mat" (value `field`), and it's the default. The MuJoCo world's origin is then the mat's south-west corner. `studio.field.physics_mat` loads the mat image as a `physics.world.Mat` with `origin_mm` at (0, mat height), and `RunWorld` passes it to `physics.world.Environment`, so the color sensor reads the mat image at its spot on the mat. With physics off this is the whole world. With physics on, the run uses `FieldWorld` with the mission models (docs/build/fieldruns.md).

A start position in `positions.yaml` gives `x`, `y` (mat mm) and `heading` (0 east, 90 north) of the point midway between the drive wheels, the way `examples/fll/bioglow/handouts/missions.yaml` gives them. `studio.field.reference` finds that point and the forward heading on the placed robot: the first drive motor in port order is the left one, as in SPIKE movement pairs, so forward is (left wheel - right wheel) x up. For the Advanced Driving Base that's (-32, 0) mm and 0 degrees, the same direction `testing.world.forward` finds by driving the robot. `start_from_mat` and `mat_from_start` convert between that pose and `live.Start`. On the environment mat the start box shows and takes the wheel-midpoint pose in mat mm.

A row also holds `area`, `attachments` (each `{file, mount}`) and `program`. A run with physics on the environment's mat mounts them on the robot with their mount statements (docs/build/fieldruns.md).

The Program tab's context bar lists the start positions. The project's `last.start_position` is applied when the page first asks for the start.

## Drive path preview

`studio/preview.py` runs the program on a `VirtualHub` like a live run (`PreviewRun` is a `LiveRun`), but the hub's world is `DriveWorld`: the robot's pose on the mat, moved only by its two drive wheels. Each tick it reads how far each drive motor turned, works out how far each wheel rolled, and moves the point between the wheels forward by the average and turns the robot by the difference over the track width. Mission models, walls, tire slip and every other contact are left out. Arm motors run and take their time but don't move the robot. The color sensor reads the mat image at its spot through `physics.world.Environment.read`, and the distance sensor sees nothing. A program that never ends previews its first 30 s, or the Run settings' time when that is shorter, and a preview that takes more than 3 s of wall time is cut short.

A braking stop ("stop moving", and any motor stop with BRAKE) slows the drive motors the way a run with physics on does, not along the hub's deceleration ramp. With physics on, the hub shorts the motor's leads, and the back EMF pushes against the turning with the stall torque times speed over the no-load speed. `DriveWorld` is a dynamic world for the two drive motors and replaces a braking motor's reference with `Brake`: the robot's forward speed and turning rate slowed by that torque, by the caster balls sliding, and by the tires' turning friction (torsion plus the tire edges sliding), on the robot's mass and turning inertia as `physics.world` weighs the parts. Before this, the preview robot turned 3.5 degrees past a gyro stop at 10 % speed and about 30 degrees past it at 30 %. Physics turns 1.2 to 1.8 and 6.3 to 7.4 degrees past. The preview now turns 1.4 to 1.7 and 5.5 to 7.1 degrees past for turns of 30 to 120 degrees.

The wheel numbers come from the assembly: the drive motors and wheels of `testing.world.drive_motors`, each wheel's radius from its largest wheel or tire part, and the motor joint's axis. A SPIKE angle is clockwise positive and the output turns by minus that angle about the joint's axis, so a wheel's middle moves `-angle * r * (axis x up)`. For the BIOGLOW robot that's 88 mm wheels 144 mm apart.

`KinematicWorld` wasn't used because it moves the mechanism's parts but not the robot over the floor, and a tick of a large model can take seconds. A MuJoCo world with only the floor takes seconds to build for each robot with attachments and runs at a few times real time.

M01 push bar's 8.2 s program previews in 9 to 25 ms on the BIOGLOW robot with its attachment, and up to 135 ms while the field world builds in the background. In the browser a key press shows the new path 80 to 150 ms later: about 50 ms for `start_nudge` (the wall and model check and the launch area numbers), and 30 to 50 ms for `path_preview`.

The page draws the preview in orange: a strip along the path of the point between the wheels with small arrow heads every 12 cm, a faint band between the robot's leftmost and rightmost points, and a dashed outline of the robot at the end. After a run the real path of the point between the wheels is drawn in blue on top, narrower, with a one-line legend under the field. View > "Show the drive path" turns both off; it's on by default and kept per browser.

## Pacing

The run's thread never waits for real time. Before each tick it waits while the run is paused, or while it's more than its lead ahead of the time on screen: 0.5 s times the speed when it runs faster than the playback, and 2.5 s times the speed when it doesn't, so the page can hold 2 s of frames. At "As fast as possible" it doesn't wait. `rate` is simulated seconds per wall second, not counting the waits.

## Notes for the environment package (M16)

- The score panel is `window.studio.score.set(total, [{name, points}])` and `window.studio.score.clear()`. Missions at 0 are left out.
- `RunWorld` in `live.py` builds on `FieldWorld` through `FieldSim` (docs/build/fieldruns.md). The field models' poses go in each frame as `f` and `fg`, separate from the robot's `g`.
- `result.json` has `environment` and `score` after a run on an environment, and `random_changes` with the seed and the drawn values.
- Start positions are `live.Start(x, y, heading)` in mm and degrees, applied to the robot as placed in its model file. M16's start positions can replace the session start and the "Where you left it" context bar entry.

## Notes for the physics session

- `MujocoWorld.poses` inverts one 4x4 per body on every call, and `body_pose` calls it for one body, so every sensor read and `tilt_angles` computed all 122 body poses of the Advanced Driving Base. `live.py` subclasses `MujocoWorld` as `FastPosesWorld`, which computes the poses once per physics step with numpy on all bodies. That took the Advanced Driving Base line follower from 0.8x to above 2x real time. The same change in `world.py` would help every caller.
- Live runs use `step(0.01, refs)`, `poses`, `motor_angle`, `sensor_ray`, `ray` and `Environment.read` as they are now, and move the free joint in `qpos` for the start position. SIM-38's `reset`, `place_robot`, `press_force_sensor` and `state` would replace that code and the forced sensor value used for "Press".
- `KinematicWorld` takes 90 to 245 s per simulated second on the Advanced Driving Base, so physics off isn't usable on it.

## Dependencies

None added. Blockly 10.4.3 and the CodeMirror 5.65.16 Python mode and hint addon load from pinned unpkg URLs.

## Testing

`tests/test_liveruns.py` has 16 tests. Program files, `.llsp3` import and export, the syntax check, the toolbox and "Show as Python" (a program with every block in the table compiles) need no LDraw library. The run engine tests use the compact driving base and need the library: frames and output, pacing with step and stop, the watchdog, Python errors with the line and the port message, the running block, the running Python line, saving a run, and the start position. `test_adb_line_follower_plays_live` and `test_program_tab_messages` are marked `slow`. The first checks that the Advanced Driving Base's color sensor stays within 3 cm of the line, and the second runs the WebSocket messages through Starlette's TestClient.

The browser was checked with Playwright in headless Edge at 1280x600: the Python and block editors, Run, Pause, Step, Stop, Save run and replay, the watchdog, the syntax check, Show as Python, plots and Show path.
