# Build notes: the Match tab

Branch `worktree-agent-a0677e51373b6ba38`, built on `milestones` after its merge of da7e80c, which brought the FieldWorld API the match needs: `place_robot(pose, attachments)`, `reset(docks=, variant=)`, `origin_pose`, `robot_center`, `field_body_poses` and `set_mat`. This file records what the Match tab does, how a match runs, the message format, and what's left.

## What's done

- The match planner. A plan is a list of launches. Each launch names a start position from `positions.yaml`, which gives the launch area, the home section, the attachments and the program. The plan adds "Comes back to", "Program starts" and the change time before the launch. Rows are selected by clicking, and "Add launch", "Duplicate launch 2", "Move up", "Move down" and "Delete launch 2" sit under the table. "Undo delete of launch 2" brings a deleted launch back.
- The 150 s timeline across the top, with a block for each launch and each change at the table. A measured launch time is a plain block, an estimate is striped, and a launch that hasn't run takes no time. Time past 150 s shows as a red block, and the legend says "The plan is 162 s, 12 s over the match length."
- The problems under the table come from `rules.plan_problems`: an attachment stored in the other home section, a launch that starts in a different home section than the last launch came back to, "Stops in place" on a launch that isn't the last one, and a plan over the match length. Missing start positions and programs are added. The row at fault gets a cross in its # cell and a red border on the cell, and the run button reads "Run match anyway (1 problem)".
- Match setup: each attachment's home section, the dock for each of M13 to M15 (picking a model already on another dock swaps the two), the referee setup, the variant, the inspection claim "Equipment fits in one launch area (20 points)", and "Random changes", which opens the Random changes panel.
- Plans are saved as `matches/<name>.yaml` 300 ms after each change. "More" holds "New plan", "Rename plan" and "Delete plan", which moves the file to `.trash`.
- A new BIOGLOW project gets the plan "Three launches, left side": M01 push bar, M03 push frame and M09 ramps, with estimates from the mission pages' routes (12, 8 and 13 s, 49 s with the two changes). These three are the left-side launches whose attachments mount without the lift arm's pins pushed in. The scratch copy used for the browser check was seeded the same way.
- Running a match. The launches play one after another on one field world, and the field state carries over. Before each launch the robot is set down at the launch's start position with that launch's attachments. The match clock is program time plus change time. The 3D view plays the whole match at 1x, 2x or 4x, change times pass at 6 times the speed, and the launch list on the left marks the launch that's running and says how each one ended. "Skip to result" jumps to the end, and "Stop" stops the match.
- The match result: the total at 28 px, mission points, inspection points, "Precision tokens 5 left, 50 points", interruptions and time used. Then the timeline with the real launch times and a red mark at each interruption, the mission table (scored missions first, the launch that scored each one, and each condition with "Passed" or "Failed" and what was measured), the launches with how each ended and a "Replay" button, and the rule notes. "Run again" runs the plan again. "Saved results" in the planner opens any saved result.
- Results are saved in `results/<date>-<time>-<plan>/result.json`, with `launch-N/trace.json` for each launch. "Replay" opens the launch in the Program tab, with its program, and plays it with the field as it was when the launch started. After a match, each launch's measured program time is written into the plan.
- Random changes for a match: the twelve changes with Off, A little and A lot, the "Perfect conditions" and "Practice table" presets with "(changed)", and "Show numbers". It is off by default. The Tests tab on `milestones` doesn't have this panel yet, so the Match tab has its own, built from `testing.changes`.

## How a match runs

`studio/matchrun.py` holds `MatchRun`, which runs in a thread:

1. Load the robot with launch 1's attachments (`live.load_robot`) and get the Program tab's `FieldSim` for it. The Program tab and the match share one field world, because each one holds the whole field.
2. Reset the field once, with the match's seed, random changes, docks and variant.
3. For each launch: add its change time to the clock, check that the robot is in the home section the launch starts from, set the robot down with `FieldSim.use_robot`, and run the program as a `LaunchRun`, a `LiveRun` whose world is the field as the last launch left it. The program's time limit is the time left in the match. A launch whose program starts on a button or force sensor press gets the presses at 0.1 s.
4. Ten times per simulated second `LaunchRun` checks the robot and everything it touches against the home sections with `rules.home_status`. The robot has left home once it's partly outside and 30 mm from where it started, because a robot set down across the home line settles a few millimeters. When it's completely in a home section after that, `rules.launch_ended` ends the launch.
5. A program that ends with the robot outside home is an interruption: `rules.interrupt` decides the token, `rules.Tokens` counts it, and the robot goes back to the home section "Comes back to" names, if the rule allows it. The last launch set to "Stops in place" loses no token. A launch that runs past the match length ends the match where it stands.
6. If the next launch needs the other home section, the match stops with "Launch 3 couldn't start. It needs the right launch area, and the robot came back to left home."
7. After the last launch the field is scored with `scoring.score`, with the tokens left and the inspection points. Each launch is also scored when it ends, so the result can say which launch scored each mission.

The robot's motors start each launch from the joint angles the last launch left, because a new hub starts its motors at 0 and FieldWorld's motor joints carry over.

`FieldSim.use_robot` swaps the robot on a built field (`FieldWorld.place_robot(pose, attachments=mech)`). The Program tab now uses it too: picking a start position with other attachments swaps the robot on the field world it has instead of building a new one, which took 43 to 67 s. Every Program run resets the field with the project's docks and the default variant (`FieldSim.docks` and `FieldSim.variant`), so a match with other docks doesn't carry into the next Program run.

A run in the Program tab is refused while a match runs, and a match is refused while a Program run is going.

## Speed

Measured on November 26, 2026 with the starter plan on the BIOGLOW field, with other build agents running.

| What | Time |
|---|---|
| Loading the robot with one attachment | 7 to 9 s |
| Building the field world, first match only | 29 to 31 s |
| Setting the robot down with other attachments | about 1.5 s |
| Launch 1, 8.2 simulated s | 2.1 s, 0.26 s per simulated second |
| The whole first match, from "Run match" | 63 s |
| The second match, robots and field kept | about 25 s |

The first version checked home with `FieldWorld.field_state()`, which takes 110 to 180 ms on BIOGLOW, and the launches ran at 1.8 s per simulated second. `matchrun.robot_boxes` reads only the robot's box and its contacts from the state adapter's tables, and that took the launches to 0.26 s per simulated second.

## Messages

### From the page to the server

| Type | Fields | Answer |
|---|---|---|
| `match_list` | | `match_plans {plans: [{file, name}], results: [{folder, heading, total}], running}` |
| `match_open` | `file` | `match_plan {file, plan, info}` |
| `match_save` | `file`, `plan` | `match_plan` with the problems and timeline worked out again |
| `match_new` | `name` | `match_plans`, then `match_plan` for the new file |
| `match_delete` | `file` | `match_plans` |
| `match_run` | `file` | `match_started`, then the messages below |
| `match_stop` | | |
| `match_result` | `folder` | `match_result {folder, result}` |

`info` holds `positions` (each with its area, home section, attachments and program), `problems` (`{launch, text}`, launch 0 for the whole plan), `timeline` (`{length, total, over, blocks}`), `homes`, `docks` (each with the model on it and the models it accepts), `variants`, `variant`, `equipment` (`{file, name, home}`), `changes` and `presets` for the Random changes panel, and `physics`, the missing FieldWorld methods or null.

### From the server during a match

| Type | Fields | Meaning |
|---|---|---|
| `match_started` | `run`, `file`, `name`, `length`, `launches` | The launches as planned |
| `match_status` | `run`, `text` | "Loading the robot for launch 2", "Building the field..." |
| `match_launch` | `run`, `n`, `start_s`, `instances`, `field`, `floor_y` | A launch's robot, as in `run_started` |
| `match_frames` | `run`, `n`, `frames` | Frames `{t, mt, g, f, fg, ev}`. `mt` is the match clock |
| `match_launch_done` | `run`, `n`, `kind`, `text`, `seconds`, `tokens` | `kind` is home, interrupted, stop, match-end, stopped, error or not-run |
| `match_done` | `run`, `folder`, `result`, `error` | The result as saved |
| `match_error` | `message` | Shown at the right end of the top bar |

`run_replay` in the Program tab also takes `folder: results/<match>/launch-N`.

## Files

| File | What it holds |
|---|---|
| `studio/match.py` | Plan files, the rules engine's view of a plan, problems, the timeline, the starter plan |
| `studio/matchrun.py` | `MatchRun`, `LaunchRun`, the fast home check, random changes for the field, saving and reading results |
| `studio/match_tab.py` | The Match tab's WebSocket messages and the frame pump |
| `data/web/match.js`, `match.css` | The planner, the match on the field, the result and the Random changes panel |
| `tests/test_match.py` | 8 tests, 1 of them `slow` |

Outside those: `live.py` gains `LiveRun.make_world`, `FieldSim.use_robot`, `FieldSim.docks` and `FieldSim.variant`. `program_tab.py` swaps robots on the built field, refuses runs during a match and replays launches from `results`. `project.py` adds the `results` folder and seeds the starter plan. `studio.js` puts the 3D view in the Match tab. Nothing in `src/technik/physics/` or `src/technik/environment/` changed.

## Tests

`tests/test_match.py`:

- Plan problems from the rules engine: an attachment in the other home section, a launch that starts in the other home section, "Stops in place" on a launch with one after it, and a missing start position.
- Timeline totals: the first launch has no change before it, a launch not run yet takes no time, and a 162 s plan is 12 s over.
- Plan files round trip, file names, and the BIOGLOW starter plan in a new project.
- Start presses and the random changes the field gets.
- The token rule: an interruption out on the field takes a token (6 to 5, "Precision tokens 5 left, 50 points"), a launch that comes back loses none, the last launch set to stop in place loses none, and the same launch set to come back loses one.
- The saved result: `result.json`, `launch-1/trace.json`, `list_results` and `read_result`.
- `slow`: the starter plan on BIOGLOW with the real robot and attachments. It checks that the field is reset once with the plan's docks, that launches 2 and 3 put another robot on the same field and every mission model keeps its place through each swap, that the match clock is program time plus the two 8 s changes, and that the total adds up. It skips when FieldWorld lacks the API (`matchrun.physics_ready`). It takes about 70 s.

`uv run pytest -q` passed on November 26, 2026: 363 passed and 1 skipped in 8 minutes.

## Checked in the browser

`uv run technik studio --no-browser --port 8784` on a scratch copy of `Documents\technik\projects\BIOGLOW 2026-27`, in Playwright's Chromium at 1366x650, 1280x600 and 1093x520. The planner, the running match, the result and the Random changes panel have no horizontal scroll, and no button or label is cut off. The match setup panel and the result scroll inside themselves at 1093x520. Adding M06 rear bumper as launch 4 showed "Launch 4 starts in the right launch area, and launch 3 comes back to left home." with a cross on the row, and "Run match anyway (1 problem)". Deleting it and clicking Undo brought it back.

The starter plan scored 70: M10 20 points in launch 1, 50 points for 5 tokens, and nothing for inspection. Launch 1 (M01 push bar) ended 8.2 s in, outside home, and lost a token. Launch 2 came back to left home at 4.3 s. Launch 3 stopped in place. "Replay" on launch 2 opened the Program tab with `m03.llsp3` and played the launch.

Fixes from the browser check: the page asks for its plans when the socket opens, so a page that opens on the Match tab isn't empty; the setup panel's rows lost a padding they picked up from the app's `.row` class; the timeline's "150 s" no longer wraps; the planner says "Loading the match plan" until the plan arrives; and "Replay" opens the launch's program.

## What's left

- Inspection points come from the plan's "Equipment fits in one launch area" box, which the team ticks. The app has no saved inspection layout to check it against.
- The referee setup is stored and shown in the result, and the result says it isn't simulated. FieldWorld can't move single bodies such as the M04 katydid at reset.
- Pieces the robot holds when it's interrupted stay on the field. The result says so. Rule 15 gives them to the referee.
- The starter positions for M03 and M09 put the robot 4 mm and 51 mm outside the left launch area. The result lists this as a note and still counts the points. `positions.yaml` needs those starts moved, which belongs with the mission pages.
- The result has no top view of the field at the end of the match, and clicking a mission doesn't color its models.
- Launch rows can't be dragged to reorder. "Move up" and "Move down" do it.
- "Run this launch" from a planner row, to measure one launch without running the match, isn't there. A match run measures every launch.
- The UX spec's 1920x950 layout (the full table and a top view under the setup panel) isn't done. The tab uses the Chromebook layout at every size.

## Requests for the physics session

1. `FieldWorld.field_state()` keeps its `FieldStateAdapter` after `place_robot` swaps the robot, and the adapter holds the old robot's MuJoCo geom ids. `FieldSim.use_robot` clears `world._adapter` after a swap. `place_robot` with attachments could do that itself.
2. A cheap "robot and what it touches" readout. `field_state()` takes 110 to 180 ms on BIOGLOW, so the match reads the adapter's private tables (`_box`, `geom_names`, `bodies`) to check home ten times per simulated second. A public `robot_boxes()` that returns the robot's box and the boxes of the bodies touching it would replace that.
3. Moving single bodies at reset, for the referee setup (M04 katydid and leaves, M02 stalk).
4. Removing a body from the field, for pieces that go to the referee after an interruption.
