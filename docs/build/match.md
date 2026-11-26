# Build notes: the Match tab

Branch `worktree-agent-a0677e51373b6ba38`, built on `milestones` after its merge of da7e80c, which brought the FieldWorld API the match needs: `place_robot(pose, attachments)`, `reset(docks=, variant=)`, `origin_pose`, `robot_center`, `field_body_poses` and `set_mat`. This file records what the Match tab does, how a match runs, the message format, and what's left.

Branch `worktree-agent-aa7fdcc6418d79c4f` moved the match to `FieldWorld`'s public calls on November 26, 2026: `robot_areas` and `robot_boxes` for the home checks, `move_body` for the referee setup, `remove_body` for pieces the referee takes, and event lines for each launch.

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
2. Reset the field once, with the match's seed, random changes, docks and variant. With "Random" referee setup, each piece in environment.yaml's `referee_setup` is placed with `FieldWorld.move_body(body, pose, start=True)`, from a draw seeded by the match's seed. A piece with `choices` goes to one of them, `anywhere_mm` moves it up to that far from its spot, and `turn_deg` turns it. A turn of 180 degrees faces the piece one way or the other, and a smaller turn is drawn from that range either way. `move_body` refuses a body that's part of a larger rigid model, and the result lists those pieces as left at their standard spot.
3. For each launch: add its change time to the clock, check that the robot is in the home section the launch starts from, set the robot down with `FieldSim.use_robot`, and run the program as a `LaunchRun`, a `LiveRun` whose world is the field as the last launch left it. The program's time limit is the time left in the match. A launch whose program starts on a button or force sensor press gets the presses at 0.1 s.
4. Ten times per simulated second `LaunchRun` checks the robot and everything it touches against the home sections with `FieldWorld.robot_areas` (`matchrun.home_now`). The robot has left home once it's partly outside and 30 mm from where it started, because a robot set down across the home line settles a few millimeters. When it's completely in a home section after that, `rules.launch_ended` ends the launch.
5. A program that ends with the robot outside home is an interruption: `rules.interrupt` decides the token, `rules.Tokens` counts it, and the robot goes back to the home section "Comes back to" names, if the rule allows it. The last launch set to "Stops in place" loses no token. A launch that runs past the match length ends the match where it stands. Rule 15 gives the pieces the robot holds to the referee: each body touching the robot that belongs to a loose model, a model whose Dual Lock or dock let go during the match, or a team piece leaves the field with `FieldWorld.remove_body`. A body that's part of a larger rigid model can't be removed alone, and the result says it stayed.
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

The first version checked home with `FieldWorld.field_state()`, which takes 110 to 180 ms on BIOGLOW, and the launches ran at 1.8 s per simulated second. The home check now calls `FieldWorld.robot_areas`, which reads only the robot and what it touches (under 3 ms on BIOGLOW). The app no longer reads the state adapter's private tables or clears `world._adapter` after a robot swap, because `place_robot` refreshes the adapter itself.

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
| `match_done` | `run`, `folder`, `result`, `error` | The result as saved. Each launch has `events`, its event lines such as "Hit M03 Flip the Rock at 1.6 s" |
| `match_error` | `message` | Shown at the right end of the top bar |

`run_replay` in the Program tab also takes `folder: results/<match>/launch-N`.

## Files

| File | What it holds |
|---|---|
| `studio/match.py` | Plan files, the rules engine's view of a plan, problems, the timeline, the starter plan |
| `studio/matchrun.py` | `MatchRun`, `LaunchRun`, the fast home check, random changes for the field, saving and reading results |
| `studio/match_tab.py` | The Match tab's WebSocket messages and the frame pump |
| `data/web/match.js`, `match.css` | The planner, the match on the field, the result and the Random changes panel |
| `tests/test_match.py` | 10 tests, 1 of them `slow` |

Outside those: `live.py` gains `LiveRun.make_world`, `FieldSim.use_robot`, `FieldSim.docks`, `FieldSim.variant` and `event_line`. `program_tab.py` swaps robots on the built field, refuses runs during a match and replays launches from `results`. `project.py` adds the `results` folder and seeds the starter plan. `studio.js` puts the 3D view in the Match tab and has `eventList`, the event list the score box and the match result share. `environment/state.py` adds the wheel-lift, snag, release and latch event kinds. Nothing in `src/robotbench/physics/` changed.

## Tests

`tests/test_match.py`:

- Plan problems from the rules engine: an attachment in the other home section, a launch that starts in the other home section, "Stops in place" on a launch with one after it, and a missing start position.
- Timeline totals: the first launch has no change before it, a launch not run yet takes no time, and a 162 s plan is 12 s over.
- Plan files round trip, file names, and the BIOGLOW starter plan in a new project.
- Start presses and the random changes the field gets.
- The token rule: an interruption out on the field takes a token (6 to 5, "Precision tokens 5 left, 50 points"), a launch that comes back loses none, the last launch set to stop in place loses none, and the same launch set to come back loses one.
- The referee setup: a body `move_body` accepts is placed from the match's seed, the same seed places it the same way, and bodies that are part of a larger model are listed as left at their standard spot.
- The referee takes held pieces: a loose piece and a model whose Dual Lock let go are removed, a model still held to the mat stays, and a piece that's part of a larger model is listed as staying.
- The saved result: `result.json` with each launch's event lines, `launch-1/trace.json`, `list_results` and `read_result`.
- `slow`: the starter plan on BIOGLOW with the real robot and attachments. It checks that the field is reset once with the plan's docks, that launches 2 and 3 put another robot on the same field and every mission model keeps its place through each swap, that the match clock is program time plus the two 8 s changes, and that the total adds up. It skips when FieldWorld lacks the API (`matchrun.physics_ready`). It takes about 70 s.

`uv run pytest -q` passed on November 26, 2026: 421 passed and 1 skipped in 6 minutes.

## Checked in the browser, November 26, 2026

The same check on a scratch copy of the BIOGLOW project, port 8785, at 1400 x 850, with the starter plan "Three launches, left side". The match scored 60: M10 10 points in launch 1, 50 points for 5 tokens, and nothing for inspection. M10 is down from 20, because the spider habitat now comes loose from its Dual Lock and moves 249 mm. Launch 1 (M01 push bar) was interrupted outside home at 8.2 s and lost a token. Launch 2 came back to left home at 4.2 s. Launch 3 stopped in place.

Launch 1's result listed "M01 Drone Survey came loose at 1.1 s", "Hit M01 Drone Survey at 1.1 s", "A wheel came off the mat at 2.4 s" and "4 more". Launch 2 listed "Hit the wall at 0.0 s", "Stuck against M03 Flip the Rock from 1.6 s" and "Hit M03 Flip the Rock at 1.6 s". The first check showed launch 2's lines at 8.2 and 9.8 s, because the field's clock runs on through the match, so a launch's lines now count from the launch's start.

With "Random" referee setup the match also scored 60, and the notes said "The referee setup placed the M02 stalk turned 180 degrees." and "The simulation can't move the M04 katydid, M04 leaf-1 and M04 leaf-2 on their own yet, so they started at the standard spot."

## Checked in the browser, first version

`uv run robotbench studio --no-browser --port 8784` on a scratch copy of `Documents\robotbench\projects\BIOGLOW 2026-27`, in Playwright's Chromium at 1366x650, 1280x600 and 1093x520. The planner, the running match, the result and the Random changes panel have no horizontal scroll, and no button or label is cut off. The match setup panel and the result scroll inside themselves at 1093x520. Adding M06 rear bumper as launch 4 showed "Launch 4 starts in the right launch area, and launch 3 comes back to left home." with a cross on the row, and "Run match anyway (1 problem)". Deleting it and clicking Undo brought it back.

The starter plan scored 70: M10 20 points in launch 1, 50 points for 5 tokens, and nothing for inspection. Launch 1 (M01 push bar) ended 8.2 s in, outside home, and lost a token. Launch 2 came back to left home at 4.3 s. Launch 3 stopped in place. "Replay" on launch 2 opened the Program tab with `m03.llsp3` and played the launch.

Fixes from the browser check: the page asks for its plans when the socket opens, so a page that opens on the Match tab isn't empty; the setup panel's rows lost a padding they picked up from the app's `.row` class; the timeline's "150 s" no longer wraps; the planner says "Loading the match plan" until the plan arrives; and "Replay" opens the launch's program.

## What's left

- Inspection points come from the plan's "Equipment fits in one launch area" box, which the team ticks. The app has no saved inspection layout to check it against.
- The M04 katydid and leaves aren't placed by the random referee setup, because they're bodies of the rigid M04 model. See the requests below.
- The starter positions for M03 and M09 put the robot 4 mm and 51 mm outside the left launch area. The result lists this as a note and still counts the points. `positions.yaml` needs those starts moved, which belongs with the mission pages.
- The result has no top view of the field at the end of the match, and clicking a mission doesn't color its models.
- Launch rows can't be dragged to reorder. "Move up" and "Move down" do it.
- "Run this launch" from a planner row, to measure one launch without running the match, isn't there. A match run measures every launch.
- The UX spec's 1920x950 layout (the full table and a top view under the setup panel) isn't done. The tab uses the Chromebook layout at every size.

## Requests for the BIOGLOW environment

Done since the last version of this file: `place_robot` refreshes the field-state adapter, `robot_boxes` and `robot_areas` replace the private table reads, and `move_body` and `remove_body` exist. What's left belongs to the BIOGLOW missions session, which owns `examples/environments/bioglow-2026`.

1. The M04 katydid, leaf-1 and leaf-2 need their own model entries with `mount: loose`, so `move_body` can place them for the referee setup. They're bodies of the rigid `m04` model now, and `move_body("m04.katydid")` raises.
2. The M14 seeds need one model entry each with `mount: loose`. `m14-seeds` holds seed-1 to seed-4 as one rigid model, so the referee can't take one seed the robot holds.
