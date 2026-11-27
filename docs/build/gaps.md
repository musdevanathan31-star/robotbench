# Walk-through gaps

Each package keeps its own section here: what is done and what is left from the November 26 walk-through.

## build

Branch `gaps/build`. Message details are in docs/build/builder.md, under "Attachments on the robot".

### Done

- An attachment opens on the robot. The robot is drawn in its own colors made lighter and can't be edited. Show robot, at the top right of the 3D view, turns it off until the page reloads.
- Put on robot (toolbar, attachments only): click a hole or peg on the attachment, then a hole on the robot. The hookup is saved in the attachment file's new top-level `mount:` block (docs/tdl.md). The anchor's `place` pose is set to match, so the file stays in the robot's coordinates. A second hookup that lines up is added to the first; one that doesn't replaces it, and the hint says so. More > Take it off the robot removes the block.
- The first part of an empty attachment goes straight onto the robot: pick a part, its end hole is already picked in the box, click a hole on the robot.
- `live.fit_text` uses the attachment file's `mount:` when a start position's attachment entry has no `mount`. The mounts already in positions.yaml still win.
- Try it on the field (toolbar) goes to the Program tab with the start position that uses the attachment (the Program tab's own position when it does), picks it in the Start list, waits for the robot and program, and presses Run. When no position uses the attachment, a dialog asks which one should. More > Use it at a start position opens the same dialog without running.
- New attachment asks for the name in a dialog, not a browser prompt.
- The More menu closes after a pick.
- Pick box: the end hole (`hole[1]`) is picked when the part arrives, so the student clicks straight on the model. A click within 28 px of a hole or its arrow picks it. Arrows are bigger and the picked one is orange. The hint changes after each step. On screens under 560 px tall the box is 190 by 120 px.
- A new part starts on the first fit that doesn't go through another part. The hint says "Press ▶ to try another way it fits." while there is more than one fit.
- Labels for parts that go through others are merged into one per part: "Beam 9 goes through Beam 5 and Long pin". Check rows say "Beam 9 goes through Frame 5x7." with "Press ▶ next to Fit to try another way it fits, or press Undo." under them.
- "Used in this model" is redrawn on every file switch and after every change.
- The Text tab is hidden unless More > Show the model text (for coaches) is on. Check rows link to the text only then.
- Motors and sensors are named by place in Ports, Try and Describe: "left wheel motor", "back arm motor", "right color sensor". Ports uses "Unplug" and "Not plugged in". Try labels its speed box "Speed".
- Describe details list the part count, what is on each port, and the parts other than pins and bushes that still turn freely.
- Part names everywhere in Build come from the part list ("Beam 9", "Frame 5x7", "Long pin", "SPIKE hub"). Part list tooltips show the same names.
- Words: "Show open holes", "Copy a robot or attachment from a file", "Checking that the parts fit and move.", the hints from the walk-through list, and the Build parts of Help.
- The empty-file hint names the real control: "click More, then Copy a robot or attachment from a file".
- The pick box title is the part list name.
- The faded robot, markers and carried part hide when the student leaves the Build tab.
- Undo and redo are arrow buttons, and the file picker groups attachments, so the toolbar is one row at 1093 px.

### Not changed, and why

- "The view zooms out after each part is placed" didn't happen in the checks at 1366x650 or 1093x520: the camera's distance to its target is the same before and after placing. The grid under the model grows with the model, which can look like a zoom.
- Help's "Orbit" and "Pan" rows and the Program and Match words in the walk-through list belong to other packages' files.

### Left

- The solver can't close a loop between an attachment and a part in the robot file's own `parts:` (not in an imported file). With the compact driving base, a second hookup to `frame.hole[2]` leaves a gap of 21 to 28 LDU however it is turned, and each failed try takes 4 to 12 s. Hookups into imported files' parts, as on the Advanced Driving Base, close. Put on robot only tries a second hookup that lines up, so the student waits about a second, and the hookup replaces the first one. This is in `solve/` or `tdl/assemble.py`, not in the studio.
- `program.js` could show the Program tab's port list with `buildinfo.device_names` too ("right/motor" there now).
- When the page opens on the Build tab, the Program tab's first camera can frame the start corner instead of the whole mat. It's the Program tab's own framing.
- `tests/test_match.py::test_referee_takes_held_pieces` fails on `milestones` before these changes.

## placement

Branch `gaps/placement`. The Program tab's robot, placing it on the mat, saved start
positions and the Program tab gaps from the walk-through.

### Done

- The Program tab draws its own robot (`program_robot`): robot.tdl.yaml with the start
  position's attachments, before Run, in the start position and while it is moved. The Build
  tab's open file no longer shows in the Program tab. A run without physics draws the bare
  robot, and Reset puts the start position's robot back.
- Moving the robot keeps the start position's attachments, program and launch area.
- `placement.measure`: distances in whole cm from the robot's nearest edge (attachments
  included) to the bottom wall and to the launch area's edge line (red or blue), the facing
  words ("Facing along the wall", "Turned 15° left", "Facing away from the wall"), two rulers
  and a warning when part of the robot is past the edge line or the curved line. M01 push bar
  measures "5 cm from the bottom wall, 10 cm from the red line", as the handout says.
- A bar on the field while no run is on screen says where the robot is. Move robot opens a flat
  top view framed on the launch area, dashed rulers with cm labels, a facing line, a round turn
  handle, typed cm and degree boxes with 1 cm and 1° and 15° buttons, Push to the bottom wall,
  Push back to the red (blue) line, Save as start position and Done. Turning keeps both
  distances. The view frames the launch area again when the robot leaves it.
- Save as start position: name, launch area, program; the attachments stay on. The row goes in
  positions.yaml with `place` and `warning`, and shows in the Start list and the Match tab.
  Picking a position fills in its `place` and `warning`.
- Out of the launch area: a red line in the placement bar, "(sticks out of the launch area)" in
  the Start list and the warning under the match plan row.
- Blocked messages use cm and wall names: "The robot is in the bottom wall. Move it up 9 cm."
- View > Top in the Program tab frames the launch area; the other views frame the Program
  tab's robot.
- Score box: each mission of the start position (from its name, such as M01) lists its
  conditions as Done or Not done, and why a rule set it to 0. Output shows each event once,
  at the time it happened. "Hit the wall at 0.0 s" is "Started touching the wall".
- Replay from a match result: "Back to the match result" in the score box, the missions that
  launch scored when the trace has no score, and the program as it ran, read-only, with a "My
  program" button. Traces saved before this change don't have the program and say so.
- "No random changes" in the score box opens Details > Settings at the random changes switch.
- Narrow screens: Details lies over the field. "Go to running block" is "Show block"; Undo and
  Redo are arrow buttons, so the editor header fits at 1093 px.
- Plain words in the Program tab: Mission models push back, FLL mat, Ready up to 4.3 s,
  Getting the run ready, Working / Ready / Stopped, Run the program a tiny bit, Example: follow
  a line, port names such as "Right wheel motor", "This project has no FLL field".

### Left

- The match's rule 13 check reads `FieldWorld.robot_boxes()[0]`, one box around the whole
  robot, so it reports "Launch 3 started outside the launch area by 51 mm" for M09 ramps,
  which the part-by-part outline of `placement.measure` finds inside. Physics owns that box.
- Positions are measured when they're picked; a position never picked in the Program tab has
  no `place` or `warning` yet, so its match row shows no warning until then.
- "Where you left it" isn't kept across a server restart; the last picked position is.
- The turn handle works on the FLL mat and the plain floor. On the line oval mat the numbers
  are degrees only, with no cm distances.
- test_match.py::test_referee_takes_held_pieces fails on this branch and doesn't touch placement code (matchrun._referee_takes keeps only m03).

## matchtests

Branch `gaps/matchtests`. Files: `studio/match.py`, `matchrun.py`, `match_tab.py`,
`tests_tab.py`, `testing/` (test files, attachments, start point), `web/match.*`, `web/tests.*`,
and the Match and Tests sections of `index.html` (plus one "Make a test" item in the Program
tab's More menu).

### Done

- Match result conditions are one plain sentence each, made from the condition and the field
  state at the end of the match (`match.explain`, `match.explain_missions`): "The spider
  habitat didn't move.", "The app can't tell where the flag is yet.", "The cane didn't move
  far enough.", "No seeds found.", "The support tie isn't around the post." The page shows
  `said` in place of the scoring engine's measured value. A mission zeroed for touching
  equipment says "your robot or an attachment is touching it".
- Result details line: "BIOGLOW 2026-27, tree not taped, models set up exactly, no random
  changes". A first touch at 0.0 s reads "Started touching the wall." Referee and loose-piece
  notes say "the app" in place of "the simulation".
- Plan rows show "Program M01, M01 drone survey attachment". After a match, a launch that
  ended outside home shows "This program doesn't drive back home." and one that started
  partly outside its launch area shows "This start is outside the launch area." The flags
  are saved in the plan (`ends_away`, `starts_outside`) and cleared when the start position
  changes.
- Match setup uses "Attachments waiting in home", "Docks" (Mine, City, Farm), "Mission models:
  Set up exactly / Set up a little off", "Field", "All attachments fit in one launch area".
  Both lists fold, with a one-line summary, and start folded on screens under 600 px tall, so
  every setting shows at 1093x520 without scrolling. "Waiting for the simulation" reads
  "Getting the run ready".
- Tests tab: "New test" and the Program tab's "Make a test" make a test from a start position
  (robot, attachments with their mount statements, program, start at the wheels' midpoint,
  "M01 scores at least 10", 10 runs, Practice table). The setup form edits the name, start
  position, mission and points, runs and random changes (the same Random changes panel as
  Match). The Run button gives the count and an estimate from the last report.
- Test runs mount the attachments (`testing.world.model_file`) and place the robot by the
  drive wheels' midpoint (`start.point: wheels`), as the Program tab does, so a test starts
  where the start position puts the robot.
- Clicking a run lists each check with pass or fail and its value, where the robot ended in
  cm, and the run's random changes. "Watch this run" plays it in the Program tab with the
  same drawn values (`tests_tab.TestReplayRun`), and the score box names the run and its
  changes.
- Report: per-check lines "M01 scores at least 10: 0 of 2 runs", the end-position plot on the
  mat image (start square, filled dot for a pass, cross for a fail, click a mark to see the
  run), "Find what breaks it" with each change's five runs, and "Dusty mat and Bumpy mat
  don't do anything yet." The status counts "the perfect run and 2 random runs"; no folder
  paths. Deleting a test moves it to .trash, and a new test never reuses the name of one
  with reports.

### Left

- The 1366 and 1093 screenshots are in the session's `gaps-shots/matchtests` folder.
- A saved match result from before this change still shows no plain sentence (it has no
  `said`); a new match has them.
- Rule notes from environment.yaml ("Equipment can be stored in the areas left and right of
  the mat") use the rulebook word "equipment". They belong to the environment files.
- Test runs use the environment's default docks and no mat image for color sensors; the
  Program tab uses the project's docks and the mat image. Line-following tests need the mat.
- Test runs use the test runner's physics settings (`Realism` with tire grip 0.85), the
  Program tab replay uses its own. A replay can end a few mm from the test's end position.

### Physics problems seen (not fixed here)

- M01 from "M01 push bar": in the Program tab, a match and the test, the robot gets stuck
  against the M01 survey stand at 4.6 s. The Program tab and the test score only M10 (20).
  In one match M01 scored 20 in launch 2. "M01 push bar tight" exists for this start.

## merged

Branch `gaps/merged`: `gaps/build`, `gaps/placement` and `gaps/matchtests` merged on top of `milestones`, in that order.

### Done

- Conflicts in `match.js` and `match_tab.py`: the Match planner's start cell keeps the Program tab's `place` (in the tooltip) and `warning`, and the match's `program_name` and its "outside the launch area" and "doesn't drive back home" lines.
- The Tests setup shows a start position's place under the Start position list ("6 cm from the bottom wall, 1 cm from the red line, facing away from the wall") and its warning in red, the same words as the Program tab and the Match planner.
- `live.fit_text` uses the attachment file's `mount:` (from Put on robot) when it has one, in place of a mount saved with the start position or copied into a test file. Before this, Put on robot had no effect on the BIOGLOW positions, which nearly all carry their own mount in positions.yaml.
- Browser check on port 8796 at 1366x650 and 1093x520: a start saved with Move robot and Save as start position shows in the Program tab Start list, the Match planner and the Tests setup with its cm numbers, and Try it on the field from the Build tab (M03 attachment, with Move robot on) picks that start and runs.

### Left

- A test file made before an attachment had a `mount:` block keeps its copied mount in the file, though runs now use the attachment file's. Editing a test doesn't show which one is used.
- During the run started from Try it on the field at 1093x520 the camera framed the robot close up instead of the whole mat.

## words

Branch `gaps/merged`. The word sweep over every string a student sees.

### Done

- `tests/test_ui_words.py` reads index.html (text, `title`, `aria-label`, `placeholder`, `alt`, `label`), the string literals in `data/web/*.js` that read as words, the Blockly blocks and toolbox, and the Build part names and groups. It fails on overlap, collision, body, geometry, orthographic, simulation, physics, pose, TDL, seed, variant, equipment, referee setup, connector, instance and mesh. Comments and identifiers such as `set-physics` pass. Mission text with "seed" comes from the server, so the test doesn't see it.
- Build: the "Connectors" part group is "Joiners and bushes". Pin connectors and angle connectors have plain names ("Block 1x3 with 4 pins", "Angle joiner 6, 90°"). The pin list beside Fit, the color list ("light gray", "light blue") and the attachment files ("M01 drone survey") show names, not file or catalog names. "Pick a connector that fits" is "Pick a hole or peg that fits". A name error says "letters, numbers, _ and -".
- Program: the program list shows "m01" and "m01 (Python)" with no file endings. Port names come from the Build tab's `buildinfo.device_names`, so both tabs say "back arm motor". The distance sensor reads in cm, and a motor's speed reads "° each second". Blocks the app can't run say "this block doesn't work in the app yet". "Line oval, 120 x 90 cm". Help says "Turn the view" and "Slide the view".
- Messages: "The app can't load the field", "Matches can't run in this version of the app yet", "The FLL field files aren't in this project", "This project's field has no mat picture", "This mat has no missions to score", "Tests always set up the mission models exactly, on the usual field", "Match tests can't run yet". Rule notes from environment.yaml say "attachments" for the rulebook's "equipment". "Launch 3 started outside the launch area by 6 cm" uses whole cm. "The LiDAR map didn't flip over."
- Screenshots of every screen at 1093x520 and 1366x650, with the strings each screen showed, are in the session's `gaps-shots/words` folder.

### Left

- The random change details in a test run ("0.3 mm left, 1.1 mm down", "0.09 mm of wiggle per gear") keep mm, as coach numbers.
- Program file names the team typed ("m11_run1") show as typed.
- Blockly's own aria label "Blockly Workspace" comes from the Blockly library.
- Test file format errors ("A check must be a mapping") are for coaches who edit the test text.
- In the Tests tab, the test list row still said "Not run yet" right after a run finished, and the end-position plot was blank in the 1093x520 screenshot taken as the run ended.

### Physics problems seen (not fixed here)

- "Launch 3 started outside the launch area" for M09 ramps comes from the one box around the whole robot (`FieldWorld.robot_boxes()[0]`), as the placement section says.
## final

Branch `gaps/merged`. The second walk-through of the first walk-through's flows, on port 8798 at 1366x650 and 1093x520. Screenshots are in the session's `gaps-shots/final` folder, one per step.

### Done

- Build opens the attachment of the Program tab's start position, from any tab, once per attachment. Before this, the student had to pick it in the file list (2 clicks).
- The Program tab saves its camera before the Build tab frames its model. Try it on the field showed a close-up of the wall and the FLL logo at 1366 and 1093 before this.
- After a run the placement bar stays above the timeline ("The run started 5 cm from the bottom wall, ..."), and Move robot resets the run and opens the top view in one click. Before this, Move robot was hidden until Reset.
- The score box hides while the robot is being placed, so it doesn't cover the launch area in the top view.
- "Pick a start and press Run. Click Build to change the attachment, or Move robot to move the robot." shows under "No score yet" until the first run, with "Show me the steps". Help starts with "Trying a mission", six steps for the loop.
- An attachment part lower than the wheels: the Build Checks list says "Beam 9 hangs 4 cm below the wheels." and marks the part, and the Program tab's placement bar says "The attachment hangs 4 cm below the wheels, so the robot sits on it and the wheels can't grip the mat. Move that part up in Build." The first fit of Beam 9 on the M01 attachment did this with "No problems found", and the run reported "A wheel came off the mat at 0.0 s".
- A replay from a match result shows the block program as read-only blocks. Before this it showed the Python version with comments about deg/s.
- The test list says "Running" while a test runs, not "Not run yet".
- A blocked robot's message shows in the placement bar only. In the run bar at 1093 it squeezed the Start list to "Where you l" and slid under Run.

### Left

- The first fit the Build tab picks for a new part can hang below the wheels; the student sees the Checks row and presses ▶. Picking a fit that stays above the wheels needs the robot in `buildsession`'s fit choice.
- The score box after a run covers about half the mat at 1093x520 when a mission lists its conditions.
- The start screen lists the project the server started with at the top, but doesn't open it.

### Physics problems seen (not fixed here)

- M01 push bar still gets stuck against the M01 survey stand at 4.6 to 5.5 s, so M01 scores 0 in the Program tab and the test ("a mission model that touches the robot or an attachment when the match ends can't score").
- The match plan marks M03 push frame and M09 ramps "This start is outside the launch area" from `FieldWorld.robot_boxes()[0]`, while the Program tab's part-by-part measure puts both inside.

## positioning

Branch `worktree-agent-ad67a8615351dd6ef`. Message details and the drive model are in docs/build/liveruns.md, under "Drive path preview".

### Done

- Keys in Move robot: the arrows move the robot 1 cm, and 5 cm with Shift. Q turns it 1° to the left and E 1° to the right, 15° with Shift. Enter opens Save as start position, and Esc is Done. The arrows move it along the mat as the top view shows it (up is away from the bottom wall), the same directions as the cm boxes, so the robot's own forward needs no marker.
- The keys work only while the field has focus. Move robot gives it focus, and so does a click on the field. Keys typed in the block editor don't move the robot.
- A click on the robot, without dragging it, starts Move robot.
- A key press that would put the robot inside a wall or a mission model doesn't move it, and the bar says why: "The attachment would go into the bottom wall, so it didn't move."
- The hint under the buttons reads "Drag the robot, or press the arrows to move it 1 cm (Shift: 5 cm). Q and E turn it 1° (Shift: 15°). Enter saves the spot. Esc is Done." It shows at 1093 px too, in 12 px type.
- The drive path preview is drawn whenever no run is going, in Move robot and before Run. It updates after each move, turn or program change. The line under it reads "Where the robot will drive (it drives through models in this preview)". View > Show the drive path turns it off.
- After a run, the blue path the robot drove is drawn over the orange preview, with "Where the robot drove." and "Where it would drive with no models in the way." under the field. For M01 push bar the preview drives 67 cm east, turns around and comes back, and the real robot keeps going east past the M01 model.
- Move robot frames the start of the drive path too, up to 60 cm from the robot.
- `placement.measure` checks the curved line of the launch area in one numpy pass over all of the robot's points, which took it from 51 ms to 1.3 ms for the BIOGLOW robot with the M01 push bar (256 parts).
- Browser check on port 8801 at 1366x650 and 1093x520 on a copy of the BIOGLOW project, with screenshots of the preview, the keys moving the robot while the path follows, a key press refused at the bottom wall, and the real path against the preview after a run.

### Left

- At 1093x520 the score box after a run covers most of both paths. The flat view from above shows them, but a student has to scroll or close the score box.
- A key held down repeats faster than the server answers, so moves queue up and add together. Each answer still checks the walls and models.
- During a drag on the FLL mat the path follows the robot about 100 ms behind.
- Programs that wait on the distance sensor or a force sensor see nothing in the preview, so the path of a program that drives until it sees a wall goes on to the time limit.

## program-learning

Branch `worktree-agent-a45a45e8d3b90ee07`. What went wrong, comparing two runs, and the field in its own window. Files: `studio/live.py`, `preview.py`, `programs.py`, `program_tab.py`, `web/program.js`, `program.css`, `field.js`, the new `web/field-window.html` and `web/fieldwin.js`, and the Program section of `index.html`. Tests are in `tests/test_program_learning.py`.

### Done

- Event lines are grouped at the end of a run. `live.group_events` turns repeats of a contact, a wheel lift or a snag into one line, such as "Hit M01 Drone Survey 29 times, 1.2 to 6.8 s", and sorts the lines by the time each first happened. During the run, Output and the score box show the first hit of each model only. `run_done` carries the grouped list as `events`, and the page puts it in Output among the program's own lines, in time order. Each event goes into `LiveRun.event_log` with its kind, time and model label (`live.event_parts`).
- Wall contacts are sorted out at the end of the run (`live.sort_walls`), because the M01 push bar is built to slide along the bottom wall. FieldWorld names every border wall "wall", so the side is the wall nearest the robot. A contact is a hit ("Hit the bottom wall at 0.5 s") only when the robot drove 15 mm or more toward the wall around it. Every other wall contact of the same part on the same wall, less than 0.5 s apart, becomes one line, "The push bar slid along the bottom wall from 1.2 to 2.1 s." or "The push bar touched the bottom wall at 2.7 s.", and none of them shows while the run plays. A slide is never a cause. A wall counts in "What went wrong" only through FieldWorld's stuck event, or when the robot ended 5 cm or more off the drive path with no mission model hit and its heading 15° or more off the preview's ("because the bottom wall turned it 30°"). In the browser check, an M01 push bar run with the bar from 7c702c6 showed no wall hits and no wall cause.
- Each frame's motor ports now carry `ref`, where the hub's motion profile wants the motor, and `goal`, the end angle of the "run for degrees" or "go to position" command the motor is on. Block runs already recorded the running blocks in every frame, and Python runs the line.
- "What went wrong" (`preview.went_wrong`) looks for five causes in the trace and names the block that was running: a tip, getting stuck ("The robot got stuck on M01 survey stand at 5.1 s, during the block 'move forward for 67 cm'."), ending 5 cm or more from the drive path preview's end ("The robot ended 70 cm from where the drive path said it would, because it bumped M01."), a slipping wheel, and an arm that stopped 4° or more short of its goal. For the slip check it follows each drive wheel's middle through the frames, measures how far it rolled along the robot's forward direction, and divides by the preview's millimeters per motor degree. The preview runs again after the run with the run's program and start to get the end point. Causes are ordered tip, stuck, end, slip, arm, and the first two show.
- The causes show at the top of the score box after a run that missed its start position's missions (a name like "M01 push bar" scored 0 on M01) or tipped, got stuck or ended off the path. Clicking one moves the timeline to that time, holds the run there ("Paused 1.2 s"), highlights the running block and scrolls the editor to it, or marks the Python line.
- Under 500 px of field height (1093x520) the score box folds after a run to one line, "Score 30. What went wrong: ended 130 cm from the drive path". A click opens it, and another folds it.
- Every finished run is kept in `runs/recent/` with `result.json` and `trace.json.gz`, without the `.glb`, and the oldest past 10 are deleted (`program_tab.prune_runs`). An 8 s M01 push bar run packs to 410 KB. Runs saved with "Save this run" stay in `runs/` and replay as before.
- Runs have plain names from `result.json`: "M01 push bar, 8:14 PM, score 30", "M01 push bar (moved), ..." after Move robot, and "Nov 25, 7:04 PM" for another day. No message shows a folder path: "Saved the run M01 push bar, 8:14 PM, score 30", and a replay's Output line names the run. `result.json` and `run_started` carry `meta`: the start position, the one it was moved from, the attachments, the launch area numbers and the random changes.
- The Runs tab lists "Last runs" and "Saved runs" by name, each with Replay and a check box. Checking two enables "Compare the two checked runs". The score box shows "Compare with last run" after a run when an older kept run exists.
- A compare replays the newer run unless it's on screen, draws the older run's robot faded (30% opacity) and its path in purple next to the blue one, with both names as a legend in the score box. Both play on the same timeline, and "Play both" starts them at 0. "Stop comparing" removes the older run.
- "What changed" (`program_tab.what_changed`) lists, from the older run to the newer: program changes from the block text form ("Program: set movement speed to 32 % became 35 %", "added the block '...'", "took out the block '...'", the line for Python), the start in launch area words ("Start: 1 cm farther from the bottom wall, turned 2° more left"), attachment changes and parts added or taken off, random changes added or taken off, Mission models push back and the time limit, and "Score: 20 became 40".
- "Field in its own window" is in the View menu, and a small button left of View opens it too. It opens `/field-window?p=<token>` with `window.open`, 1280x720. That page draws the field with `field.js`, the robot, the drive path, the real path, the run, the score box with What went wrong and the grouped events, and a compare. Its camera moves on its own, with Whole field, Top and Follow robot buttons.
- The field window joins the project's session as a viewer over its own WebSocket, `/ws-view`. A viewer never takes the project lock, and it asks only for the field and a catch-up (`view_hello`). The server sends it the owner's `start_pose`, `program_robot`, `path_preview`, run messages and `run_compare`, and keeps the last of each so a window opened mid-run catches up. The owner's page sends its playback clock (`view_clock`: run, time, playing, speed) every 250 ms and on every jump, scrub and Reset, so both windows show the same moment. A BroadcastChannel would also work for two windows of one browser, but the viewer role lets the server send runs and moves straight to the window, lets a reloaded field window catch up without the main window, and can be tested with Starlette's test client. In server mode both routes sit behind the same access key cookie.
- While a field window is open, the Program tab's right column narrows to about a third of the page, so the blocks get the room. A one-line note above the field says the field is also in its own window, with one button that switches between "Hide the field here" and "Show the field here". In a column under 600 px the run bar puts its status on a second line under the Start list, and the score box wraps long words. Closing the field window brings the field back, because the server tells the owner how many viewers it has (`view_windows`).
- A held arrow key in Move robot sends at most one waiting move and drops the rest, so the robot stops when the key is let go.
- `field.js` frames the whole table in a narrow view by backing the camera off by 1.7 / aspect.
- Browser check on port 8805 at 1366x650 and 1093x520 on a copy of the BIOGLOW project, with the field window as a second page at 1280x720. Screenshots are in the session's `program-learning/shots` folder.

### Messages added

| Direction | Type | Fields |
|---|---|---|
| page to server | `run_compare` | `a`, `b` (keys from `runs`), `shown` (the key of the run on screen) |
| page to server | `compare_stop` | |
| page to server | `view_clock` | `run`, `t`, `playing`, `speed` |
| server to page | `runs` | `saved` and `recent`, each `[{key, folder, name, when}]` |
| server to page | `run_kept` | `run`, `key`, `name` |
| server to page | `run_compare` | `older` `{key, name, instances, floor_y, frames}` (frames are `{t, g}` at 10 a second), `newer` `{key, name}`, `changes` |
| server to page | `view_windows` | `count` |
| server to field window | `view_ready` | `name`, `mat` |

`run_done` also has `events` (`[t, line]`, grouped) and `went_wrong` (`[{kind, t, text, short}]`). `run_replay` takes a key ("recent/<folder>" or a saved run's folder), and its `run_started` has `key` and the run's name as `replay`.

### Left

- The M01 push bar run shows "Both wheels slipped" as its second cause while the robot pushes the M01 models. The wheels do spin there, but "stuck" or "bumped" says more, and the slip line could be left out when the robot touched a model at the time of the slip.
- The arm check only sees "run for degrees" and "go to position" commands. An arm moved with "run for time" or "start motor" has no goal to compare with.
- The ended-off check compares with a drive path preview worked out after the run. A program that reads the color sensor can take another path in the preview than on the field, so a line follower can show a gap that isn't a bump.
- A compare shows the older run's robot only; its mission models stay where the newer run moves them.
- Replays of runs kept before this change have no `meta`, so "What changed" can't name their start or attachments.
- The field window shows no timeline of its own. Scrubbing happens in the main window.
