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
