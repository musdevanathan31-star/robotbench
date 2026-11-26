# Gaps

What each gaps package did and what is left, one section per package.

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
