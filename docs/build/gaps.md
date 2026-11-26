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
