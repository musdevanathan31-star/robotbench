# Studio UX specification

This document specifies the screens and flows of the local app (`technik studio`) and the one classroom screen in `docs/virtual-environment.md`. That plan is the source of truth for features. This document decides how students and coaches reach those features, what each screen holds at 1366x768 and 1920x1080, and what the app shows while it waits on the server. It doesn't specify visual style, which the screen designs will set.

The plan's milestones ship screens in this order: Run (M14), Field and Environment editor (M16), Tests (M17), Build (M18) and the teacher view (M21). Every screen has to work before the screens after it exist, so a student can open a project, edit TDL in the text pane, and run on a field without the builder.

## Users and devices

Students are FLL Challenge team members aged 9 to 16. They already use the LEGO SPIKE App, so they know word blocks, SPIKE 3 Python, ports A to F, and the hub's light matrix and buttons. Most of them haven't used a CAD program. Coaches set up environments, run tests, and read the results, and many coaches aren't engineers.

The smallest target is a 1366x768 laptop screen with a mouse or trackpad. After the Windows taskbar and the browser's tab strip and address bar, the page gets about 1366x620 pixels. Every screen in this document has to fit 1366x620 with no page scroll, and only lists and text panes scroll inside their regions. At 1920x1080 the page gets about 1920x950. No screen needs touch.

The 3D view uses three.js in the browser, and every heavy step (placement, validation, physics, scoring, tests) runs in the Python server on the same laptop. The browser can lose its connection to the server, and every screen needs a state for that.

## Information architecture

### Top-level areas

The app has one start screen and five work areas inside a project. The environment editor is a sixth area that edits an environment folder, not a project.

| Area | Tab label | What the student does there | Ships in |
|---|---|---|---|
| Start | (none) | Opens or creates a project, imports an environment, downloads the parts library | M13 |
| Build | Build | Builds the robot and each attachment, assigns ports, tries motors | M13 (text pane), M18 (builder) |
| Field | Field | Puts the robot on the field, checks launch rules, saves start poses | M16 |
| Run | Run | Writes the program and runs it on the field, live | M14 |
| Match | Match | Plans up to a full 150 s match of several runs, runs it, reads the score | M16 |
| Tests | Tests | Runs one setup 20 times with variation and reads the report | M17 |
| Environment editor | (opened from the environment menu) | Places mission models, draws areas, enters rules and scoring | M16 |

The tab order follows the order a team works in: build, place, program, combine runs into a match, then test reliability. Students move back and forth, so every tab is always available, and a tab that can't do anything yet says why in its empty state.

### Project contents

A project is a folder that the student picks. Everything in it is an ordinary file, so a team can put it in git, copy it to a USB stick, or zip it and send it to a coach.

| Item | File | Notes |
|---|---|---|
| Project settings | `project.yaml` | Project name, the path to the environment folder, the last start pose, program and area used |
| Robot | `robot.tdl.yaml` | The driving base. It can import a base from the library, such as the Advanced Driving Base |
| Attachments | `attachments/*.tdl.yaml` | One file per attachment, in the robot's coordinates, as in `examples/fll/bioglow/` |
| Jigs | `jigs/*.tdl.yaml` | Passive models the team places in home to square the robot |
| Programs | `programs/*.llsp3`, `programs/*.py` | Block programs are saved as `.llsp3`, so the SPIKE App opens them without an export step |
| Start poses | `poses.yaml` | Named poses. Each holds the launch area, x, y and heading, the attachment, and each motor's angle at launch |
| Matches | `matches/*.match.yaml` | Match plans |
| Tests | `tests/*.test.yaml` | The test format from the plan |
| Saved runs | `runs/<date>-<time>-<name>/` | `run.glb`, `trace.json` and `result.json` (score and check results) for each saved run |
| Test reports | `reports/<date>-<time>-<test>/` | The per-run results and the report data |

The environment isn't copied into the project. The project stores a path to an environment folder, because environments hold private mission model transcriptions and a coach maintains one copy for the whole team. Environments live in an environments folder the app knows about (by default `Documents\technik\environments`), and the start screen lists them.

### Robot setup and start poses

A run needs a robot, an attachment (or none), a start pose and a program. The app keeps the current choice of all four in a context bar under the top bar, and the Field, Run, Match and Tests areas read from it. A student who changes the attachment in Field sees the same attachment in Run.

A named start pose stores the attachment as well as the position, because in FLL a run's position and its attachment are planned together ("Run 2, left launch area" always means the M04 fork). Choosing a start pose in the context bar also switches the attachment.

### App frame

| Region | Height at 1366 | Height at 1920 | Contents |
|---|---|---|---|
| Top bar | 40 px | 44 px | Project menu, area tabs, connection status, Help |
| Context bar | 32 px | 36 px | Robot, attachment, start pose, program, environment |
| Work area | about 548 px | about 870 px | The area's screen |

There's no bottom status bar, because at 1366x620 the 24 pixels are worth more to the 3D view. Status messages appear at the right end of the top bar.

The top bar holds, from left to right:

- The project name with a menu: "New project", "Open project", "Open recent", "Show project folder", "Close project".
- The tabs "Build", "Field", "Run", "Match" and "Tests". A tab shows a red dot when its area has an error the student hasn't seen, such as a robot that fails validation.
- A save indicator ("Saved" or "Saving"). The app writes files after every change, and there's no Save button.
- A connection dot with the text "Connected" or "Not connected".
- "Help", which opens a side panel with the keyboard shortcuts and short how-to pages for each area.

The context bar holds five dropdowns: "Robot", "Attachment", "Start pose", "Program" and "Environment". Each shows its current value, and each dropdown ends with an action that jumps to the area where you make a new one ("New attachment" opens Build, "New start pose" opens Field). The environment dropdown also holds "Edit environment", "Change environment" and "Import environment".

### Moving between areas

Switching tabs never loses work, because the area's state is already in files. The 3D camera position is kept per area. When the student switches from Field to Run, the robot is in the start pose they just set, and the program editor shows the program from the context bar.

Areas link to each other where a result points somewhere else:

- A launch violation in Run ("Height over 305 mm") links to Field.
- An overlap in Field or Run links to the part in Build.
- A failed run in the test report opens that run's replay in Run, with its start error and part values loaded.
- A mission in the match result opens the scoring conditions in the environment editor (coach use).

### Shared parts of every 3D view

All 3D views use the same camera controls, so a student learns them once.

| Input | Action |
|---|---|
| Left-drag on empty space | Orbit |
| Right-drag, or Shift and left-drag | Pan |
| Mouse wheel, or two-finger scroll on a trackpad | Zoom toward the cursor |
| Double-click on a part | Center the view on that part |
| View buttons "Top", "Front", "Side", "Robot" | Jump to a preset. "Robot" frames the robot from behind and above |
| "Follow robot" toggle (Run only) | Keep the camera at the same offset from the robot as it drives |

Left-drag on a robot or a model moves it only in Field and the environment editor, where moving things is the job. In Build and Run, left-drag always orbits, so students can't move a part by accident.

Errors in the 3D view use two cues together: the part turns red and a text label names the problem. Color alone isn't enough, because some students can't tell red from green.

### Long operations

Several operations take longer than a click should. They all follow one pattern so students learn what waiting looks like.

| Operation | Usual time | What the app shows | Cancel |
|---|---|---|---|
| Opening a project | 2 to 5 s | The area's layout with gray placeholders, and "Loading parts, 140 of 220" in the 3D view | No |
| Placement after a builder or TDL edit | under 1 s | After 300 ms, "Placing" with a spinner in the Checks tab header. The old model stays visible until the new one arrives | After 5 s, "Stop" restores the last good model |
| Validation and overlap check | under 1 s | "Checking" in the Checks tab header | No |
| Physics run, faster than real time | at most the run length | The run plays at the chosen speed | "Stop" |
| Physics run, slower than real time | longer than the run length | See the Run screen. The timeline shows how far the simulation has got and how far playback has got | "Stop" keeps what was simulated |
| Match run | up to a few minutes | A progress bar with "Run 2 of 4, 38 s of 150 s simulated" | "Stop" keeps finished runs |
| 20-run test | up to 2 minutes (M17 target) | A grid of 20 cells that fill in as runs finish, with each cell's result | "Stop" keeps finished runs and reports on them |
| Environment import | 10 to 60 s | A list of mission models with a check mark or an error next to each as it validates | "Stop" |
| Parts library download | minutes | "Downloading parts library, 61 of 147 MB" | "Stop" |

A wait over 300 ms shows what the server is doing. A wait over 5 s shows progress as numbers and has a "Stop" button, and stopping keeps every result already computed.

### Lost connection

If the browser loses the server, a bar across the top of the work area says "Not connected to the studio server. Your files are saved. Start technik studio again, then click Reconnect." with a "Reconnect" button. All controls that need the server are disabled until it reconnects, and the 3D view keeps the last frame.

## Screens

### Start screen

The start screen opens when the app starts with no project, and from "Close project".

#### Layout

At 1366x620 the screen has two columns. The left column (360 px) holds the actions, and the right column holds two lists, "Recent projects" above and "Environments" below. At 1920x950 the same columns get wider and each list shows more rows, with a thumbnail of the robot next to each project.

#### Controls

| Control | What it does |
|---|---|
| "New project" | Asks for a project name, a folder, and a starting robot. The robot choices are "Advanced Driving Base", "Compact driving base", "Empty" and "Import file" (TDL or LDraw). Then asks for an environment, which can be skipped |
| "Open project" | Opens a folder picker. A folder without `project.yaml` gets the message "This folder isn't a studio project. Choose another folder, or click New project to make one here." |
| "Import environment" | Opens the environment import screen |
| Recent projects list | Name, folder, robot, environment, last opened. Click to open. A menu on each row has "Show folder" and "Remove from list" |
| Environments list | Season, folder, number of mission models, whether a mat image is set. Click to open in the environment editor |
| "Settings" | Parts library location, environments folder, number of worker processes for tests |

#### Empty states

With no recent projects, the right column says "No projects yet. Click New project and pick the Advanced Driving Base to start with a robot that's already built." With no environments it says "No environments yet. Your coach can give you an environment folder, or you can run on the practice field that comes with the app." The app ships the Competition Ready training field as the one built-in environment, because those models come with the set and can be shipped.

#### Errors

If the LDraw parts library isn't downloaded, the start screen replaces both lists with one panel: "The parts library isn't on this computer yet. It's a 147 MB download, and after that the app works offline." with a "Download parts library" button and a "Choose folder" button for a library that's already unpacked. Without the library nothing else works, so nothing else is offered.

A recent project whose folder is missing shows "Folder not found" on its row, and clicking it offers "Locate folder" or "Remove from list".

### Environment import

A coach (or a student with a coach's folder) imports an environment once per season. Import has three steps on one screen, with the step list on the left.

#### Layout

At 1366x620 the left column (240 px) lists the steps: "Folder", "Mat image", "Check". The right side shows the current step. At 1920x950 the step list stays the same and the right side gets the extra space, which the mat image step uses for a larger image.

#### Step 1, folder

The coach clicks "Choose folder" and picks the folder that holds `environment.yaml` and `models/`. The app reads the file and shows the season name, the table size, the number of mission models, areas and missions, then validates every mission model. Each model gets a row with a status that changes from "Waiting" to "Checking" to "OK" or an error count.

| Problem | Message |
|---|---|
| No `environment.yaml` | "This folder has no environment.yaml. Pick the folder that holds environment.yaml and the models folder." |
| Newer format than the app knows | "This environment uses format 0.3, and this app reads up to 0.2. Update technik studio to open it." |
| A model file is missing | "models/m03-rock.tdl.yaml is listed in environment.yaml but isn't in the folder." |
| A model fails validation | The row shows "2 errors". Clicking it shows the diagnostics with code, line and fix, the same list as the Build checks |

Models with errors don't block import. The environment opens with those models marked, and the environment editor lists them as "Has errors", because a coach can fix one model file later without starting over.

#### Step 2, mat image

The app never ships a mat image. This step says "Add a picture of your mat. Use a scan or a photo of your own printed mat." and offers "Choose image". After the coach picks a file, two buttons ask which kind it is: "Scan or flat image (edges are the mat edges)" and "Photo (mark the four corners)".

For a scan, the app shows the image stretched to the mat's printed size from `environment.yaml` (for example 2362 x 1143 mm) and warns if the image's width-to-height ratio differs from the printed size by more than 2 percent: "This image is 2.20 wide for every 1 tall, and the mat is 2.07. Check that the image shows the whole mat and nothing else."

For a photo, the four-corner tool opens:

- The photo fills the left two-thirds of the step area. A small diagram in the corner shows a mat outline with its corners numbered 1 to 4, starting at the bottom left (the side with home) and going counterclockwise.
- The coach clicks each corner in that order. While the cursor is over the photo, a round magnifier shows the area under it at 4x, so a corner can be placed to within a few pixels on a 12 megapixel photo.
- Each placed corner is a numbered handle that the coach can drag. Arrow keys move the selected handle by one image pixel.
- The right third shows the straightened mat at the printed size, updated as handles move. A grid of 100 mm squares over the preview lets the coach check that printed straight lines come out straight.
- "Printed size" fields show the width and height from `environment.yaml`, and the coach can change them if their mat measures differently.
- "Rotate 180 degrees" fixes a photo taken from the wrong side of the table.
- "Use this image" writes `mat.png` into the environment folder at 2 pixels per mm.

The step ends with a note under the preview: "The straightened image is only as good as the photo. Take it from high above the middle of the mat, with no shadows across it."

#### Step 3, check

The step shows the mat with every mission model drawn on it, the home and launch areas, and a list of what's missing, such as "3 mission models have no position yet" or "No launch areas". The buttons are "Open environment editor" and "Use with current project". Missing items don't block either one.

### Environment editor

The coach uses the environment editor to make the field match the real table: mission model positions, home and launch areas, rules, start variations and scoring. Students can open it read-only from the environment menu to look at the scoring conditions.

#### Layout at 1366x620

| Region | Width | Contents |
|---|---|---|
| Left list | 240 px | Mission models and loose pieces, grouped by mission, with a status icon each |
| Field view | about 800 px | The table, mat and models. Defaults to a top-down view with an orthographic camera |
| Right panel | 320 px | Tabs "Model", "Areas", "Rules", "Start", "Scoring", "Table" |

A toolbar above the field view holds "Place by two points", "Draw area", "Check scoring", "Reset field", "Top", "3D", "Wireframe" (shows the mat's printed outlines more strongly by lowering the image's contrast) and "Undo"/"Redo".

At 1920x950 the left list grows to 300 px and the right panel to 420 px, so the Scoring tab can show a mission's conditions without scrolling.

#### Placing a mission model

Each model in the left list shows "Placed", "Not placed" or "Has errors". Selecting it draws it on the field and opens the Model tab with its fields: "x (mm)", "y (mm)", "Heading (degrees)", "Mount" ("Dual Lock", "Loose", "On dock"), "Dock model" (only for "On dock"), and "Release force (N)" for Dual Lock.

Two-point placement is the main way to place a model, because the season field setup guide gives positions as printed outlines on the mat, not numbers.

1. The coach selects a model and clicks "Place by two points".
2. A small panel shows the model's footprint from above, its outline where it touches the mat. The coach clicks point A on the footprint, then point B. Corners of the footprint snap, because the mat's printed outlines show corners.
3. The coach clicks the matching point A on the mat, then point B. The magnifier from the four-corner tool appears here too.
4. The app computes the position and heading and draws the model there. If the distance between A and B on the footprint differs from the distance on the mat by more than 5 mm, it says "The two points are 312 mm apart on the model and 296 mm apart on the mat. Check that you clicked matching points." The model is still placed, and the coach can redo it.

After placement, the arrow keys nudge the selected model by 1 mm (10 mm with Shift), and "[" and "]" turn it by 1 degree. Dragging the model moves it, and dragging the ring around it turns it.

Loose game pieces are placed the same way and get the mount "Loose".

#### Drawing areas

The Areas tab lists the areas with their name and kind ("Home" or "Launch"). "Draw area" lets the coach click the corners of an outline on the mat and double-click (or press Enter) to close it. A rectangle tool draws an area from two opposite corners, because most FLL areas are rectangles. Each corner handle can be dragged afterward, and its x and y are editable in the list. A launch area has a "Part of home" dropdown, because BIOGLOW has a left and a right home, each with its own launch area.

The app checks that each launch area sits inside a home area and says "Launch area launch-left reaches 12 mm outside home-left." if it doesn't.

#### Rules

The Rules tab is a form, so a coach enters the season's numbers without editing YAML.

| Field | Example |
|---|---|
| Match length (s) | 150 |
| Height limit at launch (mm) | 305 |
| Precision tokens and the points each is worth | 6 tokens, 10, 15, 25, 35, 50, 50 |
| Missions with the No Equipment Constraint | A list of checkboxes, one per mission |
| What happens when the robot is outside home when a run ends | "Interruption, lose a precision token" |

Rule values that the app doesn't know how to check (a new rule in a future season) go into a "Notes" field. The app shows them in the match result as text, without checking them.

#### Start variations

The Start tab lists the models that the referee can move before a match. For each one, the coach enters a random range ("Position within x mm", "Heading within x degrees") or a list of fixed options ("Facing left", "Facing right"), each saved as a pose. "Show a random start" places every varied model at a random choice, and a seed field shows the seed so the coach can come back to the same layout.

#### Scoring and "Check scoring"

The Scoring tab lists missions. Selecting a mission shows its conditions in a table: what's measured (a joint angle, a body's position, whether a body is in an area, whether equipment touches the model), the comparison, and the points. The coach adds a condition with "Add condition" and picks the kind from a list, then picks the joint, body or area by clicking it in the field view.

"Check scoring" puts the field view into a hand mode for testing the conditions:

- Dragging a mission model's moving part turns its joint, the way a hand would on the real table. Dragging a loose piece moves it.
- The Scoring tab shows each condition with "Passes" or "Fails" and the measured value ("Hinge at 162 degrees, needs above 150"), and the mission's points update as the coach moves things.
- A total at the top shows the score for the current field.
- "Reset field" puts every model back at its start pose.

This mode is how a coach checks the scoring against a hand count before students rely on it, which is the M16 exit check.

#### Empty and error states

With no models, the field view shows the mat and says "This environment has no mission models yet. Add model files to the models folder, then click Reload." With no mat image, the field view shows a gray mat at the printed size with "No mat image. Click Add mat image." A model that fails validation stays in the list with "Has errors" and isn't drawn, and clicking it shows the diagnostics.

### Builder

The builder is where a student makes the robot and each attachment. Until M18, the Build tab holds only the 3D view, the TDL pane and the Checks, Describe and Ports panels, and that version has to be useful on its own.

#### Layout at 1366x620

| Region | Width | Contents |
|---|---|---|
| Part palette | 220 px | Search box, category list, part images. Collapses to a 40 px strip with "Parts" |
| Toolbar and 3D view | about 826 px | The model being edited |
| Right panel | 320 px | Tabs "Checks", "Describe", "Ports", "TDL" |

A file selector above the 3D view picks which file is being edited: "Robot" or one of the attachments. When an attachment is being edited, "Show robot" draws the robot as a gray, transparent model around it, because an attachment only makes sense in the robot's coordinates. Parts of the robot can't be selected while an attachment is being edited, but their connectors can be clicked as targets for the attachment's `connect` statements.

At 1920x950 the TDL pane leaves the tabs and gets its own 480 px column to the right of the 3D view, so the student sees TDL update as they click. The right panel keeps "Checks", "Describe" and "Ports" at 360 px.

#### Part palette

The palette's categories are "Beams", "Frames", "Axles", "Pins", "Connectors", "Gears", "Wheels", "SPIKE" (hub, motors, sensors) and "Other". Each part shows its check-sheet image and its name ("Beam 15", "Axle 5"). Search matches names, part numbers and sizes ("15", "3713"). A "Used in this model" category lists parts already in the file, because students often add the same pin many times.

The palette shows only parts in the catalog. Until M19 completes the catalog, a search with no match says "No part matches 'gear rack 11'. The catalog doesn't have every SPIKE Prime part yet."

#### Toolbar

| Control | Key | What it does |
|---|---|---|
| "Undo" | Ctrl+Z | Removes the last TDL statement |
| "Redo" | Ctrl+Y | Puts it back |
| "Rotate" | R | Cycles the `angle` options of the last connection |
| "Flip" | F | Cycles the `side` options |
| "Spin" | S | Cycles the `spin` options |
| "Delete" | Delete | Deletes the selected part and the statements that connect it. Parts connected only through it are listed in a confirmation first |
| "Try" | T | Opens the Try panel |
| "Connectors" | C | Shows every free connector on the model, not only those near the cursor |
| "Import" | | Adds a TDL or LDraw file as a subassembly with a TDL import |
| "Top", "Front", "Side", "Robot" | | Camera presets |

Rotate, Flip and Spin show "Option 2 of 4" next to the buttons and are disabled when the last connection has only one valid result.

#### Connector picking

1. The student clicks a part in the palette. The part follows the cursor in the 3D view, drawn half-transparent, with its connectors as small arrows like the check sheets.
2. The student clicks one of the part's connectors. Arrows on the part grow when the cursor is over them and show the connector's name ("hole[3]") in a small label.
3. Free connectors on the model show only within about 60 pixels of the cursor, so a 220-part robot isn't covered in arrows. The cursor snaps to the nearest compatible free connector within 12 pixels, and incompatible connectors (an axle hole for a pin) aren't shown.
4. The student clicks the target connector. The server tries the `connect` statement, and the part appears in its placed position.
5. If the connection fails, the part stays on the cursor and a callout next to the target shows the diagnostic and its fix, such as "pin-2 doesn't fit hole[3] because the hole is already full. Try hole[4]." The same text goes into the Checks tab.
6. Esc puts the part back in the palette.

A connection is placed as soon as the student clicks the target, and Rotate, Flip and Spin then change that connection. Each placement is one undo step, and cycling options doesn't add undo steps.

#### Checks tab

After every edit, the Checks tab shows the result of `validate` and the overlap check. Each problem is a row with its code, the part names, the message and the fix. Clicking a row selects the parts, turns them red in the 3D view, and scrolls the TDL pane to the line. The tab header shows the count ("Checks, 2 problems") or "Checks, no problems".

Overlapping parts are red in the 3D view at all times, with a label at the overlap ("beam_3 overlaps axle_7 by 2.4 mm"). Overlaps are warnings that don't stop the student from running, because a student who's halfway through a build still wants to try the arm.

#### Describe tab

The Describe tab shows the `describe` output in sections the student can open and close: "Rigid bodies", "Degrees of freedom", "Gear meshes" (ratio and output speed at full motor speed), "Gear play", "Overhanging gears", "Gear separation force at stall". Clicking a gear mesh colors both gears in the 3D view. The text is the same as the command-line `describe`, so a coach can compare the two.

#### Ports tab

The Ports tab shows a drawing of the hub with ports A to F, each labeled with the device on it or "Empty". Unassigned motors and sensors are listed below as "No port". To assign a port, the student clicks a motor or sensor in the 3D view or the list, then clicks a port letter. The builder writes the port into the TDL `hub:` block.

Two devices on one port is an error: "Port C has two devices, the left drive motor and the arm motor." A program that uses a port with no device fails at run time with a message that links here.

#### Try panel

The Try panel opens over the bottom of the 3D view (180 px tall at 1366, 220 px at 1920). It lists each motor by port and name, and each motor has "-90", "+90", "Run" and "Stop" buttons and a speed field in degrees per second. The kinematic simulation moves the mechanism, so the student sees an arm lift before writing a program. "Reset" puts every motor back to 0 degrees. Try doesn't need a field or a program.

If the mechanism locks (two gears fighting, a linkage at a dead point), the panel says "The arm motor on port D can't turn past 84 degrees. Something in the mechanism stops it." and colors the parts the solver reports.

#### TDL pane

The TDL pane is a code editor with YAML syntax coloring and line numbers. Builder actions add statements to it as the student clicks. Edits to the text re-place the model 500 ms after the student stops typing. A TDL error marks the line and shows the message and fix under it, and the 3D view keeps the last good model with a note "Showing the last model that placed. Fix line 14 to update."

#### Empty and error states

An empty robot file shows the palette and a 3D view with only the ground plane, and the text "Pick a part from the list on the left to start, or click Import to start from a driving base." An empty attachment file with "Show robot" on says "Pick a part, then click a connector on the robot to attach it."

### Field setup

The student uses the Field tab to put the robot on the field in a launch area, check it against the launch rules, and save the position as a named start pose.

#### Layout at 1366x620

| Region | Width | Contents |
|---|---|---|
| Left panel | 280 px | Launch area, start poses, jigs, arm position |
| Field view | about 766 px | The table, mat, mission models and robot. Opens in the top view, zoomed to the chosen launch area |
| Right panel | 320 px | "Launch checks" and the pose numbers |

At 1920x950 the left panel is 320 px and the right panel 380 px, and the field view can show the whole table and the launch area at a usable size together.

#### Controls

| Control | What it does |
|---|---|
| "Launch area" dropdown | Picks a launch area from the environment. The field view zooms to it |
| "Start poses" list | Named poses. Click to load one. Menu per row: "Rename", "Duplicate", "Delete" |
| "Save as new pose" | Saves the current position, attachment and arm angles under a name the student types, such as "Run 2, left launch area" |
| "Save" | Overwrites the selected pose. Disabled when nothing changed |
| Drag the robot | Moves it on the mat. The robot can't be dragged into a wall or a mission model |
| Drag the turn ring | Turns it around its center between the drive wheels |
| Arrow keys, "[" and "]" | Move 1 mm (10 mm with Shift) and turn 1 degree (5 with Shift) |
| "x (mm)", "y (mm)", "Heading" fields | Exact pose, measured from the launch area's bottom-left corner. The student can switch to table coordinates |
| "Snap back to wall" | Moves the robot straight back until its rearmost part touches the nearest wall |
| "Snap side to wall" | Turns the robot square to the nearest side wall and moves it until it touches |
| "Snap to jig" | Same as the wall snaps, against a placed jig |
| "Jigs" list | Jigs from the project's `jigs/` folder. "Place jig" puts one in home. A jig is dragged like the robot |
| "Arm position" | One slider per attachment motor, in degrees, so the student sets the arm where it starts the run |
| "Show height box" | Toggles the 305 mm box over the launch area. On by default |

Snapping squares the robot the way teams do at the table. After a snap, the robot can still slide along the wall with the arrow keys, and the heading stays square.

#### Launch checks

The right panel lists each launch rule from the environment with "OK" or a problem:

| Check | Problem text |
|---|---|
| Robot inside the launch area | "Outside the launch area by 8 mm (left drive wheel)" |
| Height | "Height over 305 mm by 12 mm (arm tip)" |
| Equipment inside the launch area | "Attachment outside the launch area by 4 mm (fork)" |
| Robot and equipment not touching mission models | "Touching M03 rock" |
| No overlaps in the robot | "2 overlaps. Open in Build" |

In the 3D view, the launch area outline is drawn on the mat, and the height box is a transparent box with a top edge at 305 mm. Any part that crosses either one turns red and gets a label with the same text as the list.

Failed checks don't stop a run. A run from a bad start pose shows "Launch rule broken" in the run result and in the match score, because students need to try a design before it fits.

#### Empty and error states

With no environment, the field view shows a plain floor and says "Pick an environment to place the robot on a field." with an "Environment" button that opens the environment dropdown. With an environment that has no launch areas, the robot can still be placed anywhere, and the launch checks say "This environment has no launch areas. Ask your coach to draw them in the environment editor." With no start poses, the list says "No start poses yet. Drag the robot into the launch area, then click Save as new pose."

### Run view

The Run tab is where students spend most of their time. It holds the program editor, the 3D field, the run controls and the hub panel.

#### Layout at 1366x620

| Region | Width | Contents |
|---|---|---|
| Program editor | 560 px | "Blocks" or "Python" editor, with the program name and editor tabs on top |
| 3D view and run bar | about 806 px | Run controls above, 3D view, timeline below |
| Hub panel | slides over the right 320 px of the 3D view | Tabs "Hub", "Ports", "Output", "Plots", "Score" |

The hub panel opens and closes with a "Hub" button on the run bar, and it opens on its own when a program prints or fails. The divider between the editor and the 3D view can be dragged, and double-clicking it gives the 3D view the whole width.

#### Layout at 1920x950

| Region | Width | Contents |
|---|---|---|
| Program editor | 700 px | As above |
| 3D view and run bar | about 860 px | As above |
| Hub panel | 360 px | Always open as its own column |

#### Program editor

A dropdown at the top picks the program and has "New block program", "New Python program", "Import .llsp3", "Export .llsp3" and "Rename". The Blocks editor is a Blockly workspace with the SPIKE word-block categories (Motors, Movement, Light, Sound, Events, Control, Sensors, Operators, Variables, My Blocks), so students find blocks where they expect them. The blocks use this app's own colors and wording, and no LEGO artwork. The Python editor is a code editor with line numbers and SPIKE 3 Python completion for `hub`, `motor`, `motor_pair`, `color_sensor`, `distance_sensor` and `force_sensor`.

A block program and a Python program are separate files. "Show Python" on a block program shows the Python the interpreter would run, read-only, for students learning to move from blocks to Python.

#### Run bar

| Control | Key | What it does |
|---|---|---|
| "Run" | F5 | Resets the field and the robot to the current start pose and runs the program |
| "Pause" / "Continue" | Space | Pauses playback and the simulation |
| "Step" | F10 | While paused, advances one 10 ms hub tick |
| "Step to next block" | F11 | While paused, advances until the current block changes (blocks only) |
| "Stop" | Shift+F5 | Ends the run. The field stays as the run left it |
| "Reset" | | Puts the field and robot back to the start pose |
| Speed dropdown | | "0.25x", "0.5x", "1x", "2x", "4x", "As fast as possible" |
| "Physics" toggle | | On uses MuJoCo with contact. Off uses the kinematic simulation |
| "Ideal parts" toggle | | Turns off backlash and tire slip. The run result notes "Ideal parts" |
| "Time limit (s)" | | Ends the run after this many seconds. Defaults to 30 |
| "Save run" | | Saves the run to `runs/`. The last 10 runs are kept until the project closes even without saving |

The timeline under the 3D view shows simulated time from 0 to the time limit. After a run, dragging the timeline replays any moment, and the hub panel shows the values at that moment.

#### Runs slower than real time

When the simulation runs slower than the chosen playback speed, the timeline shows two bars: a light bar for the time the server has simulated and a dark bar for the time played. Text at the right end of the run bar shows the measured rate, such as "Simulating at 0.6x real time".

At "1x" and slower, playback starts after the server has 2 s of frames ready. If playback catches up with the simulation, the view holds the last frame and shows "Waiting for the simulation" until 2 s more are ready. "As fast as possible" plays frames as they arrive, so the robot moves at whatever speed the laptop allows. While the simulation is ahead of playback, "Stop" stops the simulation at the frame on screen, so the result matches what the student saw.

#### 3D view during a run

The current start pose is drawn as a faint outline on the mat. Mission models move as the robot pushes them. "Follow robot" keeps the camera at the same offset from the robot. "Show path" draws the path of the robot's center on the mat. A previous saved run can be shown as a transparent copy of the robot, chosen from "Compare with run" in the saved runs list.

Clicking the force sensor in the 3D view presses it for as long as the mouse button is held, and the sensor's plunger moves in. The cursor changes over the force sensor during a run so students can find it.

#### Hub panel

| Tab | Contents |
|---|---|
| Hub | The 5x5 light matrix, the center light color, and the left, center and right buttons, which the student can click and hold. The center button stops the program, the same as on a real hub |
| Ports | One row per port A to F with the device type, its name and its live value. A motor row shows angle, speed and relative position, and a sensor row shows color, reflected light, distance or force. A force sensor row has a "Press" button that works like clicking the sensor |
| Output | The program's `print` output and messages from the app, with the simulated time of each line. A Python error shows the traceback with the line number as a link to that line |
| Plots | Pick up to four values ("Motor A angle", "Color sensor E reflection") to plot against time. The plot follows the timeline, so dragging the timeline moves a marker on the plot |
| Score | With an environment loaded, the live score for each mission and the total, and the precision tokens left |

#### Current block

During a block run, the executing block in each running stack gets a colored outline in the workspace. If the student has scrolled away, a small "Current block" button jumps to it. In a paused run, every running stack shows its current block. For Python, the editor marks the current line when the interpreter reports it (see open questions).

#### Errors

| Problem | What the app shows |
|---|---|
| Python syntax error | The line is marked before the run starts, with "Line 12, missing closing bracket". Run is disabled until it's fixed |
| Python error during the run | The run stops. The Output tab shows the traceback, and the editor marks the line |
| Program uses a port with no device | "The program uses a motor on port C, and nothing is on port C. Assign it in Build, Ports." with a link |
| Robot fails validation | The run starts, and the run bar shows "The robot has 2 problems. Results may be wrong." with a link to Build |
| Robot tips over | The run continues. The Output tab shows "Robot tipped over at 12.4 s" |
| Launch rule broken | "Launch rule broken: height over 305 mm" on the run result |
| Time limit reached | "Stopped at the time limit, 30 s" in the Output tab |

#### Empty states

With no program, the editor shows "No program yet." and buttons for "New block program", "New Python program" and "Import .llsp3". With no environment, the robot runs on a plain floor, and the Score tab says "Pick an environment to see mission scores."

### Match planner

A match is a list of runs played in 150 s. The match planner is where a team plans that list, and it shows whether the plan fits in the time.

#### Layout at 1366x620

A match timeline (80 px tall) across the top shows 0 to 150 s with one block per run and one per change between runs. Below it, a table of runs takes the width. "Run match" and "Field start" are on the right of the timeline. At 1920x950 the table gets room for all columns without scrolling, and a 3D preview of the selected run's start pose sits to its right.

#### Runs table

| Column | Contents |
|---|---|
| # | Run order. Rows are dragged to reorder |
| Start pose | Dropdown of named start poses. The pose sets the attachment and launch area |
| Attachment | Read from the start pose, shown so the plan reads in one line |
| Program | Dropdown of programs |
| Change time before (s) | How long the team takes at the table before this run, entered by the team. Defaults to 8 s |
| Run time (s) | Measured from the last time this run was simulated, or "Not run yet" |
| Missions | The missions this run is meant to score, chosen from the environment's list |

"Add run", "Duplicate" and "Delete" sit under the table. The timeline colors any part past 150 s red and shows "The plan is 162 s, 12 s over the match length."

"Field start" picks "Standard start" or "Random start" with a seed, using the environment's start variations.

#### Running a match

"Run match" runs the whole list on one field, with the field state carried over between runs. The view switches to the 3D field with the match clock and a progress bar ("Run 2 of 4, 38 s of 150 s simulated"). Between runs, the robot appears in home and the clock advances by the change time. At "As fast as possible" the student can skip watching and go to the result.

When a run ends, the app checks where the robot is. If it's outside home, the app counts an interruption, takes away a precision token and moves the robot back to home, and the clock shows a marker at that time.

### Match result

The match result opens when the match ends and stays available in the Match tab's "Results" list.

#### Layout

At 1366x620 the screen has the match timeline at the top with the real run times, the precision tokens, and any interruptions. Below it, the left 60 percent holds the mission table, and the right 40 percent holds a top view of the field at the end of the match. At 1920x950 the field view is larger and the mission table shows the conditions without opening rows.

#### Mission table

| Column | Contents |
|---|---|
| Mission | "M03 Flip the Rock" |
| Points | Points scored, and the most possible |
| Run | Which run scored it |
| Conditions | Opens to show each condition with "Passed" or "Failed" and the measured value, such as "Rock hinge at 141 degrees, needs above 150" |

Scored missions are listed first. Clicking a mission colors its models in the field view, and "Replay" next to a run opens that run in Run with the field as it was at the run's start.

Totals at the top read "Total 215", "Precision tokens 5 of 6 (35 points)", "Interruptions 1". Rule problems are listed separately, such as "Run 3 launched over the height limit" and "Run 2 touched M07 during a No Equipment Constraint mission". Rules the app can't check are listed as the coach's notes from the environment.

### Test setup and test report

The Tests tab runs one setup many times with variation and reports how often it works. The plan's test file format is the save format, and the screen is a form over it.

#### Layout at 1366x620

A left panel (320 px) holds the test list and the setup form. The right side holds the report for the selected test. At 1920x950 the left panel is 380 px and the report shows its plot and its runs table side by side.

#### Setup form

| Field | Default |
|---|---|
| Test name | "Untitled test" |
| Start pose, program, attachment | From the context bar |
| Seconds | 30 |
| Checks | "Add check" with the kinds "Mission score at least", "Robot ends within x mm of a point" (the point is clicked on the mat), "Robot doesn't tip", "Robot ends in home" |
| Runs | 20 |
| Start error | 5 mm and 2 degrees, the error of placing a robot by hand |
| Part variation | "Sample backlash, tire grip and friction" on |
| Field start | "Standard start" or "Random start" |
| Compare with ideal | On |

With "Compare with ideal" on, "Run 20 times" runs three sets: one run with ideal parts and no start error, 20 runs with ideal parts and start error, and 20 runs with start error and part variation. The three sets separate a program that never works, a robot that fails because of how it's placed, and a robot that fails because of backlash and slip. That's 41 runs, so the button shows the expected time from the last measured rate ("About 3 minutes").

#### Running

The report area shows a grid of cells for each set while it runs. Each cell fills when its run finishes, green with "Pass" or red with "Fail". Clicking a finished cell shows that run's score and end position. "Stop" keeps the finished runs and reports on them, labeled "Stopped after 12 of 20 runs".

#### Report

The report has these parts, from top to bottom:

- A results table with one row per set: "Ideal, no start error", "Ideal parts, start error", "Start error and part variation". Columns are "Passed" (such as "14 of 20"), "Lowest score", "Middle score", "Highest score", and one column per check with its pass count.
- An end position plot: the mat in top view with a dot where the robot ended in each run, green for pass and red for fail, and the target circle for an end-position check. A dropdown shows one set or all three in different shapes. Hovering a dot shows that run's start error and part values.
- A score plot with one dot per run on a score axis, one row per set.
- A runs table sorted by run number, with columns for the start x, y and heading error, the sampled backlash and grip, the score, and each check. Sorting by heading error often shows the cause, such as every run with more than 1.5 degrees of heading error missing the rock.

Clicking any run opens it in Run with the same start error and part values, so the student can watch the failure.

"Export report" writes an HTML page with the tables and plots, so a coach can keep it or print it.

#### Empty and error states

With no tests, the report area says "No tests yet. Set up the run in Field and Run, then click New test here to repeat it 20 times." A test whose program or start pose has been deleted shows "This test uses start pose 'Run 2', which no longer exists." and the field turns red in the form.

### Classroom teacher view

This screen is in the classroom app only (M21), and it's the lowest priority in this document. The teacher sees the whole class on one page.

#### Layout

At 1366x620 the screen is a table of students with a filter row at the top. At 1920x950 a side panel (480 px) shows the selected student's robot render, program and last test report.

| Column | Contents |
|---|---|
| Student | Name from the roster |
| Robot | A small render, and the attachment count |
| Program | The latest program's name and when it changed |
| Assigned test | The test the teacher assigned, and its pass rate from the student's last run, such as "14 of 20" |
| Last active | Time |

Controls above the table are "Assign field and test" (picks an environment and a test file, then the class or chosen students), "Show robot to class" (copies the selected student's robot into every student's library as a read-only file) and "Open" (shows the student's project read-only in the normal areas). Students without a test run show "Not run yet".

## Main flows

### A new student runs the Advanced Driving Base with the M04 fork on the BIOGLOW field

The coach has already imported the BIOGLOW environment with a photo of the team's mat.

1. The student starts technik studio. The start screen lists "BIOGLOW 2026-27" under environments.
2. The student clicks "New project", types "Team 4 runs", picks a folder, chooses "Advanced Driving Base" as the robot and "BIOGLOW 2026-27" as the environment.
3. The project opens in Build. The robot is already built and the Checks tab says "Checks, no problems".
4. In the context bar, the student opens "Attachment" and clicks "Add from library", then picks "M04 Lucky Leaves". The app copies `m04-lucky-leaves.tdl.yaml` and the lift arm it depends on into `attachments/`. The fork appears on the robot.
5. The student clicks the "Field" tab. The robot appears in the left launch area.
6. The arm tip is red with "Height over 305 mm by 20 mm (arm tip)". The student drags the arm motor slider in "Arm position" down until the label clears.
7. The student clicks "Snap back to wall", then moves the robot sideways with the arrow keys until it lines up with the M04 route, and clicks "Save as new pose" and types "Run 1, M04".
8. The student clicks "Run", then "New block program". The program editor opens with an empty "when program starts" stack.
9. The student adds blocks to drive forward 600 mm, lower the arm 90 degrees and drive back, then clicks "Run".
10. The robot drives on the field. The current block is outlined as it runs. The run bar shows "Simulating at 0.8x real time", and playback pauses once with "Waiting for the simulation".
11. The run ends. The Score tab shows "M04 Lucky Leaves 0 of 30". The student opens the mission in the Score tab and sees "Leaf in area, failed, leaf is 45 mm outside the area".
12. The student changes the drive distance to 645 mm and runs again. The Score tab shows 20 points, and the student clicks "Save run".

### A coach imports the BIOGLOW environment from a phone photo

1. The coach has an environment folder from the team's private repository, with `environment.yaml` and 14 mission model files, and a photo of the team's mat.
2. On the start screen, the coach clicks "Import environment", then "Choose folder", and picks the folder. The models validate one by one, and all 14 show "OK".
3. In "Mat image", the coach picks the photo and clicks "Photo (mark the four corners)".
4. The coach clicks the four mat corners in the order the diagram shows, using the magnifier, then drags corner 3 a few pixels after checking the 100 mm grid in the preview.
5. The coach clicks "Use this image". The check step shows "3 mission models have no position yet".
6. The coach clicks "Open environment editor". For each unplaced model, the coach clicks "Place by two points", clicks two corners of the footprint, and clicks the matching corners of its printed outline on the mat.
7. In the Areas tab, the coach draws the left and right home areas and the two launch areas with the rectangle tool.
8. In Rules, the coach enters the match length, height limit and precision tokens from the rulebook, and checks the No Equipment Constraint boxes.
9. In Scoring, the coach clicks "Check scoring", flips the M03 rock by dragging its hinge, and sees "M03 Flip the Rock 20" and "Hinge at 162 degrees, needs above 150, passes". The coach repeats this for each mission and compares the total with a hand count from the rulebook's scoring examples.

### A student builds a new attachment and tries it

1. In Build, the student opens the file selector and clicks "New attachment", and names it "m12 hook". "Show robot" is on, so the robot appears gray around the empty attachment.
2. The student searches the palette for "beam 7", clicks it, clicks the beam's end hole, then clicks a free hole on the lift arm. The beam appears, attached.
3. The beam points down, and the student wanted it forward, so the student presses R twice. "Option 3 of 4" shows the beam pointing forward.
4. The student adds two pins and an L-beam the same way. The Checks tab says "Checks, 1 problem" and the L-beam is red with "lbeam_1 overlaps beam_7 by 3.0 mm". The student presses F to flip the L-beam and the problem clears.
5. The student clicks "Try", then "+90" on port D. The arm lifts and the hook clears the robot.
6. In Field, the student saves a new start pose "Run 3, M12" with the hook attachment.

### A team plans and runs a three-run match

1. In Match, the team clicks "Add run" three times and picks the start poses "Run 1, M04", "Run 2, M03" and "Run 3, M12", each with its program.
2. The timeline shows 31 s, 22 s and "Not run yet" for the third run, with 8 s change times. The team clicks the third run's "Run" link to measure it, and it takes 40 s.
3. The timeline totals 117 s, inside 150 s.
4. The team sets "Field start" to "Random start" and clicks "Run match".
5. The match plays. Run 2 ends with the robot 60 mm outside home. The clock shows an interruption marker and the token count drops to 5.
6. The match result shows the total, the precision tokens and the interruption. M12 shows 0 points, and opening its conditions shows "Forest elder lever at 30 degrees, needs above 45".
7. The team clicks "Replay" on run 3 to watch the hook miss the lever.

### A student checks how reliable a run is

1. In Run, the student has a run that scores M03 every time. The student opens Tests and clicks "New test", and the form fills in from the context bar.
2. The student adds the check "Mission score at least" with M03 and 20 points, leaves the runs at 20 and "Compare with ideal" on, and clicks "Run 20 times".
3. The grid fills. The ideal run passes. "Ideal parts, start error" passes 19 of 20, and "Start error and part variation" passes 12 of 20.
4. The end position plot shows the failed runs ending to the left of the target. Sorting the runs table by sampled tire grip shows that every failure had grip below the middle of the range.
5. The student clicks a failed run, and it opens in Run. Watching it, the student sees the robot slip as it turns while pushing the rock.
6. The student slows the turn in the program and runs the test again. The varied set now passes 18 of 20.

## Decisions

| Decision | Reason |
|---|---|
| The environment is referenced by a path and isn't copied into the project | Environments hold private transcriptions that a coach keeps in one place, and a copy in every student project would go out of date |
| A start pose stores the attachment and the arm angles | In FLL a launch position is planned for one attachment, and the height check depends on the arm angle |
| Block programs are saved as `.llsp3` | The SPIKE App opens them directly, and the team doesn't keep two copies of a program |
| No bottom status bar | At 1366x620 the 24 px are worth more to the 3D view, and the top bar has room for status text |
| Left-drag orbits in Build and Run, and moves objects only in Field and the environment editor | Students orbit far more often than they move anything, and a part moved by accident in Build would write a TDL statement |
| A connection is placed when the target is clicked, and Rotate, Flip and Spin change it afterward | Students see the result before choosing an option, and the TDL statement exists at every moment |
| Overlaps and launch rule problems don't block a run | A student halfway through a design still wants to watch it drive, and the run result records the problem |
| At 1x, playback waits for 2 s of frames before it starts | Short pauses with a message are easier to understand than a robot that changes speed during the run |
| "Stop" during run-ahead stops at the frame on screen | The saved result then matches what the student watched |
| The test report runs three sets by default | Comparing ideal with no start error, ideal with start error, and full variation tells the student whether to fix the program, the start pose or the mechanism |
| Two-point placement is the main way to place mission models | The field setup guide gives positions as printed outlines on the mat, not as coordinates |
| The four-corner tool has a magnifier and draggable handles | A corner placed 5 pixels off on a phone photo moves the mat edge by several millimeters |
| The app ships the Competition Ready training field as its only built-in environment | Its models come with the SPIKE Prime set and can be distributed, unlike season fields |
| The center hub button stops the program | That's what it does on a real hub, and students already expect it |
| Errors show a red part and a text label together | Some students can't tell red from green, and the label also says what's wrong |

## Open questions

1. How close the block wording can be to the SPIKE App's wording. Students know "run motor A for 90 degrees". The app needs its own wording, but wording that differs too much makes `.llsp3` programs harder to recognize after import.
2. Whether every block in a SPIKE App `.llsp3` file round-trips through this editor. Blocks the interpreter doesn't support need a visible state ("This block isn't supported yet") rather than being dropped on save.
3. Whether the Python runner can report the current line during a run. The plan only promises the traceback line.
4. How fast physics runs with a full field. If the BIOGLOW field runs at 0.3x real time, the 2 s buffer at 1x needs a longer default, and the match screen should start at "As fast as possible".
5. Whether a run in a match ends when the program ends, when the robot returns to home, or when the student clicks "End run". Real teams often stop the robot by hand, and the app needs a rule that matches the rulebook's "interruption".
6. Whether 41 runs for a default test fits the M17 target of 2 minutes. If it doesn't, "Compare with ideal" should be off by default.
7. How the condition kinds in the scoring editor cover future seasons. A season that scores something the list can't express (a count of pieces stacked in a certain order) needs a new condition kind in the app, which means a new app version.
8. Whether students should be able to edit the environment. The current design makes it read-only for students, but a team without a coach who uses the app has to edit it themselves.
9. How to show cable length. A sensor on a port far from it may need a longer cable than the set has, and the Ports tab could warn about that.
10. Whether the classroom app needs its own version of the Start screen for class sign-in, which the plan describes but this document doesn't cover.
