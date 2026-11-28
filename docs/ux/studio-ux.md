# UX specification for the virtual SPIKE Prime app

This document specifies the screens and flows of the local app (`robotbench studio`) and the one classroom screen in `docs/virtual-environment.md`. That plan is the source of truth for features. This document decides how students and coaches reach those features, what each screen holds at the smallest and largest supported sizes, and what the app shows while it waits on the server. It doesn't specify visual style, which the screen designs will set.

The app is called Robot Bench, chosen on November 26, 2026. Prose here says "the app", and the top bar shows "Robot Bench". The Python package is still `robotbench` until it's renamed to `robotbench`.

The plan's milestones ship screens in this order: Program (M14), Field and the environment editor (M16), Tests (M17), Build (M18) and the teacher view (M21). Each screen has to work before the later ones exist, so a student can open a project, edit the model text, and run a program without the builder. The section on milestone states says what each screen shows before its full version ships.

The BIOGLOW rules quoted here come from the Robot Game Rulebook (`refs/fll-bioglow/fll-challenge-bioglow-rgr.pdf`), the Field Setup Reference Guide and the Challenge Updates of October 14, 2026, in the same folder. Rule numbers are the rulebook's.

## Users and devices

Students are FLL Challenge team members aged 9 to 16. They already use the LEGO SPIKE App, so they know word blocks, SPIKE 3 Python, ports A to F, and the hub's light matrix and buttons. Most of them haven't used a CAD program. Coaches set up environments, run tests, and read the results, and many coaches aren't engineers.

The design size is a school Chromebook: a 1366x768 screen leaves about 1366x650 CSS pixels for the page after Chrome's tab strip and address bar. Every screen also has to fit 1280x600 (a 1366x768 Windows laptop, or a 1920x1080 screen at 150 percent scaling), and stay usable at 1093x520, which is the same Chromebook at 125 percent zoom. At all three sizes there's no horizontal scroll, nothing is cut off, only lists and text panes scroll inside their regions, the Program tab's 3D view covers at least 55 percent of the page with the Details panel closed, and the Blockly editor keeps its category list and a workspace at least 230 px wide. The largest layout described here is 1920x950, a 1920x1080 screen at 100 percent. Widths between stretch the 3D view first. No screen needs touch.

The app runs in two ways. On its own computer, `robotbench studio` serves only that computer. In server mode (`robotbench studio --host 0.0.0.0`), a Chromebook on the same network opens the app from a link, and the projects live on the server. See "Server mode".

The 3D view uses three.js in the browser, and every heavy step (placement, validation, physics, scoring, tests) runs in the Python server on the same laptop. The browser can lose its connection to the server, and every screen needs a state for that.

## Words the app uses

The interface uses plain words for the ideas below, and the same word everywhere.

| Idea | Word in the app | Not used |
|---|---|---|
| A named robot position in a launch area, with its attachments and arm angles | Start position | Start pose |
| One trip of the robot out of home and back, inside a match | Launch | Run (in the Match tab) |
| Pressing Run in the Program tab | Run | |
| Every random change turned off | Perfect conditions | Ideal, perfect parts |
| Random differences from a perfect run, such as a dusty tire or a tilted table | Random changes | Variation, realism, sampling |
| One kind of random difference, such as "Dusty wheels" | A random change, named in the Random changes panel | Start error, part variation |
| How strong a random change is | Off, A little, A lot | Range, sigma |
| Where the referee places the pieces the rulebook randomizes before a match | Referee setup | Field layout, seed, start variation |
| The number that repeats a referee setup | Setup number | Seed |
| The TDL file shown as text | Model text | TDL |
| A part in messages | Its catalog name and a number, such as "L-beam 3x5, #2" | `lbeam_1`, `hole[3]` |
| A connector in messages | Its position in words, such as "hole 3 of Beam 15, #1" | `hole[3]` |
| MuJoCo | Physics | MuJoCo |

The model text pane still shows the TDL ids, because that's where a student who reads TDL works with them.

## Information architecture

### Top-level areas

The app has one start screen and four tabs inside a project. Field setup is a mode of the Program tab, and the environment editor edits an environment folder, not a project.

| Area | Where | What the student does there | Ships in |
|---|---|---|---|
| Start | (no tab) | Opens or creates a project, imports an environment, downloads the parts library | M13 |
| Program | "Program" tab, first | Picks a start position, writes the program, runs it on the field and reads the score | M14 |
| Field setup | "Edit start positions" in the Program tab's Start list | Puts the robot on the field, checks launch and inspection rules, saves start positions | M16 |
| Build | "Build" tab | Builds the robot, each attachment and any team-built scoring piece, assigns ports, tries motors | M13 (model text only), M18 (builder) |
| Tests | "Tests" tab | Repeats a run or a match with random changes and reads the report | M17 |
| Match | "Match" tab | Plans the launches of a 150 s match, runs it, reads the score | M16 |
| Environment editor | (opened from the project menu) | Places mission models, draws areas, enters rules and scoring | M16 |

The Program tab comes first and opens by default, because a student's first day is spent there: pick a start position, edit the program, press Run, read the score, and run again. Build, Tests and Match follow in the order a team reaches them. Every tab is always available, and a tab that can't do anything yet says why in its empty state.

Field setup was its own tab in the first drafts. Students switched between Field and Program on every attempt, because the start position is picked in one and run in the other, so the start positions moved into the Program tab's run bar. Where this document says "Field" below, it means Field setup in the Program tab.

The Program tab was "Run" in the first draft. "Run" is now only the button that runs a program, so a 10-year-old who's told to "click Run" finds one thing.

### Project contents

A project is a folder. Everything in it is an ordinary file, so a team can put it in git, copy it to a USB stick, or zip it and send it to a coach.

| Item | File | Notes |
|---|---|---|
| Project settings | `project.yaml` | Project name, the environment's folder and version, the last start position, program and area used |
| Robot | `robot.tdl.yaml` | The driving base. It can import a base from the library, such as the Advanced Driving Base. A project has one robot |
| Attachments | `attachments/*.tdl.yaml` | One file per attachment, in the robot's coordinates, as in `examples/fll/bioglow/` |
| Jigs | `jigs/*.tdl.yaml` | Passive models the team places in home to square the robot |
| Team-built scoring pieces | `pieces/*.tdl.yaml` | Equipment that scores, such as the M13 keystone species the team builds from bag 20 |
| Programs | `programs/*.llsp3`, `programs/*.py` | Block programs are saved as `.llsp3`, so the SPIKE App opens them without an export step |
| Start positions | `positions.yaml` | Named positions. Each holds the launch area, x, y and heading, the list of attachments, each motor's angle at launch, and how the program starts |
| Matches | `matches/*.match.yaml` | Match plans |
| Tests | `tests/*.test.yaml` | The test format from the plan, with the additions in the Tests section |
| Saved runs | `runs/<date>-<time>-<name>/` | `run.glb`, `trace.json` and `result.json`, which records the score, the check results, the environment version, the referee setup number, and each random change that was on with its setting and the random values it drew |
| Test reports | `reports/<date>-<time>-<test>/` | A copy of every input file the test used, the per-run results and the report data |
| Deleted items | `.trash/` | Start positions, programs, attachments and tests the student deleted, kept until the student empties the trash |

The environment isn't copied into the project. The project stores a path to an environment folder and the version it was last used with, because environments hold private mission model transcriptions and a coach keeps one copy for the whole team. Environments live in an environments folder the app knows about (by default `Documents\robotbench\environments`), and the start screen lists them.

### Saving and protecting work

The app writes files after every change, and there's no Save button. These rules keep a student from losing work:

- Every edit is kept in browser storage until the server confirms it wrote the file. If the server stops, the top bar shows "2 changes not saved", and the app sends them again when it reconnects. If browser storage isn't available, the app warns once: "This browser can't keep unsaved changes. Changes made while the server is stopped will be lost."
- A project opens in one browser tab at a time. The app writes a lock file with the tab's id. A second tab shows "This project is open in another tab." with "Open here instead", which closes the project in the first tab after it sends its unsaved changes.
- "New project" always makes a new folder inside the folder the student picks, named after the project. If that folder already exists, the app adds a number ("Team 4 runs 2").
- Undo and redo work on an edit history of the whole file. A builder action is one step, and typing in the model text pane is one step per pause of 2 s or more. The history lasts until the project closes.
- Deleting a start position, program, attachment or test moves it to the trash. "Deleted items" in the project menu lists them with "Restore". A test or match that names a deleted item shows "Start position 'Launch 2, M03' was deleted." with a "Restore" link.

### Robot setup and start positions

A run needs the robot, its attachments, a start position and a program. The Program tab's run bar holds the start position, and the editor header holds the program. A start position can name its program, so picking a start position in the Start list also opens that program.

A start position stores a list of attachments, not one, because real robots carry a front tool and a rear pusher at the same time. It also stores each attachment motor's angle at launch and how the program is started. Choosing a start position switches the attachments and arm angles with it.

An attachment that the robot drops on the field becomes a loose body when it separates. It still counts as equipment for the No Equipment Constraint and the end-of-match checks, and it shows in the match result as "Left on the field".

### App frame

| Region | Height at 1366x650 | Height at 1920x950 | Contents |
|---|---|---|---|
| Top bar | 40 px | 44 px | Project menu, tabs, save state, simulator state when it isn't ready, Help |
| Work area | 610 px | 906 px | The tab's screen |

There's no context bar and no bottom status bar. Each tab holds its own choices where they're used, and status messages appear at the right end of the top bar.

The top bar holds, from left to right:

- "Robot Bench" and the project name with a menu. The menu's first line names the environment ("BIOGLOW 2026-27 field"), then "Open another project", "New project", "Show project folder" (not in server mode) and "Close project".
- The tabs "Program", "Build", "Tests" and "Match". A tab shows a red dot when its area has an error the student hasn't seen, such as a robot that fails validation.
- The save state: "Saved", "Saving" or "2 changes not saved". Program edits and model text edits share it.
- The simulator state, shown only when it isn't ready: "Simulator busy" or "Simulator stopped".
- "Help", which opens a side panel with the keyboard shortcuts and short how-to pages for each area.

The first drafts had a context bar under the top bar with the start position, program and environment. It took 36 px from the 3D view, its environment dropdown never changed during a session, and its start position and program lists sat far from the Run button they feed. The start position moved into the run bar, the program into the editor header, and the environment name into the project menu. Changing the environment ("Edit environment", "Change environment", "Import environment") belongs in the project menu when it ships. There's no robot dropdown, because a project has one robot.

"Environment" always means the imported season package (table, mat, mission models, rules and scoring). "Field" is the tab where you place the robot on that environment's field. The app uses the two words that way everywhere, and mission names exactly as the rulebook prints them, such as "M03 Flip the Rock".

"Add from library" in the Build file picker opens a dialog that lists attachment files from two places: the examples that come with the app (such as the BIOGLOW attachments for the Advanced Driving Base) and a team library folder the coach sets in Settings. Picking one copies the file, and any file it imports, into `attachments/`.

### Moving between areas

Switching tabs never loses work, because the area's state is already in files or in browser storage waiting for the server. The 3D camera position is kept per area. When the student switches from Field to Program, the robot is in the start position they just set, and the program editor shows the program from the context bar.

Areas link to each other where a result points somewhere else:

- A launch rule problem in Program ("Robot outside the launch area by 8 mm") links to Field.
- An overlap in Field or Program links to the part in Build.
- A failed run in a test report opens that run in Program with the same random changes and referee setup, so it plays exactly as it did in the test.
- A mission in the match result opens the scoring conditions in the environment editor, read-only for students.

### Shared parts of every 3D view

All 3D views use the same camera controls, so a student learns them once.

| Input | Action |
|---|---|
| Left-drag on empty space | Orbit |
| Right-drag, or Shift and left-drag | Pan |
| Mouse wheel, or two-finger scroll on a trackpad | Zoom toward the cursor |
| Double-click on a part | Center the view on that part |

A "View" menu button sits in the 3D view's top right corner. It holds "Top", "Front", "Side" and "Robot" and, in Program, the toggles "Follow robot" and "Show the drive path", which show a check mark when on. Six buttons in a row covered the score panel at 1093 px, and one menu button doesn't. "Robot" frames the robot from behind and above.

Left-drag on a robot or a model moves it only in Field and the environment editor, where moving things is the job. In Build and Program, left-drag always orbits, so students can't move a part by accident.

Errors in the 3D view use two cues together: the part turns red and a text label names the problem. Color alone isn't enough, because some students can't tell red from green.

### Keyboard shortcuts

The app avoids keys the browser uses (F5 reloads, F11 goes full screen, Shift+F5 reloads without the cache) and keys that type text in an editor.

| Key | Action | Where |
|---|---|---|
| Ctrl+Enter | Run | Program, from anywhere including the editors |
| Esc | Stop the run. When nothing is running, cancel the current builder action | Program, Build |
| Ctrl+Shift+Enter | Pause or continue | Program |
| Ctrl+Z, Ctrl+Y | Undo, redo | Build, Field, environment editor |
| R, F, S, T, C | Rotate, Flip, Spin, Try, Connectors | Build, when the 3D view has focus |
| Arrow keys, "[" and "]" | Nudge and turn | Field and the environment editor, when the 3D view has focus |

Single-letter keys work only when the 3D view has focus, so they never type into a text box.

### Long operations

Several operations take longer than a click should. They all follow one pattern so students learn what waiting looks like.

| Operation | Usual time | What the app shows | Stop |
|---|---|---|---|
| Opening a project | 2 to 5 s | The area's layout with gray placeholders, and "Loading parts, 140 of 220" in the 3D view | No |
| Placement after a builder or model text edit | under 1 s | After 300 ms, "Placing" with a spinner in the Checks tab header. The old model stays visible until the new one arrives | After 5 s, "Stop" restores the last good model |
| Validation and overlap check | under 1 s | "Checking" in the Checks tab header | No |
| Physics run, faster than real time | at most the run length | The run plays at the chosen speed | "Stop" |
| Physics run, slower than real time | longer than the run length | See the Program screen. The timeline shows how far the simulation has got and how far playback has got | "Stop" keeps what was simulated |
| Match | up to several minutes | A progress bar with "Launch 2 of 4, 38 s of 150 s simulated" | "Stop" keeps finished launches |
| Test | minutes, depending on the run count and the measured speed | A grid of cells that fill in as runs finish, the time so far, and the estimate | "Stop" keeps finished runs and reports on them |
| Environment import | 10 to 60 s | A list of mission models with a check mark or an error next to each as it validates | "Stop" |
| Parts library download | minutes | "Downloading parts library, 61 of 147 MB" | "Stop" |

A wait over 300 ms shows what the server is doing. A wait over 5 s shows progress as numbers and has a "Stop" button, and stopping keeps every result already computed.

Time estimates come from measurement, never from a fixed number. The server records how many simulated seconds per real second the current robot and field run at, and a test's estimate is the run count times the run length, divided by that rate and by the number of worker processes. At 0.3x real time on 4 workers, 21 runs of 30 s give about 9 minutes, and the button says so before the student starts. The estimate updates as runs finish.

### Lost connection

If the browser loses the server, a bar across the top of the work area says "Not connected to the app's server. Changes you make now are kept in this browser. Start robotbench studio again, then click Reconnect." with a "Reconnect" button. Controls that need the server are disabled until it reconnects, the 3D view keeps the last frame, and the save state counts the changes waiting.

### Missing or changed environment

A project that opens on another laptop, or after a coach moves the environment folder, can't find its environment. The context bar's environment dropdown turns red with "Environment not found", and the Field, Program, Match and Tests tabs show a bar: "This project uses BIOGLOW 2026-27 from a folder that isn't on this computer." with "Locate folder" and "Choose another environment". Build still works, and Program still runs on a plain floor.

Every environment has a version number in `environment.yaml` that the coach raises when the rules or models change. The app also records a hash of the folder's contents. Every saved run, match result and test report stores both. When a student opens one made with a different version, it shows "This result used environment version 2. The environment is now version 3, so scores may differ." BIOGLOW Update 01 (September 2, 2026) changed the M04 katydid rule, so results from before and after that update can't be compared without this note.

An environment can define variants for field differences that events are allowed to have. BIOGLOW Update 03 lets events tape the M08 and M09 tree to the mat border, so the BIOGLOW environment has the variants "Tree taped" and "Tree not taped". The context bar shows the current variant, and tests can run across variants.

### Milestone states

| Before | Screen | What it shows |
|---|---|---|
| M16 (no environments or start positions) | Program | A plain floor or the Competition Ready training field. The student drags the robot directly in the 3D view to set where it starts, and the position is kept for the session only. The context bar shows "Start position" as "Where you left it" |
| M16 | Field setup, Match | The Start list shows the start positions in `positions.yaml`, and the student drags the robot in the 3D view. The Match tab says "Match planning isn't ready yet. Run one start position at a time in the Program tab." |
| M17 | Tests | The tab says "Tests aren't available yet. Run your program several times from the Program tab." |
| M18 (no builder) | Build | The model text pane fills the left side, with Checks, Describe and Ports on the right. The palette and toolbar aren't shown |

## Visual design rules

These rules hold on every screen.

| Item | Rule |
|---|---|
| Type sizes | 13, 14, 16, 20 and 28 px. Body text is 14 px, dense tables and secondary text are 13 px, panel headings are 16 px, screen headings and the Program score are 20 px, and the match total is 28 px. Nothing is smaller than 13 px |
| Font | Inter, with the system sans-serif font as the fallback |
| Primary action | Solid blue (#1d5fbf) with white text, used for one button per screen area at most, such as "Run", "Pause" during a run, "New project" or "Use this image" |
| Selected | A light blue fill (#e4ecf8) with a 2 px blue border and dark blue text (#123f80), for the selected tab, toggle, list row, preset or level. Selected buttons carry aria-pressed or aria-selected |
| Pass | Blue with a check icon |
| Warning | Orange (#a14a08) with a triangle icon |
| Fail and rule problems | Red (#b3261e) with a cross icon |
| Running and other states | Neutral gray (#59636e) with a filled dot |
| Danger buttons | White with a red border and red text, set apart from other buttons, such as "Delete part" and "Stop" |
| Focus | A 2 px blue outline with a 2 px offset on every control that can take keyboard focus |
| Targets | Every button, row and checkbox label is at least 32 px tall, and a checkbox's whole label row is the click target |
| Structure | Each screen has one heading for the screen and headings for its panels. Tab rows use tab roles with the selected tab marked, lists of rows use table or list roles, and category chips and part tiles are buttons |
| Icons | Small line icons next to text, never icons alone, and no emoji |
| Color alone | Never the only signal. Every colored state also has an icon or a word |

Blue appears in four roles (primary action, selected, pass and link), and each role has its own form: a solid fill, a tint with a border, a check icon, or underlined text. Orange appears only for warnings, never for "running", "slow" or a setting level.

## Screens

### Start screen

The start screen opens when the app starts with no project, and from "Close project". When the app starts with a project folder (`robotbench studio "<folder>"`), the page opens that project, also when it's opened at the app's address without the project in it. In server mode the start screen always lists the projects.

#### Layout

The screen has two columns. The left column lists the projects, newest first, and ends with "Open a project from another folder", closed by default. The right column (380 px) is a "New project" panel with the project name, the starting robot and a closed "Folder" line that shows where the project will go and opens to change it. "New project" is the screen's primary button. At 1093x520 both columns fit without scrolling.

In server mode the project list is every project in the server's projects folder, rows show the time of the last change instead of a folder path, and there's no "Open a project from another folder", no "Folder" line and no "Remove" button.

#### Controls

| Control | What it does |
|---|---|
| "New project" | Asks for a project name, a parent folder, and a starting robot. The robot choices are "Advanced Driving Base", "Compact driving base", "Empty" and "Import file" (TDL or LDraw). Then asks for an environment, which can be skipped. The project goes in a new folder named after it |
| "Open project" | Opens a folder picker. A folder without `project.yaml` gets the message "This folder isn't a project. Choose another folder, or click New project." |
| "Import environment" | Opens the environment import screen |
| Recent projects list | Name, folder, environment, last opened. Click to open. A menu on each row has "Show folder" and "Remove from list" |
| Environments list | Season, version, folder, number of mission models, whether a mat image is set. Click to open in the environment editor |
| "Settings" | Parts library location, environments folder, team library folder, number of worker processes for tests |

#### Empty states

With no recent projects, the right column says "No projects yet. Click New project and pick the Advanced Driving Base to start with a robot that's already built." The app ships the Competition Ready training field as a built-in environment, because those models come with the SPIKE Prime set and can be distributed, so the environments list always has at least that row. When it's the only row, the list adds "To run on a season field, import the environment folder your coach gives you."

#### Errors

If the LDraw parts library isn't downloaded, the start screen replaces both lists with one panel: "The parts library isn't on this computer yet. It's a 147 MB download, and after that the app works offline." with a "Download parts library" button and a "Choose folder" button for a library that's already unpacked. Without the library nothing else works, so nothing else is offered.

A recent project whose folder is missing shows "Folder not found" on its row, and clicking it offers "Locate folder" or "Remove from list".

### Environment import

A coach (or a student with a coach's folder) imports an environment once per season. Import has three steps on one screen, with the step list on the left.

#### Layout

At 1280x600 the left column (220 px) lists the steps: "Folder", "Mat image", "Check". The right side shows the current step. At 1920x950 the step list stays the same and the mat image step uses the extra space for a larger photo.

#### Step 1, folder

The coach clicks "Choose folder" and picks the folder that holds `environment.yaml` and `models/`. The app reads the file and shows the season name, the version, the table size, and the number of mission models, areas and missions, then validates every mission model. Each model gets a row with a status that changes from "Waiting" to "Checking" to "OK" or an error count.

| Problem | Message |
|---|---|
| No `environment.yaml` | "This folder has no environment.yaml. Pick the folder that holds environment.yaml and the models folder." |
| Newer format than the app knows | "This environment uses format 0.3, and this app reads up to 0.2. Update the app to open it." |
| A model file is missing | "models/m03-rock.tdl.yaml is listed in environment.yaml but isn't in the folder." |
| A model fails validation | The row shows "2 errors". Clicking it shows the diagnostics, the same list as the Build checks |
| A scoring condition uses a kind this app doesn't know | "M07 uses a condition kind this app doesn't have. That mission won't be scored. Update the app." |

Models with errors don't block import. The environment opens with those models marked, and the environment editor lists them as "Has errors", so a coach can fix one model file later without starting over.

#### Step 2, mat image

The app never ships a mat image. This step says "Add a picture of your mat. Use a scan or a photo of your own printed mat." and offers "Choose image". After the coach picks a file, two buttons ask which kind it is: "Scan or flat image (edges are the mat edges)" and "Photo (mark the mat edges)".

For a scan, the app shows the image stretched to the mat's printed size from `environment.yaml` and warns if the image's width-to-height ratio differs from the printed size by more than 2 percent: "This image is 2.20 wide for every 1 tall, and the mat is 2.07. Check that the image shows the whole mat and nothing else."

For a photo, the edge tool opens. A phone's wide lens bows straight edges, and the 64 mm table walls can hide the mat corners, so the tool works from points along the edges, not only from corners.

- The photo fills the left two-thirds of the step area. A small diagram shows the mat outline with its edges named "Bottom (home side)", "Right", "Top" and "Left".
- The coach clicks the four corners first, starting at the bottom left and going counterclockwise. A corner hidden by a wall can be skipped with "Mark corner as hidden". The app then finds that corner where the two edges meet.
- "Add edge point" lets the coach click more points along any edge, up to 6 per edge. With 3 or more points on an edge, the app fits a curve to that edge and corrects the lens bow.
- If the environment lists reference marks (printed features with known positions in mm), "Add reference mark" lets the coach click them too.
- While the cursor is over the photo, a round magnifier shows the area under it at 4x.
- Each point is a handle the coach can drag. Arrow keys move the selected handle by one image pixel.
- The right third shows the straightened mat at the printed size, with a grid of 100 mm squares, updated as handles move.
- Under the preview, the app reports how far the edge points sit from straight lines after correction, with the limit under it: "Edges are off by up to 2 mm" and "5 mm or less is close enough to use." Over 5 mm, the line turns orange with a warning icon and reads "Edges are off by up to 7 mm. Add edge points where the edge bends."
- "Printed size" fields show the width and height from `environment.yaml`, and the coach can change them if their mat measures differently.
- "Rotate 180 degrees" fixes a photo taken from the wrong side of the table.
- "Use this image" writes `mat.png` into the environment folder at 2 pixels per mm.

#### Step 3, check

The step shows the mat with every mission model drawn on it, the home and launch areas, and a list of what's missing, such as "3 mission models have no position yet" or "No launch areas". The buttons are "Open environment editor" and "Use with current project". Missing items don't block either one.

### Environment editor

The coach uses the environment editor to make the field match the real table: mission model positions, home and launch areas, rules, referee setup, variants and scoring. Students open it read-only from the environment menu or from a mission in a match result.

#### Layout

| Region | Width at 1280 | Width at 1920 | Contents |
|---|---|---|---|
| Left list | 220 px | 300 px | Mission models and loose pieces, grouped by mission, with a status each |
| Field view | about 740 px | about 1200 px | The table, mat and models, top-down by default |
| Right panel | 320 px | 420 px | Tabs "Model", "Areas", "Rules", "Referee setup", "Variants", "Scoring", "Table" |

A toolbar above the field view holds a mode control with "Place using two marks", "Draw area" and "Check scoring", then "Reset field", "Undo", "Redo", and a "Mat image opacity" slider that fades the mat picture so the printed outlines stand out against the models. The right panel shows "Model", "Areas", "Rules" and "Scoring" as tabs in one row, and a "More" menu holds "Referee setup", "Variants" and "Table".

The model list shows a status only for models that need attention: "Not placed" with a warning icon, or "Has errors" with a cross. A line above the list counts all three, such as "11 placed, 1 not placed, 1 error".

#### Placing a mission model

Each model in the left list shows "Placed", "Not placed" or "Has errors". Selecting it draws it on the field and opens the Model tab with its fields: "x (mm)", "y (mm)", "Heading (degrees)", "Mount" ("Dual Lock", "Loose", "On dock"), and "Release force (N)" for Dual Lock. Docks are their own models. Which interchangeable model sits on which dock is a team choice made in the match setup, so the environment only lists the docks and the models that can go on them.

A model with a latch (the M13 to M15 interchangeable models, under Update 02) keeps the latch as a joint, so a program can release the model from its dock.

Two-point placement is the main way to place a model, because the field setup guide shows positions as printed outlines on the mat, not numbers.

1. The coach selects a model and clicks "Place using two marks".
2. A small panel shows the model's footprint from above. The coach clicks point A on the footprint, then point B. Footprint corners snap.
3. The coach clicks the matching point A on the mat, then point B, with the magnifier from the edge tool.
4. The app computes the position and heading and draws the model there. If the distance between A and B on the footprint differs from the distance on the mat by more than 5 mm, it says "The two points are 312 mm apart on the model and 296 mm apart on the mat. Check that you clicked matching points." The model is still placed, and the coach can redo it.

After placement, the arrow keys nudge the selected model by 1 mm (10 mm with Shift), and "[" and "]" turn it by 1 degree. Dragging the model moves it, and dragging the ring around it turns it.

Loose game pieces are placed the same way and get the mount "Loose".

#### Drawing areas

The Areas tab lists the areas with their name and kind ("Home", "Launch" or "Scoring"). "Draw area" lets the coach click the corners of an outline on the mat and double-click (or press Enter) to close it, and a rectangle tool draws an area from two opposite corners. Each corner handle can be dragged afterward, and its x and y are editable in the list. A launch area has a "Part of home" dropdown, because BIOGLOW's home has a left and a right section, each with its own launch area.

A scoring region can also be a box fixed to a mission model, such as the inside of the M06 nest or the M14 replantation station, so it moves if the model moves. The coach draws it in the model's own view.

The app checks that each launch area sits inside a home section and says "Launch area launch-left reaches 12 mm outside home-left." if it doesn't.

#### Rules

The Rules tab is a form, so a coach enters the season's numbers without editing YAML. Every rule has a "Checked at" value, because rules apply at different times.

| Rule | Checked at | BIOGLOW value |
|---|---|---|
| Match length (s) | Match | 150 |
| All equipment fits in the two launch areas, under the height limit | Inspection | Required, 305 mm |
| All equipment fits in one launch area, under the height limit | Inspection | 20 points |
| Controllers, motors and allowed sensor types | Inspection | 1 controller, 4 motors, force, color, distance and gyro sensors |
| Robot and anything it will move fit completely in the launch area | Each launch | Required (rule 13) |
| Precision tokens at the start, and points for the number left at the end | End of match | 6 tokens at the start, and points by tokens left: 1 left is 10, 2 is 15, 3 is 25, 4 is 35, and 5 or 6 is 50 |
| No Equipment Constraint | End of match | One checkbox per mission that shows the symbol |
| Interrupting the robot outside home | During the match | Lose one token. Partly outside goes back to the same home section, completely outside to either section |
| Stopping the robot in place with no more launches | During the match | No token lost |

The precision token rule is a table of tokens left and points, because the rulebook scores the count that remains, not each token.

Rule values the app can't check (a new rule in a future season) go into a "Notes" field. The app shows them in the match result as text, without checking them.

#### Referee setup

The Referee setup tab lists the pieces the rulebook lets the referee place at random before a match. For BIOGLOW, the M04 leaves are placed at random in the nest and the katydid's start is unknown (Update 01), and the M02 green tubes can face either way. For each piece, the coach enters a range ("Anywhere within x mm", "Turned up to x degrees") or a list of fixed choices, each saved as a position. "Show a random setup" places every listed piece at a random choice and shows the setup number, so the coach can come back to the same setup.

Referee setup is separate from the random change "Mission models moved a bit". The referee setup follows the rulebook and can move a piece a long way. "Mission models moved a bit" moves every mission model a few millimeters, the way two real tables never match exactly.

#### Variants

The Variants tab lists field differences that events may have, each a small change to the models or mounts. BIOGLOW has "Tree taped" and "Tree not taped" from Update 03. One variant is the default.

#### Scoring and "Check scoring"

The Scoring tab lists missions. Selecting a mission shows its conditions as a list of rows. Each row has a kind, the objects it looks at (picked by clicking them in the field view), the comparison, and the points. A condition can be marked as a bonus that needs another condition, and conditions can be put in a group where only one counts. The kinds are in the scoring conditions section.

"Check scoring" puts the field view into a hand mode for testing the conditions:

- Dragging a mission model's moving part turns its joint, the way a hand would on the real table. Dragging a loose piece moves it.
- Each condition shows "Passes" or "Fails" with the measured value ("Flag at 4 degrees, needs below 10"), and the mission's points update as the coach moves things.
- For conditions that look at the whole match ("at any time"), a "Mark as happened" checkbox lets the coach test them without running a match.
- A total at the top shows the score for the current field.
- "Reset field" puts every model back at its start position.

This mode is how a coach checks the scoring against a hand count before students rely on it, which is the M16 exit check.

#### Empty and error states

With no models, the field view shows the mat and says "This environment has no mission models yet. Add model files to the models folder, then click Reload." With no mat image, the field view shows a gray mat at the printed size with "No mat image. Click Add mat image." A model that fails validation stays in the list with "Has errors" and isn't drawn, and clicking it shows the diagnostics.

### Scoring conditions

The first draft offered only end-of-match checks on a joint, a body, an area or contact. BIOGLOW needs more than that, and every mission below was scored by hand against this list of kinds.

| Kind | What it checks | Settings |
|---|---|---|
| Joint position | A hinge angle or slide distance at the end | Above, below or between, in degrees or mm |
| Orientation | Which way a body faces at the end, such as flipped over | Axis and tolerance in degrees |
| Touching | Whether a body touches another body, the mat or any equipment at the end | Touching or not touching |
| In a region | Whether a body is in a mat area or a box fixed to a model at the end. The lines and the space above an area count as in (rule 23) | Completely or at least partly |
| At its start position | Whether a body is where it was at the start of the match, after the referee setup was applied | Position and heading tolerance |
| Count | How many of a set of bodies meet a condition, with points for each | The set, the condition, points each, an optional maximum |
| At any time | Whether a condition was ever true during the match, checked every 10 ms | The condition, and whether it ends a bonus or the whole mission |
| Only one of | A group of conditions where only the highest-scoring one counts | The group members |
| Bonus | Points added only when another condition passes | The condition it needs |
| Depends on dock | Which condition earns a bonus, based on the dock the model sits on in this match | One condition per dock |
| Team piece | A condition on a team-built piece from the project's `pieces/` folder, such as the keystone species | The environment names a slot, such as "keystone species", and the project fills it |
| Needs an opposing team | A condition the app can't check on one field | Always shown as "Not scored in the app" |
| Mission scores zero if | A condition that sets the mission's points to 0 | The condition, which can be "at the end" or "at any time" |

| Mission | Scoring in the rulebook | Kinds used |
|---|---|---|
| M01 Drone Survey | Drone not touching the mat, 20. Bonus 10 if the LiDAR map is completely flipped over and the scan marker is at least partly in the survey area | Touching, Orientation, In a region (partly), Bonus |
| M02 Exploding Seeds | Seeds no longer touching the stalk, 10 each. The green tubes' orientation varies at events | Count of Touching (not) |
| M03 Flip the Rock | Research flag down, 20. Bonus 10 if the rock is back in its original starting position | Joint position, At its start position, Bonus |
| M04 Lucky Leaves | One leaf completely removed and not touching the nest, 10. Bonus 20 if the second leaf is also removed and the katydid is in its original starting position. The bonus is lost if the katydid is ever completely outside the leaf habitat, and the mission scores 0 if it's completely outside at the end (Update 01). Possible scores are 0, 10 and 30 | Count, Touching (not), At its start position, At any time, Mission scores zero if, Bonus |
| M05 Reaching Roots | Plant root partly extended, 10, or completely extended, 20 | Joint position twice, Only one of |
| M06 Leafcutter Frenzy | Ant touching the nest and leaf fragments contained in the nest, 10 for each fragment | Touching, Count of In a region (completely, box on the nest) |
| M07 Humongous Fungus | Mycelium completely extended, 20. Bonus 10 needs the opposing team's plant root | Joint position, Needs an opposing team |
| M08 Tangled | Vine touching the mat, 30 | Touching |
| M09 Research Platform | Platform raised, 10. Camera trap deployed, 10. Seed not touching the tree, 10 | Joint position twice, Touching (not) |
| M10 Fragile Microhabitats | Spider habitat in its original starting position, 10. Snail habitat in its original starting position, 10 | At its start position twice |
| M11 Window to the Past | Root cover down, touching the mat, 20 | Joint position, Touching |
| M12 Forest Elder | Cane completely raised, touching the tree, 20. Support tie around the post, 10 | Joint position, Touching, In a region (box around the post) |
| M13 Keystone Species | The team's keystone species on the restoration platform and the young trees raised, 30 | Team piece, In a region (box on the platform), Joint position |
| M14 Seeds of Renewal | Seeds contained in the replantation station, 5 each. Bonus 5 each if they're also touching the mat | Count of In a region, Count of Touching, Bonus |
| M15 Biocentric Architecture | Nesting canopy raised, 10, garden skylight completely in, 10, and compost hatch completely opened and touching the mat, 10. One environmental bonus of 10 for the need that matches the dock the model is on (mine, canopy; city, skylight; farm, hatch) | Joint position, Touching, Depends on dock, Only one of |

The No Equipment Constraint is checked at the end of the match, as the rulebook says: a mission model with the symbol earns 0 for that mission if it touches equipment at the end. Touching it during the match costs nothing. Equipment includes attachments the robot dropped on the field and team-built pieces.

### Builder

The builder is where a student makes the robot, each attachment, and any team-built scoring piece. Before M18 the Build tab holds only the model text pane and the Checks, Describe and Ports tabs, and that version has to be useful on its own.

#### Layout

| Region | Width at 1280 | Width at 1920 | Contents |
|---|---|---|---|
| Part palette | 200 px, collapses to 40 px | 260 px | Search box, categories, part images |
| Toolbar and 3D view | about 760 px | about 920 px | The model being edited |
| Model text | a tab in the right panel | 420 px column | The TDL file |
| Right panel | 320 px | 320 px | Tabs "Checks", "Describe", "Ports", "Try", and at 1280 "Model text" |

A file selector above the 3D view picks which file is being edited: "Robot", one of the attachments, or a team-built piece. When an attachment is being edited, "Show robot" draws the robot as a gray, transparent model around it, because an attachment only makes sense in the robot's coordinates. Parts of the robot can't be selected while an attachment is being edited, but their connectors can be clicked as targets.

#### Part palette

The palette's categories are "Beams", "Frames", "Axles", "Pins", "Connectors", "Gears", "Wheels", "Hub, motors and sensors" and "Other". Each part shows its check-sheet image and its name ("Beam 15", "Axle 5"). Search matches names, part numbers and sizes ("15", "3713"). A "Used in this model" category lists parts already in the file, because students often add the same pin many times.

Until M19 completes the catalog, a search with no match says "No part matches 'gear rack 11'. The catalog doesn't have every SPIKE Prime part yet."

#### Toolbar

| Control | Key | What it does |
|---|---|---|
| "Undo" | Ctrl+Z | Steps back in the edit history |
| "Redo" | Ctrl+Y | Steps forward |
| "Rotate on axle" | R | Cycles the angle options of the last connection. Its icon shows the turn around the axle |
| "Flip side" | F | Cycles the side options |
| "Spin in hole" | S | Cycles the spin options |
| "Delete part" | Delete | Sits apart from the other buttons, in the danger style. Deletes the selected part and the statements that connect it. Parts connected only through it are listed in a confirmation first |
| "Connectors" | C | Shows every free connector on the model, not only those near the cursor |
| "Import model file" | | Adds a TDL or LDraw file as a subassembly |

The toolbar has two rows. The first holds the file picker ("Editing"), "Show robot", "Import model file", "Undo", "Redo" and, at the far right, "Delete part". The second, labeled "Last connection", holds the three fit buttons and "Fit 3 of 4" with previous and next arrows. The fit controls are disabled when the last connection has only one valid result.

#### Connector picking

1. The student clicks a part in the palette. The part follows the cursor in the 3D view, drawn half-transparent, with its connectors as small arrows like the check sheets.
2. The student clicks one of the part's connectors. Arrows grow when the cursor is over them, and a small label names the connector ("Hole 1").
3. Free connectors on the model show only within about 60 pixels of the cursor, so a 220-part robot isn't covered in arrows. The cursor snaps to the nearest compatible free connector within 12 pixels, and incompatible connectors (an axle hole for a pin) aren't shown.
4. The student clicks the target connector. The server tries the connection, and the part appears in its placed position.
5. If the connection fails, the part stays on the cursor and a callout next to the target gives the reason and the fix, such as "That hole already has a pin. Try hole 4 of Beam 15, #1." The same text goes into the Checks tab.
6. Esc puts the part back in the palette.

A connection is placed as soon as the student clicks the target, and Rotate, Flip and Spin then change that connection. Each placement is one undo step, and cycling options doesn't add undo steps.

#### Checks tab

After every edit, the Checks tab shows the result of validation and the overlap check. Each problem is a row with the part names and the message. Clicking a row selects the parts, turns them red in the 3D view, and opens the row to show the fix and the model text line it comes from, with a "Show in model text" link that opens the model text at that line. The tab label shows the count, "Checks (2)", or "Checks" with no number when there are no problems. The right panel tabs are "Checks", "Describe", "Ports", "Try" and "Text".

Overlapping parts are red in the 3D view at all times, with a label at the overlap ("L-beam 3x5, #2 overlaps Beam 7, #1 by 2.4 mm"). Overlaps are warnings that don't stop the student from running, because a student who's halfway through a build still wants to try the arm.

#### Describe tab

The Describe tab opens with a short summary in plain words: "2 drive motors, 1 arm motor on port D. The arm turns at 0.47 of the motor's speed. 2 places where gears may slip under load." A "Details" control opens the full `describe` output in sections: rigid bodies, degrees of freedom, gear meshes, gear play, overhanging gears and the force pushing gears apart at stall. Clicking a gear mesh colors both gears in the 3D view. The details match the command-line `describe`, so a coach can compare the two.

#### Ports tab

The Ports tab shows a drawing of the hub with ports A to F, each labeled with the device on it or "Empty". Unassigned motors and sensors are listed below under "No port". To assign a port, the student clicks a motor or sensor in the 3D view or the list, then clicks a port letter.

Two devices on one port is an error: "Port C has two devices, the left drive motor and the arm motor." More than 4 motors across the robot and all attachments shows an inspection warning: "The robot and attachments have 5 motors. A match allows 4." A program that uses a port with no device fails at run time with a message that links here.

#### Try tab

The Try tab lists each motor by port and name. Each motor has "-90", "+90", "Run" and "Stop" buttons and a speed field in degrees per second. The kinematic simulation moves the mechanism, so the student sees an arm lift before writing a program. "Reset" puts every motor back to 0 degrees. Try doesn't need a field or a program, and the 3D view keeps its full height.

If the mechanism locks, the tab says "The arm motor on port D can't turn past 84 degrees. Something in the mechanism stops it." and colors the parts the solver reports.

#### Model text

The model text pane is a code editor with YAML coloring and line numbers. Builder actions add statements to it as the student clicks. Edits to the text re-place the model 500 ms after the student stops typing, and the edit is in browser storage from the first keystroke. A TDL error marks the line and shows the message and fix under it, and the 3D view keeps the last good model with "Showing the last model that placed. Fix line 14 to update."

#### Empty and error states

An empty robot file shows the palette and a 3D view with only the ground plane, and the text "Pick a part from the list on the left to start, or click Import to start from a driving base." An empty attachment file with "Show robot" on says "Pick a part, then click a connector on the robot to attach it."

### Field setup

The student uses the Field tab to put the robot on the field, check it against the launch rule and the inspection rules, and save named start positions. The tab has two modes, "Launch" and "Inspection", as buttons at the top of the left panel.

#### Layout

| Region | Width at 1280 | Width at 1920 | Contents |
|---|---|---|---|
| Left panel | 260 px | 320 px | Mode, launch area, start positions, attachments, jigs, arm angles, how the program starts |
| Field view | about 700 px | about 1220 px | The table, mat, mission models and robot. Opens top-down, zoomed to the launch area |
| Right panel | 320 px | 380 px | Rule checks and the position numbers |

#### Launch mode controls

| Control | What it does |
|---|---|
| "Launch area" dropdown | Picks a launch area. The field view zooms to it |
| "Start positions" list | Named positions. Click to load one. Menu per row: "Rename", "Duplicate", "Delete" |
| "Save as new position" | Saves the current position, attachments, arm angles and start method under a name the student types, such as "Launch 2, M03" |
| "Save" | Overwrites the selected position. Disabled when nothing changed |
| Drag the robot | Moves it on the mat. The robot can't be dragged into a wall or a mission model |
| Drag the turn ring | Turns it around its center between the drive wheels |
| Arrow keys, "[" and "]" | Move 1 mm (10 mm with Shift) and turn 1 degree (5 with Shift) |
| "x (mm)", "y (mm)", "Heading" | Exact position, measured from the launch area's bottom left corner |
| "Back to wall" | Moves the robot straight back until its rearmost part touches the nearest wall |
| "Side to wall" | Turns the robot square to the nearest side wall and moves it until it touches |
| "Place a jig (guide block)" and "Back to jig" | The first puts a jig in home. The second moves the robot back against it. The first use of the word explains it: a jig is a guide block the team places in home and lines the robot up against |
| "Attachments" checklist | The attachments on the robot for this position |
| "Jigs" list | Jigs from `jigs/`. "Place jig" puts one in home. A jig stays in home during the run and the match, where the robot can hit it, and it counts as equipment at inspection |
| "Arm angles" | One slider per attachment motor, in degrees |
| "Program starts" | "Right away", "Center button", "Button presses" (a sequence such as "Right, Right, Center" for a program that picks a launch with the hub buttons) or "Force sensor press" |

After a wall button, the robot can still slide along the wall with the arrow keys, and the heading stays square.

#### Move robot, as built in the Program tab

Until Field setup ships, placing happens on the Program tab's field. While no run is on screen, a bar over the bottom of the field says where the robot is in the words of the mission handouts: "5 cm from the bottom wall, 10 cm from the red line. Facing along the wall." Both distances are whole centimeters from the robot's nearest edge, attachments included. "Move robot" switches to a flat top view of the launch area and shows:

| Control | What it does |
|---|---|
| Drag the robot | Moves it. It stops where it first touches a wall or a mission model |
| Round handle in front of the robot | Turns it about the point between the drive wheels |
| "Bottom wall", "Red line" (or "Blue line") boxes in cm, with arrow buttons | Typing 6 puts the nearest edge 6 cm away. The arrows move 1 cm the way they point in the top view |
| "Turned" box in degrees, with 1° and 15° turn buttons | Degrees to the left of facing along the wall. Turning keeps both distances |
| "Push to the bottom wall", "Push back to the red line" | Square the robot and slide it to the wall, or slide it along the wall onto the line |
| "Save as start position" | Name, launch area and program. The attachments on the robot are kept |
| "Done" | Back to the view from before |

Dashed rulers with cm labels run from the robot's edges to the wall and the line. A robot inside a wall or a model shows "The robot is in the bottom wall. Move it up 9 cm." and Run waits. A robot partly out of the launch area shows "The back of the robot is 5 cm past the red line. Move it back into the launch area." or "The fork is 8 cm past the curved line of the launch area. Move it back toward the corner." Run still works, and the warning also shows in the Start list and under the match plan row.

After a run the bar stays on screen above the timeline and says where the run started ("The run started 5 cm from the bottom wall, ..."). Move robot puts the robot back at its start and opens the top view in one click. The score box hides while the robot is being placed.

When an attachment reaches more than 3 mm below the robot's own lowest point, the bar says "The attachment hangs 4 cm below the wheels, so the robot sits on it and the wheels can't grip the mat. Move that part up in Build." The Build tab's Checks list names the part ("Beam 9 hangs 4 cm below the wheels.") while the attachment shows on the faded robot. A run sets the robot on its lowest point (`live.load_robot`), so such a part lifts the wheels.

#### The build, run and move loop

Going to the Build tab opens the attachment of the Program tab's start position, once for each attachment, so a file the student picks in Build stays open until another start is picked. Try it on the field runs it from that start. The Program tab keeps its own camera when the Build tab frames its model. Before the first run of the page, the score box says "Pick a start and press Run. Click Build to change the attachment, or Move robot to move the robot." with a "Show me the steps" link to Help, which lists the loop in six steps.

The loop "change the attachment, change the program, run, move the robot, run again" from the Program tab takes 9 clicks: Build, a part in the list, a hole on the attachment, Try it on the field, a number in a block (then typing), Run, Move robot, an arrow button, Run. Searching the part list and pressing ▶ for another fit add to that when needed.

A replay from a match result or a test shows a block program as blocks that can't be changed. "My program" goes back to the student's own blocks, and so does pressing Run.

#### Launch checks

The right panel lists the launch rule and two app checks with "OK" or a problem:

| Check | Problem text |
|---|---|
| Robot and attachments completely in the launch area (rule 13) | "Outside the launch area by 8 mm (left drive wheel)" |
| Anything the robot will move completely in the launch area (rule 13) | "Loose piece outside the launch area by 4 mm" |
| Not touching mission models | "Touching the M03 rock" |
| No overlaps in the robot | "2 overlaps. Open in Build" |

In the 3D view, the launch area outline is drawn on the mat. Any part that crosses it turns red and gets a label with the same text. Height isn't a launch rule in BIOGLOW, so launch mode doesn't draw the height box.

Failed launch checks don't stop a run. A run from a bad position shows "Launch rule broken" in its result, and a match marks that launch's points as not counting, because students need to try a design before it fits.

#### Inspection mode

Inspection mode places every piece of the team's equipment at once: the robot, every attachment in the project, every jig and every team-built piece. The student drags them into the launch areas the way the team would for the referee. The 305 mm height box is drawn over both launch areas.

| Check | Result text |
|---|---|
| All equipment in the two launch areas, under 305 mm | "OK" or "Lift arm over 305 mm by 12 mm" |
| All equipment in one launch area, under 305 mm | "Fits in one launch area, 20 points" or "Needs both launch areas, 0 points" |
| One controller | "OK" or "2 hubs. A match allows 1" |
| Up to 4 motors | "OK" or "5 motors. A match allows 4" |
| Allowed sensor types | "OK" or the type that isn't allowed |

The inspection layout is saved with the project, and the match result uses it for the inspection points.

#### Empty and error states

With no environment, the field view shows a plain floor and says "Pick an environment to place the robot on a field." with a button that opens the environment dropdown. With an environment that has no launch areas, the robot can be placed anywhere, and the checks say "This environment has no launch areas. Ask your coach to draw them in the environment editor." With no start positions, the list says "No start positions yet. Drag the robot into the launch area, then click Save as new position."

### Program

The Program tab is where students spend most of their time. It holds the core path on one screen: the Start list, the program editor, Run, the 3D field and the score. Everything else is in the Details panel or a menu, closed until a student opens it.

#### Layout at 1366x650, 1280x600 and 1093x520

| Region | Size | Contents |
|---|---|---|
| Program editor | A third of the width, at least 340 px (450 px at 1366, 422 px at 1280, 360 px at 1093), full height | One header row: the program list, "Undo", "Redo" and "More". The editor fills the rest |
| Run bar | The rest of the width, 44 px tall | "Start" list, "Run", the run state and "Details" at the right |
| 3D view | The rest of the width and height | The field and robot. The score panel sits at its top left, the "View" menu at its top right and the timeline across its bottom |
| Details panel | 320 px (280 px below 1200 px), closed by default | Beside the 3D view, which narrows while it's open |

With the Details panel closed, the 3D view covers 58 percent of the page at 1366x650, 57 percent at 1280x600 and 56 percent at 1093x520. Blockly starts at 70 percent zoom below 1200 px and 80 percent above.

The divider between the editor and the right column can be dragged. Double-clicking it gives the right column the whole width.

The Blockly toolbox is a 108 px category column of buttons with 14 px color squares, and its block list closes after the student drags a block out.

#### Layout at 1920x950

The editor is 700 px wide and the Details panel 380 px. The rest is as above.

#### Program editor

The program list in the editor header picks the program. The "More" menu next to it holds "Show as Python", "Export for SPIKE app (.llsp3)", "Import from SPIKE app (.llsp3)", "New block program", "New Python program", "Rename" and one "Copy example" item per example program. While Python is shown for a block program, a "Back to blocks" button appears in the header. "Go to running block" appears in the header only during a block run. The Blocks editor uses this app's own category names, colors and block wording: "Motors", "Driving", "Lights and sound", "Sensors", "Start and wait", "Repeat and decide", "Math", "Variables" and "My blocks". The block meanings match the SPIKE word blocks so `.llsp3` files round-trip. The Python editor is a code editor with line numbers and SPIKE 3 Python completion for `hub`, `motor`, `motor_pair`, `color_sensor`, `distance_sensor` and `force_sensor`.

"Show as Python" on a block program shows the Python the interpreter would run, read-only, for students learning to move from blocks to Python.

#### Run bar

The run bar shows only the controls that do something at that moment. Before a run it holds the Start list, "Run" and "Details". During a run, "Pause" takes Run's place and "Stop" appears. While paused, "Step" appears. After a run, "Run" and "Reset" show.

| Control | What it does |
|---|---|
| "Start" list | The start positions, grouped under "Left launch area (red)" and "Right launch area (blue)". Picking one moves the robot there and opens the program it names. "Where you left it" is the first row after the student drags the robot. Disabled during a run |
| "Run" (Ctrl+Enter) | Resets the field and the robot to the start position and runs the program. It's the primary button until a run starts, then "Pause" takes its place |
| "Pause" / "Continue" (Ctrl+Shift+Enter) | Pauses playback and the simulation |
| "Step" | Shown while paused. Advances one 10 ms hub tick. Its menu has "Step to next block" |
| "Stop" (Esc) | Shown during a run. Ends the run. The field stays as the run left it |
| "Reset" | Shown after a run. Puts the field and robot back to the start position, so the student can drag the robot again |
| Run state | "Ready", "Running 14.2 s", "Paused 14.2 s" or "Finished 30.0 s", in neutral gray. When the simulation can't keep up, gray text after it says how fast it really runs, such as "running at 0.8x" |
| "Details" | Opens and closes the Details panel |
| Conditions text | In the score panel, "Perfect conditions" or "Random changes on, Practice table" in gray, so a student always knows which kind of run is playing |

"Speed", "Run settings" and "Save run" moved from the run bar into the Details panel's Settings and Runs tabs. A first-day student runs at 1x with the default settings, and the controls she doesn't need no longer sit between her and Run.

When the start position's program start is a button or force sensor press, "Run" does the presses for the student and the Output tab shows "Pressed Right, Right, Center to start". A program that waits for a press the start position doesn't give runs until the time limit, and the Output tab shows "The program is waiting for the center button. Set how the program starts in Field, or click the center button in the Hub tab."

The timeline under the 3D view shows simulated time from 0 to the time limit. After a run, dragging the timeline replays any moment, and the hub panel and score panel show the values at that moment.

#### Score panel

The score panel sits on the field view's top left. It shows "Score 45" at 20 px and then each mission with points by its rulebook name, such as "M04 Lucky Leaves 10", with missions at 0 left out, and the first two things the robot hit. A "Show why" link under the missions opens what each mission of the start position needs, done or not, and lists that start's missions that scored 0. It starts closed on every run. The panel is never taller than 40% of the field view and scrolls inside itself, so it stays clear of the launch areas at 1093x520. With no environment, the panel says "No environment, so there's no score."

#### Runs slower than real time

When the simulation runs slower than the chosen playback speed, the timeline shows two bars: a light bar for the time the server has simulated and a dark bar for the time played, and a legend after the bar names both: "Played 14.2 s" and "Simulated 16.6 s".

At "1x" and slower, playback starts after the server has 2 s of frames ready. If playback catches up with the simulation, the view holds the last frame and shows "Waiting for the simulation" until 2 s more are ready. "As fast as possible" plays frames as they arrive. While the simulation is ahead of playback, "Stop" stops the simulation at the frame on screen, so the result matches what the student saw.

If simulated time doesn't move for 3 s of real time while the program runs, the app stops the run and says "The program ran for 3 seconds without letting the robot's time move forward. A loop with no wait in it does this. Add a wait of 10 ms inside the loop." The message points at the loop's block or line when the interpreter knows it.

#### 3D view during a run

The current start position is drawn as a faint outline on the mat. Mission models move as the robot pushes them. "Follow robot" keeps the camera at the same offset from the robot. "Show the drive path" (on by default) draws where the robot will drive with the program, as an orange line from the start, worked out with no mission models in the way, and labels it "Where the robot will drive (it drives through models in this preview)". After a run the path the robot really drove is drawn in blue on top of it. A previous saved run can be shown as a transparent copy of the robot, chosen from "Compare with run" in the saved runs list.

Clicking the force sensor in the 3D view presses it for as long as the mouse button is held. The cursor changes over the force sensor during a run so students can find it.

#### Draw a route

"Draw a route" sits next to "Move robot" in the bar under the field. It turns on Move robot, so the student drags the robot or its blue turn handle to set the robot's start, and frames the whole mat in the top view. A panel under the bar holds the rest.

"Choose the part of the robot to steer by" picks the spot the route is drawn for: "Middle of the robot" (the point between the wheels), "Front of the robot" (the front of the robot's outline, on its center line) or "Pick a spot on the robot", which asks for a click on the robot or its attachment. A green ring marks the spot on the robot. With an attachment on, students draw where the attachment has to end up.

Clicking the mat adds a point, and dragging a point or its number moves it. Points snap to 15° steps from the way the robot faces and to 1 cm steps along the leg. Holding Shift turns the steps off. Delete or Backspace removes the chosen point, and so does "Delete point". For the chosen point the panel has "Go backward here" (the leg ending at that point drives backward), "Turn the robot here" with 15° turn buttons and "No turn" (the chosen point's ghost also has a blue turn handle like the start robot's, in 15° steps, with Shift for 1° steps), and "Arm" with a motor port, degrees and speed, which runs that motor after the robot gets there.

The field shows three lines and the ghosts. "Your drawn route" is green. "Where the wheels go" is a gray dashed line for the point between the wheels. A faint dashed outline of the whole robot, attachments included, sits at each point, facing the way the robot will face there. "Make the program" writes the route as a new block program named "Route" and opens it in the editor. It then draws "Where the program drives" in orange, the path of the steering spot in the drive preview, and labels each point with how far off the program gets there, such as "2: 4 mm off". The note under the field says how far the program ends from the last point. Run works on the new program like any other. Once the student edits the made program's blocks or opens another program, the orange line and the misses go away and the note says "The program changed. Make it again to see where it drives."

A point the robot can't reach by turning in place and driving straight gets a message in plain words, such as "Point 2 is too close to the side of the robot to reach by turning and driving straight. Move it farther from the robot." A point closer than the attachment's reach says the robot will back up to get there.

The program uses the handout program style: "set movement motors to A+E", "set 1 motor rotation to 27.6 cm moved" from the real wheel size, drives at 40 % rounded to 0.5 cm, and gyro turns at 10 % to whole degrees. The math is in `spike/blocks/route.py`.

#### Details panel

The Details panel opens beside the 3D view from "Details" in the run bar. Whether it's open is kept per browser. It opens by itself on the Output tab when a Python error or the no-wait watchdog stops a run.

| Tab | Contents |
|---|---|
| Output | The program's `print` output and messages from the app, with the simulated time of each line. A Python error shows the traceback with the line number as a link to that line |
| Hub | The 5x5 light matrix, the center light color, and the left, center and right buttons, which the student can click and hold. The center button stops the program, the same as on a real hub |
| Ports | One cell per port with the device's name and its values: angle, speed and position for a motor, and color, reflected light, distance or force for a sensor. A force sensor has a "Press" button |
| Plots | Up to four values ("Motor A angle", "Color sensor E reflection") plotted against time. Dragging the timeline moves a marker on the plot |
| Settings | "Speed" ("0.25x" to "4x" and "As fast as possible"), "Time limit (s)", "Mat", "Physics", "Random changes", the start position as x, y and heading in mm, "Place on the line" on the line oval mat, and the notes about what isn't simulated yet |
| Runs | "Save this run" and the saved runs, each with "Replay". The last 10 runs are kept until the project closes even without saving |

The panel switches to the Output tab on a Python error, never on a plain `print`.

#### Current block

During a block run, the executing block in each running stack gets a colored outline. If the student has scrolled away, a "Go to running block" button jumps to it, and a "Running" label at 13 px sits next to the block. For Python, the editor marks the current line when the interpreter reports it (see open questions).

#### Errors

| Problem | What the app shows |
|---|---|
| Python syntax error | The line is marked before the run starts, with "Line 12, missing closing bracket". Run is disabled until it's fixed |
| Python error during the run | The run stops. The Output tab opens with the traceback, and the editor marks the line |
| Loop with no wait | The watchdog message above |
| Program uses a port with no device | "The program uses a motor on port C, and nothing is on port C. Assign it in Build, Ports." with a link |
| Robot fails validation | The run starts, and the run bar shows "The robot has 2 problems. Results may be wrong." with a link to Build |
| Robot tips over | The run continues. The Output tab shows "Robot tipped over at 12.4 s" |
| Launch rule broken | "Launch rule broken. Robot outside the launch area by 8 mm." on the run result, with a link to Field |
| Time limit reached | "Stopped at the time limit, 30 s" in the Output tab |

#### Empty states

With no program, the editor shows "No program yet." and buttons for "New block program", "New Python program" and "Import .llsp3".

### Match planner

A match is a list of launches played in 150 s. The match planner is where a team plans that list, where the equipment sits in home, and how the field is set before the match.

#### Layout

At 1280x600 a match timeline (64 px tall) across the top shows 0 to 150 s with one block per launch and one per change between launches, with "Run match" at its right end. Below it, the launches table takes the left 860 px and a "Match setup" panel takes the right 420 px. At 1920x950 the table shows every column without scrolling, and a top view of the field under the setup panel shows the selected launch's start position.

#### Launches table

| Column | Contents |
|---|---|
| # | Launch order. Rows are dragged to reorder |
| Start position | Dropdown of start positions. The position sets the launch area, attachments, arm angles and how the program starts |
| Attachments | Read from the start position |
| Program | Dropdown of programs |
| Change time | How long the team takes at the table before this launch, in seconds. Defaults to 8 s |
| Comes back to | "Left home", "Right home", or "Stops in place" (allowed only for the last launch) |
| Launch time (s) | Measured from the last time this launch was simulated, or "Not run yet" |
| Missions | The missions this launch is meant to score |

Clicking a row selects it with the selected style. "Add launch", "Duplicate launch 2" and "Delete launch 2" sit under the table and name the selected row, and "Undo" brings back a deleted launch. A row with a problem shows a cross icon on the cell at fault, so the problem and the selection look different. The timeline marks each change at the table as a gray block labeled "8 s", and a legend under it names launches and changes. The timeline colors any part past 150 s red and says "The plan is 162 s, 12 s over the match length." The last launch defaults to "Stops in place", because rule 15 lets a team stop the robot without losing a token when it won't launch again.

#### Match setup panel

| Control | What it sets |
|---|---|
| "Equipment in home" | Each attachment, jig and team-built piece with "Left home" or "Right home" at the start of the match |
| "Docks" | Which of M13, M14 and M15 sits on the mine, city and farm dock. Each model goes on one dock |
| "Referee setup" | "Standard", "Random" or a setup number |
| "Variant" | The environment variant, such as "Tree taped" |

The planner checks the plan against the home rules and lists each problem under the table, with what to change. When there are problems, the run button reads "Run match anyway (1 problem)", because a team may want to see what happens:

- An attachment must be in the home section the robot launches from, because technicians can't hand anything from one home section to the other (rule 14). "Launch 2 starts in the left launch area, and the M03 pusher is in right home."
- A launch must start in the home section the previous launch comes back to. "Launch 2 starts in the left launch area, and launch 1 comes back to right home."

#### Running a match

"Run match" runs the whole list on one field, with the field state carried over between launches. The view switches to the 3D field with the match clock and a progress bar ("Launch 2 of 4, 38 s of 150 s simulated"). At "As fast as possible" the student can skip watching and go to the result.

A launch ends when the robot and everything touching it are completely in a home section, after the robot has left home. The app then advances the clock by the next launch's change time. Three other endings follow the interruption rules:

- If the launch's time limit passes with the robot partly outside home, the app counts an interruption, takes a precision token, and puts the robot back in the same home section (rule 15a).
- If the robot and everything touching it are completely outside home, the app counts an interruption, takes a token, and puts the robot in the home section the plan's "Comes back to" names (rule 15b).
- For the last launch set to "Stops in place", the robot stops where it is at the match end with no token lost.

Loose pieces the robot picked up outside home and still holds when it's interrupted go to the referee: the app removes them from the field for the rest of the match (rule 15). Pieces the robot brings back into home on its own stay with the team.

If the robot comes back to a different home section than the next launch needs, the app stops the match there and scores the field as it stands, with "Launch 3 couldn't start. It needs the left launch area, and the robot came back to right home."

### Match result

The match result opens when the match ends and stays available from the Match tab's "Saved results" button. A header row holds "Back to the plan", the plan name and time as the heading ("Three launches, left side, 3:41 PM") and a details line with the environment, variant, referee setup and conditions.

#### Layout

At 1280x600 the match timeline runs across the top with the real launch times, the token count, and markers for interruptions. Below it, the left 60 percent holds the mission table and the right 40 percent holds a top view of the field at the end of the match. At 1920x950 the field view is larger and the mission table shows the conditions without opening rows.

#### Totals

The totals line reads, for example, "Total 200" at 28 px, "Inspection 20", "Precision tokens 5 left, 50 points", "Interruptions 1", and ends with a "Run match again" button. Inspection points come from the saved inspection layout in Field.

#### Mission table

| Column | Contents |
|---|---|
| Mission | "M03 Flip the Rock" |
| Points | Points scored |
| Launch | Which launch scored it |
| Conditions | Opens to show each condition with "Passed" or "Failed" and the measured value, such as "Rock 18 mm from its start position, needs within 10 mm" |

Each condition shows a check or a cross icon. Scored missions are listed first. Clicking a mission colors its models in the field view, and the field view marks each scored mission with a check and each mission that was tried and didn't score with a cross, with a legend under it. The robot outline never covers a mission label. "Replay" next to a launch opens it in Program with the field as it was at the launch's start.

Rule problems are listed under the table, such as "Launch 3 started with the fork outside the launch area. Its points don't count." and "M10 scores 0, because a mission model that touches your equipment when the match ends can't score for this mission." The rule's rulebook name, No Equipment Constraint, appears in the tooltip Conditions the app can't check show "Not scored in the app", such as the M07 bonus that needs an opposing team. Rule notes from the environment are listed as text.

### Random changes panel

The Random changes panel sets which random differences from a perfect run the simulation adds, and how strong each one is. It uses the twelve changes, the two presets and the Off, A little and A lot settings from the plan's Testing section. It appears in three places:

- In Program, from "Random changes" in the run settings popover. A single run uses perfect conditions by default, so the student turns changes on only to try them.
- In the Tests setup form, for a test of one run. The default is the "Practice table" preset.
- In the Tests setup form, for a match test. The settings apply to every launch in the match, and each run of the match draws new random values.

#### Layout

The panel opens as a 560 px wide panel over the right side of the screen, the full height of the work area, with "Done" at the bottom. At 1280x600 the twelve rows scroll inside the panel, and at 1920x950 they fit without scrolling.

At the top, the two preset buttons "Perfect conditions" and "Practice table" sit next to a "Show numbers" checkbox. When the student changes a row after picking a preset, the preset name gets "(changed)" after it. Under the presets, each change has a row with its name, a one-line description, and three buttons: "Off", "A little" and "A lot".

| Name | Description under the name |
|---|---|
| Start position a bit off | The robot starts a few millimeters off and turned a little |
| Mission models moved a bit | Every mission model sits a little off its spot on the mat |
| Dusty wheels | Both tires have a little less grip |
| One wheel slips more | One tire has less grip than the other |
| Dusty mat | Some patches of the mat are slippery |
| Bumpy mat | The mat has small waves in it |
| Table not level | The whole table tilts a little |
| Low battery | Motors are a little slower and weaker |
| Wobbly gears | Gears wiggle a little before they turn the next gear |
| Worn tires | Tires are a little smaller, so each turn goes less far |
| Different room light | The color sensors read a little brighter or darker |
| Bendy beams | Long beams and axles bend a little under load |

"Bendy beams" stays grayed out, with "Not available yet" in place of its buttons, until the flex work in M12 lands.

"Show numbers" adds the values behind each setting to its row, from the plan's table, such as "A little, 90% of normal" for "Dusty wheels" or "A lot, 10 mm and 3 degrees" for "Start position a bit off". Coaches change the numbers in the test file, and the panel shows them without editing them.

The referee setup isn't in this panel. It has its own control, because the rulebook decides it and it moves pieces much farther than "Mission models moved a bit".

#### What the app records

Each run records every change that was on, its setting, and the random values it drew, such as which tire slipped more and by how much. Saved runs, match results and test reports keep this record, so "Replay" plays the run again with the same values. In Program, a replayed run lists its changes above the score panel, such as "Dusty wheels, grip 76% of normal".

### Tests

The Tests tab repeats a run or a whole match with random changes and reports how often it works. The test file is the save format, and the screen is a form over it.

#### Test file additions

The plan's test format names the model, program, field, start position, checks, `runs` and `random_changes`. This spec adds `kind`, `attachments`, `program_start`, `referee_setup` and `variants` to it, and `docs/virtual-environment.md` needs the same change:

```yaml
test: 0.2
kind: run              # or: match
model: robot.tdl.yaml
attachments: [attachments/m04-lucky-leaves.tdl.yaml]
program: programs/m04.llsp3
field: ../environments/bioglow-2026
start: {area: launch-left, x: 120, y: 80, heading: 0, arms: {D: 0}}
program_start: [center]
seconds: 30
checks:
  - {score: M04, at_least: 10}
runs: 20
random_changes:
  preset: practice-table
  start_position: a-lot
  bendy_beams: off
referee_setup: random
variants: [tree-taped, tree-not-taped]
```

A start position chosen by name in the form is written inline, as the plan's format has it, so renaming or deleting the position later doesn't change the test. A match test uses `kind: match` and `match: matches/full.match.yaml` in place of the model, program and start, and its checks can name the total or any mission.

When a test starts, the app copies every input file (robot, attachments, pieces, programs, the match plan and the environment's version and hash) into the report folder, and the runs use those copies. A student who edits the program while the test runs doesn't mix two versions into one report.

#### Layout

At 1280x600 a left panel (320 px) holds the test list and the setup form, and the right side holds the report for the selected test. At 1920x950 the left panel is 380 px and the report shows its plot and its runs table side by side.

#### Setup form

| Field | Default |
|---|---|
| Test name | "Untitled test" |
| What to test | "One run" or "A match" |
| Start position, program | From the context bar (for one run) |
| Match plan | The current plan (for a match) |
| Seconds | 30 for one run, 150 for a match |
| Checks | "Add check" with the kinds "Mission points at least", "Total at least", "Robot ends within x mm of a point" (the point is clicked on the mat), "Robot doesn't tip", "Robot ends in home" |
| Runs | 20 |
| Random changes | "Practice table". A button opens the Random changes panel, and the form shows a one-line summary such as "Practice table, Start position a bit off set to A lot" |
| Referee setup | "Random" |
| Variants | The default variant only, or a checklist |

Every test runs once in perfect conditions first, then the set number of times with new random changes each time, as the plan describes.

The "Run" button shows the run count and the estimate from the measured rate, such as "Run 21 times, about 9 minutes".

#### Running

The report area shows one cell for the perfect conditions run and a grid of cells for the random-changes runs. Each cell fills when its run finishes, green with "Pass" or red with "Fail". The header shows the time so far and the updated estimate. "Stop" keeps the finished runs and reports on them, labeled "Stopped after 12 of 20 runs".

#### Report

From top to bottom:

- Two results side by side. "Perfect conditions" shows "Passed" or "Failed" with the score. "Random changes" shows the pass count, such as "12 of 20 passed", with the lowest, middle and highest score. Under them is one line per check with its pass count. When the perfect conditions run passes and some random-changes runs fail, a line under the results says "Passes in perfect conditions and fails with random changes. Click Find what breaks it to see which change causes the failures."
- An end position plot: the mat in top view with a dot where the robot ended in each run, a filled dot for a pass and a cross for a fail, and the target circle for an end-position check. The perfect conditions run is a larger dot. Hovering a dot lists that run's random changes in words with their values, such as "Dusty wheels, grip 76% of normal" and "Start position a bit off, 7 mm left, 2 degrees". Clicking a dot replays the run in Program with those changes.
- A score plot with one dot per run on a score axis.
- A runs table with one row per run: the score, each check, and the random changes that run had, with their values. Sorting by any change's value often shows the cause, such as every failed run having grip below 80% of normal.
- A "Find what breaks it" button with its estimate, such as "Run 55 times, about 23 minutes". It runs the test five times with each random change on its own, set to A lot, and lists the changes in order of how many runs failed, as in the table below. Each line opens to show its five runs, and each run can be replayed. Changes with 0 failures are listed last in gray.

| Random change | Result |
|---|---|
| One wheel slips more | 4 of 5 failed |
| Start position a bit off | 3 of 5 failed |
| Dusty wheels | 2 of 5 failed |
| Bumpy mat | 0 of 5 failed |

For a match test, the report replaces the end position plot with a table of each mission's success rate across runs.

Clicking any run opens it in Program with the same random changes, values and referee setup, from the copied input files, so the student can watch the failure. If the current files differ from the copies, a note says "This run used the program as it was when the test started."

"Export report" writes an HTML page with the tables and plots, so a coach can keep it or print it.

#### Empty and error states

With no tests, the report area says "No tests yet. Set up the run in Field and Program, then click New test here to repeat it."

### Classroom teacher view

This screen is in the classroom app only (M21), and it's the lowest priority in this document. The teacher sees the whole class on one page.

#### Layout

At 1280x600 the screen is a table of students with a filter row at the top. At 1920x950 a side panel (480 px) shows the selected student's robot render, program and last test report.

| Column | Contents |
|---|---|
| Student | Name from the roster |
| Attachments | The number of attachments |
| Program | The latest program's name and when it changed |
| Assigned test | The test the teacher assigned, and its pass rate from the student's last run, such as "14 of 20" |
| Last active | Time |

Controls above the table are "Assign environment and test" (picks an environment and a test file, then the class or chosen students) and "Show Asha's robot to class", which names the selected student and copies that robot into every student's attachment library as a read-only file. Each row ends with an "Open project" button that shows that student's project read-only in the normal areas. The table shows the whole class without paging at 1280x600 for up to 12 students, and the search box has the placeholder "Student name". Students without a test run show "Not run yet", and a running test shows "Test running, 9 of 21 runs" in neutral gray.

## Server mode

`robotbench studio --host 0.0.0.0` lets a Chromebook on the same network open the app. The default host is 127.0.0.1, which serves only the computer it runs on. With any other host the server:

- makes a random access key and prints the link with it, such as `http://192.168.1.20:8780/?key=...`. The first page load with the key sets a cookie and redirects to the same address without the key. Every request and WebSocket without the cookie gets "This page needs the link with its access key. Ask the person who started robotbench studio for the link." with status 403;
- doesn't open a browser on the server;
- prints "Anyone on this network who has the link can open these projects and run programs on this computer. Share it only with your team, and stop the server with Ctrl+C when you're done.";
- keeps every project in one projects folder: the parent of the project given on the command line, the folder given, or `Documents\robotbench\projects`. The start screen lists that folder, and "New project" always creates there;
- hides every control that asks for a folder on the server: the folder field on the start screen, "Open a project from another folder", "Remove" on project rows and "Show project folder". The server refuses `/api/open` and ignores a folder sent to `/api/new`.

Programs already move through the browser: "Export for SPIKE app" downloads the `.llsp3` file, and "Import from SPIKE app" uploads one. Build's "Import model file" picks from the library on the server, so it needs no path.

A Chromebook can't reach the app if the server's firewall blocks the port. Windows asks the first time Python listens on the network.

## Main flows

### A new student runs the Advanced Driving Base with the M04 fork on the BIOGLOW field

The coach has already imported the BIOGLOW environment with a photo of the team's mat.

1. The student starts the app. The start screen lists "BIOGLOW 2026-27, version 3" under environments.
2. The student clicks "New project", types "Team 4 runs", picks the Documents folder, chooses "Advanced Driving Base" as the robot and "BIOGLOW 2026-27" as the environment. The app makes the folder `Documents\Team 4 runs`.
3. The project opens in Build. The robot is already built and the Checks tab has no count.
4. In the context bar, the student opens "Attachments", clicks "Add from library" and picks "M04 Lucky Leaves". The app copies `m04-lucky-leaves.tdl.yaml` and the lift arm it imports into `attachments/`, and the fork appears on the robot.
5. The student clicks the "Field" tab. The robot appears in the left launch area, with the fork's tip red and the label "Outside the launch area by 20 mm (fork)".
6. The student drags the arm angle slider up until the fork is inside the outline, clicks "Back to wall", and moves the robot sideways with the arrow keys. The student clicks "Save as new position" and types "Launch 1, M04".
7. The student clicks "Program", then "New block program". The editor opens with an empty start block.
8. The student adds blocks to drive forward 600 mm, lower the arm 90 degrees and drive back, then presses Ctrl+Enter.
9. The robot drives on the field. The current block is outlined as it runs. The run bar shows "Simulating at 0.8x real time", and playback pauses once with "Waiting for the simulation".
10. The run ends. The score panel shows "Score 0". The student clicks "Mission details" and sees "M04, one leaf removed, failed. Leaf still touching the nest."
11. The student changes the drive distance to 645 mm and runs again. The score panel shows "Score 10" and "M04 Lucky Leaves 10".
12. The student adds a second pass for the other leaf and runs again. The score panel shows "M04 Lucky Leaves 30", and the student clicks "Save run".

### A coach imports the BIOGLOW environment from a phone photo

1. The coach has an environment folder from the team's private repository, with `environment.yaml` and the mission model files, and a phone photo of the team's mat taken from a step stool.
2. On the start screen, the coach clicks "Import environment", then "Choose folder". The models validate one by one, and all show "OK".
3. In "Mat image", the coach picks the photo and clicks "Photo (mark the mat edges)".
4. The coach clicks the bottom left, bottom right and top right corners. The top left corner is behind the wall in the photo, so the coach clicks "Corner hidden".
5. The preview's grid bends along the top edge, and the report says "Edges straight to within 7 mm" in orange. The coach adds three edge points along the top edge and two along the left edge. The report changes to "Edges straight to within 2 mm".
6. The coach clicks "Use this image". The check step shows "3 mission models have no position yet".
7. In the environment editor, for each unplaced model, the coach clicks "Place using two marks", clicks two corners of the footprint, and clicks the matching corners of its printed outline on the mat.
8. In Rules, the coach checks the values the environment file came with against the rulebook: 150 s, the inspection rules, the token table and the No Equipment Constraint boxes.
9. In Scoring, the coach clicks "Check scoring", flips the M03 rock by dragging it so the research flag goes down, and sees "M03 Flip the Rock 20". Dragging the rock back to where it started gives "30". The coach repeats this for each mission and compares the total with a hand count.

### A student builds a new attachment and tries it

1. In Build, the student opens the file selector, clicks "New attachment", and names it "M12 hook". "Show robot" is on, so the robot appears gray around the empty attachment.
2. The student searches the palette for "beam 7", clicks it, clicks the beam's end hole, then clicks a free hole on the lift arm. The beam appears, attached.
3. The beam points down, and the student wanted it forward, so the student presses R twice. "Option 3 of 4" shows the beam pointing forward.
4. The student adds two pins and an L-beam the same way. The Checks tab says "Checks, 1 problem", and the L-beam is red with "L-beam 2x4, #1 overlaps Beam 7, #1 by 3.0 mm". The student presses F to flip the L-beam and the problem clears.
5. The student opens the Try tab and clicks "+90" on port D. The arm lifts and the hook clears the robot.
6. In Field, the student saves a new start position "Launch 3, M12" with the hook attachment.

### A team plans and runs a three-launch match

1. In Match, the team clicks "Add launch" three times and picks the start positions "Launch 1, M04", "Launch 2, M03" and "Launch 3, M12", each with its program.
2. In the match setup panel, the team puts the M04 fork and the M12 hook in left home and the M03 pusher in right home, and picks M13 for the mine dock, M14 for the city dock and M15 for the farm dock.
3. The planner shows "Launch 2 starts in the left launch area, and the M03 pusher is in right home." The team moves the pusher to left home, and the problem clears.
4. The timeline shows 31 s, 22 s and "Not run yet" for the third launch, with 8 s change times. The team runs the third launch from its row to measure it, and it takes 40 s. The total is 117 s.
5. The team sets "Referee setup" to "Random" and clicks "Run match".
6. Launch 2's time limit passes with the robot 60 mm outside home. The app counts an interruption, puts the robot back in left home, and the token count drops to 5.
7. The match result shows the total, "Precision tokens 5 left, 50 points" and the interruption. M12 shows 0 points, and opening its conditions shows "Cane at 30 degrees, needs above 80".
8. The team clicks "Replay" on launch 3 to watch the hook miss the cane.

### A student checks how reliable a run is

1. In Program, the student has a run that scores M03 every time. The student opens Tests and clicks "New test", and the form fills in from the context bar.
2. The student adds the check "Mission points at least" with M03 and 20, and leaves the runs at 20 and the random changes at "Practice table". The button says "Run 21 times, about 3 minutes", and the student clicks it.
3. The grid fills. The perfect conditions run passes, and the random-changes runs pass 12 of 20.
4. The end position plot shows the failed runs ending to the left of the target. The student clicks "Find what breaks it", and the list puts "One wheel slips more, 4 of 5 failed" first.
5. The student clicks a failed run in that line, and it opens in Program with "One wheel slips more" listed above the score panel. Watching it, the student sees the robot slip as it turns while pushing the rock.
6. The student slows the turn in the program and runs the test again. The random-changes runs now pass 18 of 20.

## Decisions

| Decision | Reason |
|---|---|
| The environment is referenced by a path and isn't copied into the project | Environments hold private transcriptions that a coach keeps in one place, and a copy in every project would go out of date |
| A start position stores a list of attachments, the arm angles and how the program starts | A launch is planned with its tools, and the launch rule and the program's button presses depend on them |
| Block programs are saved as `.llsp3` | The SPIKE App opens them directly, and the team doesn't keep two copies of a program |
| The design size is 1366x650, and every screen also fits 1280x600 and 1093x520 | 1366x650 is what Chrome leaves on a school Chromebook. 1093x520 is the same screen at 125 percent zoom |
| No context bar and no bottom status bar, and the view buttons are one "View" menu inside the 3D view | At 1093x520 every row of pixels is worth more to the 3D view, and six view buttons covered the score panel |
| Start positions are picked in the Program tab's run bar, and Field setup is a mode of the Program tab | A student picks a start, runs and adjusts on every attempt, and a separate tab made her switch back and forth |
| The Program tab is first and opens by default | It holds the whole first-day path: start position, program, Run, score |
| The hub, ports, output, plots, run settings and saved runs are in a Details panel that starts closed | A first-day student needs none of them, and the 3D view keeps 56 to 58 percent of the page |
| Server mode needs an access key in the link and never asks for a server path | Anyone on the school network can reach the port, and a Chromebook user can't browse the server's folders |
| The tab is "Program", the button is "Run", and match steps are "Launches" | One word for one thing, and "launch" is the rulebook's word |
| Run is Ctrl+Enter and Stop is Esc | F5 and F11 belong to the browser, and Space types in the Python editor |
| A score panel is always visible in Program | The score is what a student checks after every run, and it shouldn't sit in a closed panel |
| Left-drag orbits in Build and Program, and moves objects only in Field and the environment editor | Students orbit far more often than they move anything |
| A connection is placed when the target is clicked, and Rotate, Flip and Spin change it afterward | Students see the result before choosing an option |
| Overlaps and launch rule problems don't block a run | A student halfway through a design still wants to watch it drive. A match marks those points as not counting |
| Height is checked at inspection, not at launch | That's where the BIOGLOW rulebook puts it (rules 11 and 13) |
| Every rule has a "Checked at" time | Seasons check rules at inspection, at launch, during the match and at the end, and the app needs to know when |
| Scoring condition kinds include counts, "at any time", "only one of", start-position match and dock-dependent bonuses | BIOGLOW uses all of them, and each mission was checked against the list |
| A launch ends when the robot and everything touching it are completely in home | Rule 15 asks technicians to wait for that before touching the robot |
| A wrong home section stops the match | A real team can't make that launch, so points from later launches couldn't happen at a real table |
| The last launch defaults to "Stops in place" | Rule 15 lets a team stop a robot that won't launch again without losing a token |
| Dock choice is part of the match setup | The rulebook makes it a team choice before each match |
| Edits wait in browser storage until the server writes them | A server crash or a closed terminal shouldn't lose a student's last minute of work |
| Random changes have names a student recognizes from a practice table, each set to Off, A little or A lot | Students pick and read them without knowing what backlash or friction means, and coaches still see the numbers with "Show numbers" |
| Every test runs once in perfect conditions before the random-change runs | A failure in perfect conditions points at the program, and the comparison separates it from a build or placement problem |
| Saved runs record the random values each change drew | A failing run replays exactly, so the student can watch the same failure again |
| A test copies its input files when it starts | Editing a program during a 10-minute test would otherwise mix versions in one report |
| Time estimates come from the measured simulation rate | A fixed estimate would be wrong by a factor of five at 0.3x real time |
| The mat photo tool takes edge points, not only corners | Phone lenses bow the edges, and table walls hide corners |
| The app ships the Competition Ready training field as its only built-in environment | Its models come with the SPIKE Prime set and can be distributed, unlike season fields |
| The center hub button stops the program | That's what it does on a real hub, and students already expect it |
| Errors show a red part and a text label together | Some students can't tell red from green, and the label also says what's wrong |

## Review response

An adversarial review of the first draft raised 18 findings. Rule claims were checked against the BIOGLOW rulebook, the field setup guide and the updates of October 14, 2026.

| # | Response | What changed, or why not |
|---|---|---|
| 1 | Accepted | Rulebook page 8 confirms the table by tokens left. The Rules tab stores a tokens-left table, and the result prints "5 left, 50 points" |
| 2 | Accepted | Confirmed on pages 9 to 12 and in Update 01. Added the scoring conditions section with 13 condition kinds and a table that scores M01 to M15 against them. The No Equipment Constraint is checked at the end of the match and zeroes that mission. The new-student flow now shows M04 at 0, 10 and 30 |
| 3 | Accepted | Rules 14 and 15 confirmed. The match planner has "Comes back to", equipment placed in left or right home, plan checks for both, the stop-in-place exception as the last launch's default, and the referee taking pieces obtained outside home |
| 4 | Accepted | Rules 11 and 13 confirmed: height applies at inspection, and one launch area earns 20. Rules have a "Checked at" time, Field has an Inspection mode with controller, motor and sensor checks, and launch mode no longer draws the height box |
| 5 | Accepted | Page 7 and Update 02 confirmed. Dock choice moved to the match setup, latches are joints, and tests can list dock setups through match plans |
| 6 | Accepted | Page 12 confirms the keystone species counts as equipment. Added `pieces/` to the project and the "Team piece" condition with an environment slot |
| 7 | Accepted | Start positions hold a list of attachments, and a dropped attachment becomes a loose body that still counts as equipment |
| 8 | Accepted | Added "Program starts" to start positions and `program_start` to the test format. Run does the presses, and a program left waiting gets a message |
| 9 | Accepted | Minimum is 1280x600. The run bar is one row with a "Run settings" popover, view buttons sit in the 3D view, the hub panel is a collapsible strip, the Blockly block list closes after a drag, Checks rows open in place, and Try is a right panel tab |
| 10 | Accepted | Added the saving and protecting work section: browser storage for unsent edits, a one-tab lock, a new folder for every new project, an edit history for undo, and a trash |
| 11 | Accepted | Added the missing environment state, environment version and hash on every result, and variants, with Update 03 tape as the BIOGLOW example |
| 12 | Accepted | Added the milestone states table. Before M16, the student drags the robot in Program |
| 13 | Accepted | Added the test file additions, inline start positions, input copies at test start, and match tests. The plan document needs the same format change |
| 14 | Accepted | Added the no-wait loop watchdog, edge points and an edge straightness report in the mat tool, and estimates from the measured rate |
| 15 | Accepted | Ctrl+Enter runs, Esc stops, the tab is "Program", match steps are "Launches", and a score panel is always visible. Pause moved to Ctrl+Shift+Enter |
| 16 | Accepted | Added the words table. The app says "Start position", "Perfect conditions", "Random changes", "Referee setup" and "Model text", uses part names in messages, and puts the Describe details behind "Details". The model text pane keeps TDL ids |
| 17 | Accepted | Prose says "the app" and the top bar shows "Robot Bench". Block categories now use the app's own names and grouping |
| 18 | Accepted | Fixed the environments empty state, defined "Add from library", removed the robot dropdown, added "Referee setup" and random changes to single runs, and stated that a jig stays in home as an obstacle and counts at inspection |

### Second review, November 25, 2026

Sri found the app "overwhelming" and asked for it to fit a typical Chromebook and to run as a server a Chromebook opens. The changes:

| What | Before | Now |
|---|---|---|
| Tabs | Build, Field, Program, Match, Tests, Build first | Program, Build, Tests, Match, Program first |
| Start positions | Field tab's left panel, by launch area | "Start" list in the Program run bar, grouped by launch area. Picking one opens its program |
| Environment name | Context bar dropdown, disabled | First line of the project menu |
| Program list and program actions | Context bar dropdown with New, Import, Rename and examples, plus two header rows with Show as Python and Export | Program list in the one header row, the rest in its "More" menu |
| Step, Speed, Run settings, Save run, saved runs | Run bar | Step shows while paused. The rest is in the Details panel's Settings and Runs tabs |
| Stop and Reset | Always in the run bar | Stop shows during a run, Reset after one |
| Hub, Ports, Output, Plots | An 80 px strip under the 3D view with "Show more" | Details panel tabs, closed by default |
| x, y and heading boxes | Over the 3D view's bottom left | Details panel, Settings tab |
| View buttons, Follow robot, Show the drive path | Six buttons in the 3D view | One "View" menu |
| Close button | Top bar, next to Help | Removed. "Close project" is in the project menu |
| Simulator state | Always in the top bar | Only when busy or stopped |
| Program save state | Editor header | Top bar save state |
| Build's Show robot, Import model file, Connectors | Toolbar | Build toolbar's "More" menu |
| Build's "Last connection" row | Always shown, mostly disabled | Shown only while it has a fit to change |
| Start screen | Folder field, open form and an environments list | Project list, a "New project" panel with the folder behind "Folder" |

The page was checked with Playwright at 1366x650, 1280x600 and 1093x520: no horizontal scroll and no cut-off controls on any screen, and the Program tab's 3D view covers 58, 57 and 56 percent of the page. The project menu was clipped by the top bar before this change and opens now.

## Open questions

1. How close the block wording can be to the SPIKE App's wording. Students know "run motor A for 90 degrees", and wording that differs too much makes imported `.llsp3` programs harder to recognize.
2. Whether every block in a SPIKE App `.llsp3` file round-trips. Blocks the interpreter doesn't support need a visible state ("This block isn't supported yet") rather than being dropped on save.
3. Whether the Python runner can report the current line during a run. The plan only promises the traceback line.
4. How fast physics runs with a full field. At 0.3x real time on 4 workers, a 21-run test takes about 9 minutes and "Find what breaks it" about 23 minutes, and the match screen should start at "As fast as possible".
5. Whether "Stop the match" is the right response when the robot comes back to the wrong home section. A real team might move the next launch to the other section instead, which the app could do automatically.
6. Which BIOGLOW missions carry the No Equipment Constraint symbol. The rulebook text extraction doesn't show the symbols, so the coach has to tick them from the printed pages.
7. How the condition kinds cover future seasons. A season that scores something the list can't express needs a new kind, which means a new app version.
8. Whether students should be able to edit the environment. A team without a coach who uses the app has to edit it themselves.
9. How to show cable length. A sensor far from its port may need a longer cable than the set has.
10. Whether the classroom app needs its own start screen for class sign-in, which the plan describes and this document doesn't cover.
11. Whether a mission model released from its dock (Update 02) needs a scoring rule of its own in future seasons, or only a joint.
