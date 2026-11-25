# Virtual SPIKE Prime environment: plan

This plan turns the library into two web apps that share one engine. The local app runs on one laptop, and the classroom app runs on a school server for a whole class. In both, you build a SPIKE Prime robot from catalog parts, program it in word blocks or Python, and test it on a field with physics. Both apps reuse the placement solver, the kinematic and MuJoCo simulations, the virtual hub, the block interpreter and the glTF export that M0 to M11 built. Most of the new work is the browser side, field objects with contact, and a test runner that repeats runs with varied conditions. The local app comes first, and the classroom app adds accounts, storage and sandboxing around the same engine.

Facts about the current code were checked on November 25, 2026.

## What exists and what's missing

| Area | What the library does now | What the environment needs |
|---|---|---|
| Building | You write TDL by hand, and `validate`, `describe`, `render` and `instructions` check and draw it. | A builder where you pick a part, click a connector on it, then click a connector on the model, with live checks after every edit. |
| Parts | The catalog has 153 parts. | Every element in the 45678 Core Set and 45681 Expansion Set, so any set build is possible. |
| Programs | `spike serve` has a Blockly editor, and `spike run` runs Python, `.llsp3` and the text form. | Blocks, Python and TDL in one app, with the current block shown while it runs. |
| Running | The server runs the whole program, then sends back one `.glb`. | A live view with run, pause, stop, step and speed controls, and a hub panel with port values. |
| Field | There's a floor mat image, and colliders exist only for wheels, tires, casters and the floor (`_colliders` in `physics/world.py`). The distance sensor casts a single ray, and the force sensor always reads 0. | Field models that the robot pushes and lifts, attachment colliders, a ray cone for the distance sensor and a working force sensor. |
| Testing | You get one run at a time, with `--ideal` to turn backlash and slip off. | Test files with checks, repeated runs with random start error and part variation, and a report of pass rate and spread. |
| Reference robot | The Advanced Driving Base has 25 overlaps, and its wheels sit about 16 mm above its ball casters. | A corrected Advanced Driving Base, because it's the robot most students will start from. |

## Milestones

M12 is the flex work already proposed in `docs/research/backlash-slip-flex.md`. The environment milestones follow it, but M13 doesn't depend on M12.

The local app comes first. Students can test the robots and attachments already written in TDL before the builder exists, so live runs (M13 and M14), contact and FLL environments (M15 and M16) and the test runner (M17) come before the builder (M18) and the full catalog (M19). Until M18 you build in the TDL pane or import an LDraw file. The classroom app (M20 and M21) wraps the finished engine.

| # | Milestone | Exit criteria |
|---|---|---|
| M13 | Local app shell: `technik studio`, Starlette server, sessions, mesh cache, three.js scene, TDL pane, vendored web libraries. Fix the Advanced Driving Base | The Advanced Driving Base has 0 overlaps and both wheels and casters touch the floor. It loads in the browser in under 5 s, and a TDL edit re-renders in under 1 s |
| M14 | Live runs: WebSocket streaming, run controls, hub panel, plots, current-block coloring, Python editor | The line follower on the Advanced Driving Base plays live. The time per simulated second is measured and recorded for both driving bases |
| M15 | Contact and sensors: distance cone and force sensor in this work, plus the fixture contact in the simulation requirement, built in the physics session | The dozer on the Advanced Driving Base pushes a crate 300 mm. A pressed force sensor reads between 5 and 10 at 1 N. The three fixture checks pass |
| M16 | FLL environments: environment format, import, mat image straightening, environment editor, launch-area and height checks, named start poses, match runs, scoring | The Competition Ready training field and one BIOGLOW mission model run from an imported environment folder, and a scored run matches a hand count |
| M17 | Test runner: test files, variation, worker processes, report | A 20-run report for one mission, with pass rate and end-position plot, in under 2 minutes |
| M18 | Builder: palette, connector picking, rotate options, undo, live checks, Try button, port assignment | The compact driving base, built from an empty model in the builder, places the same as `driving-base-simple.tdl.yaml` |
| M19 | Catalog: every element in 45678 and 45681 | Every Core Set and Expansion Set build in `examples/spike/` uses only catalog parts, with no `place` statements |
| M20 | Classroom server: `technik classroom`, accounts, storage, worker pool, job queue, sandbox, Docker image | 25 students on one 16-core server build and run the line follower at the same time. A sandboxed Python program can't open a socket or read a file outside its own folder |
| M21 | Teacher view: class roster, per-student robot, program and pass rate, assigned tests | A teacher assigns a test file to a class and sees each student's pass rate |

M19 can run alongside any of M14 to M18, because it's data work on the catalog and touches no app code.

## Architecture

The app stays a Python server with the browser as the view. The solver, the joint graph and MuJoCo are all Python, and porting them to JavaScript would take months and leave two copies to keep in step.

```
browser                                   Python server (one process per session)
  three.js scene      <-- transforms --    session: TDL document, Assembly, Mechanism
  part palette        --- edits ------>    tdl.assemble, tdl.check, solve.mechanism
  Blockly / Python    --- program ---->    spike.hub.VirtualHub + blocks interpreter
  hub panel, plots    <-- trace ------     physics.world.MujocoWorld or KinematicWorld
  test report         <-- results ----     test runner (worker processes)
```

The server moves from `http.server` to Starlette on uvicorn, so it can hold a WebSocket per browser tab. Starlette is already in the environment through the `mcp` package. The session holds the current TDL document, the assembled model, the program and the world.

Meshes go to the browser once. The server writes one `.glb` per LDraw part and color into the cache, using the mesh code in `export/gltf.py`, and serves it at `/mesh/<part>-<color>.glb`. After that, every edit and every simulation frame sends only a transform per part instance, about 16 numbers each. The Advanced Driving Base with an attachment is under 300 instances, so a frame is under 20 KB as float32 and 30 frames per second fit easily on localhost.

Vendor Blockly, three.js and the code editor into `src/technik/data/web/` instead of loading them from unpkg, because school and competition networks often block CDNs or have no internet at all.

## Two apps

The engine and the browser client go in one package, `technik.studio`. The engine holds the session, the builder actions, run streaming and the test runner. Each app is a thin shell around it, so a fix in the engine reaches both apps.

### Local app

`technik studio` starts the server on 127.0.0.1 and opens the browser. It reads and writes TDL files, programs and saved runs in a folder you pick, so your work stays in ordinary files you can put in git or copy to a USB stick. There's one user and no login, and it works offline once the LDraw library is downloaded. The browser draws the scene with WebGL, so the app itself needs no GPU on the laptop. The GPU is needed only for `render`, `instructions` and check sheets, which use pygfx.

### Classroom app

`technik classroom` is a separate entry point with its own Docker image for a Linux server. It adds these parts around the engine:

- Accounts. The teacher creates a class, and students sign in with the class code, their name from the roster and a PIN the teacher hands out. Students don't need email addresses.
- Storage. SQLite holds accounts and run results, and each student has a folder for TDL files and programs. The server backs both up every night.
- Sessions. Each active student gets a worker process from a pool sized to the CPU cores. A student who is idle for 15 minutes gives up the worker, and the session reloads from storage on the next action.
- Job queue. Live runs go first, and 20-run tests wait behind them, with a limit on how many tests one student can queue.
- Sandbox. `run_subprocess` in `spike/runner.py` already runs Python programs in a separate process with a time limit. On a shared server each run also goes through bubblewrap inside the container, with no network, no access to other students' folders, and CPU and memory limits. Block programs run in the interpreter and don't need this.
- Teacher view. The teacher sees each student's latest robot render, program and test pass rate, assigns a field and a test file to the class, and copies one student's robot to show the class.

How many students one server holds depends on the simulation speed that M14 measures.

## Running a program

The server steps the world at the hub's 10 ms tick and sends poses to the browser 30 times per simulated second. The controls are run, pause, single step, stop and a speed setting from 0.25x to as fast as possible. When the simulation can't keep up in real time, it runs ahead and the browser plays the frames back at the chosen speed.

The hub panel shows the light matrix, each port's device and value, the motor angles and speeds, and the program's `print` output. The trace that `VirtualHub` already records drives plots of any port value over time.

While a block program runs, the block that's executing is colored in the Blockly workspace. The interpreter already knows which block each thread is on, so this needs only a message per change. Python programs show their output and their traceback with the line number.

You set the start pose by dragging the robot on the mat, and the pose can snap to a launch area defined in the field file. During a run you can click the force sensor to press it and click the hub buttons.

Each run is saved as a `.glb` and a trace JSON. You can load two runs and show the older one as a transparent copy of the robot, which is how you compare a program change or an attachment change.

The app imports and exports `.llsp3`, so a program moves to the SPIKE App and the real robot without retyping.

## Field

A field is a mat image plus field models. Each field model is a TDL file with a `field:` block that gives its pose on the mat, whether it's fixed or free to move, its mass, and its scoring states. A mission model with a lever or a latch keeps its joints, so the robot can push a lever and the lever turns.

The first field uses the Competition Ready training models that are already transcribed in `examples/spike/competition/`: the crates, the game module, the markers and the line module. They come with the set, so a teacher can build the real ones and compare. FLL season mats and mission models belong to FIRST and LEGO, so season fields stay in the private repository, the same as the instruction transcriptions.

Contact needs three changes in `physics/world.py`:

- Attachments and field models get collision geometry. Use one convex hull per rigid body, with a coarse mesh simplification first. Contact between parts of the same robot stays off, as it is now.
- The distance sensor casts a cone of rays, about 9 rays over the ±35 degree cone from the fact sheet, and returns the nearest hit between 50 and 2000 mm.
- The force sensor's plunger becomes a slide joint with a spring, and the reading comes from the spring's compression, scaled so 10 N reads 100.

Friction between plastic parts and the mat, and between the robot and field models, is unmeasured, the same as backlash. Add those values to `docs/research/backlash-slip-flex.md` with a measurement method, and treat them as ranges in the test runner.

## Testing

A test file names the model, the program, the field, the start pose, the run time and the checks:

```yaml
test: 0.1
model: robot.tdl.yaml
program: m04.llsp3
field: fields/training-camp.yaml
start: {area: launch-left, x: 120, y: 80, heading: 0}
seconds: 30
checks:
  - {score: crates, at_least: 20}
  - {robot_end: {x: 600, y: 300, within_mm: 40}}
  - {no_tip: true}
vary:
  runs: 20
  start: {xy_mm: 5, heading_deg: 2}
  realism: sample
```

With `vary`, the runner repeats the test with a random start error and with backlash, tire grip and mat friction drawn from the ranges in the research document. The report gives the pass rate, the score spread and a plot of where the robot ended on the mat for each run. The default start error of 5 mm and 2 degrees is about what a student gets placing the robot by hand. If the test passes with `--ideal` and fails with variation, the design or the program depends on conditions the real field won't give it.

The same runner works as `technik spike test FILE` for batch use and as a Run 20 times button in the app. Runs go to worker processes, one per CPU core.

## FLL environments

An environment is a folder that holds one FLL Challenge season's robot game: the table, the mat, the mission models, the loose game pieces, the home and launch areas, the season's rules and the scoring. You import it once, and then any robot and attachment you build can run on that field. Past seasons, the current season and future seasons use the same format, so season rules are data in the folder and not code in the app.

The seasons in scope are the SPIKE Prime seasons from RePLAY (2020-21) through BIOGLOW (2026-27) and every season after. The mission model instructions for RePLAY through SUBMERGED are listed in `examples/library/sources/survey-related-sets.yaml`, and the BIOGLOW rulebook and field setup guide are in `refs/fll-bioglow/`.

### What an environment holds

| Item | What it stores | BIOGLOW example |
|---|---|---|
| Table | Inside size of the border walls, wall height and thickness, and where the mat sits | The mat lines up with the bottom wall and is centered between the left and right walls |
| Mat | An image file and its printed size in mm | The season mat, supplied by you |
| Mission models | One TDL file per model, its pose on the mat, and how it's mounted | Fourteen mission models, with M13 to M15 on the interchangeable model dock |
| Mounts | `dual-lock` is held to the mat and comes loose above a set force, `loose` is a free body, and `dock` sits on another model | Most models are held with Dual Lock squares aligned to the mat wireframe |
| Start variations | Positions or orientations the referee can change before a match | The M04 katydid and leaves are placed at random, and the M02 green tubes can face either way |
| Home and launch areas | Outlines in mat coordinates | Home has a left and a right section, and each has its own launch area |
| Rules | The checks the app applies at launch and at the end of a match | 12 in (305 mm) height limit, the robot and anything it will move inside the launch area at launch, a 2.5 minute match, six precision tokens, and the No Equipment Constraint on marked missions |
| Scoring | For each mission, the model states that earn points | Read from the rulebook and written as conditions on joint angles, body poses and areas |

A short version of the file:

```yaml
environment: 0.1
season: BIOGLOW 2026-27
table: {inside_mm: [2438, 1219], wall_height_mm: 64, mat_align: bottom-center}
mat: {image: mat.png, size_mm: [2362, 1143]}
areas:
  home-left: [[0, 0], [380, 0], [380, 330], [0, 330]]
  launch-left: [[20, 0], [360, 0], [360, 300], [20, 300]]
models:
  - {file: models/m03-rock.tdl.yaml, at: [1200, 640, 90], mount: dual-lock}
  - {file: models/m04-katydid.tdl.yaml, at: [900, 420, 0], mount: loose,
     vary: {xy_mm: 60, heading_deg: 180}}
rules:
  match_seconds: 150
  height_limit_mm: 305
  precision_tokens: [10, 15, 25, 35, 50, 50]
missions:
  - id: M03
    name: Flip the Rock
    score:
      - {when: {joint: m03-rock.hinge, above_deg: 150}, points: 20}
```

The table size, wall height, area outlines, model poses and point values in this example are placeholders. The real values come from each season's rulebook, field setup guide and table building instructions when the environment is made.

### Copyright and distribution

The mat artwork, the mission models and the rulebook belong to FIRST and LEGO. An environment folder with transcribed mission models stays private, the same as the instruction transcriptions in this repository. The folder doesn't include the mat image. On import the app asks for one, and you can give it a scan or a photo of your own mat. For a photo, you click the four mat corners and the app straightens the image to the mat's printed size.

### Making an environment

1. Transcribe each mission model into TDL from the season's building instructions, the same way the Advanced Driving Base was done. Each bag in the survey is one or more models.
2. Open the environment editor, load the mat image, and place each model on its wireframe. You click two points on the model's footprint and the matching two points on the mat, and the app computes the pose.
3. Draw the home and launch areas over the printed lines on the mat.
4. Enter the rules and the start variations from the rulebook and the field setup guide.
5. Write each mission's scoring conditions, then check them by setting each model by hand to a scoring state and reading the score the app gives.

### Placing the robot

You pick a launch area and drag the robot into it. The app draws the launch area outline and a 305 mm tall box over it, and colors any part of the robot or attachment red if it crosses either one. The robot can snap flat against a wall, because teams square the robot against the wall or against a jig at the table. A jig is a passive model you place in home like any other equipment. You can save a start pose under a name, such as "Run 2, left launch area", and reuse it in tests.

### Simulating a match

A run is one launch that ends when the robot is back in home. A match is a list of runs in 150 seconds. Between runs the app shows home, and you change the attachment and set the next start pose. You enter how long that change takes at the table, and the app adds it to the match clock. The field state carries over from one run to the next, so a model moved in run 1 stays moved in run 2. If a run ends with the robot outside home, the app counts it as an interruption and removes a precision token. At the end of the match the app scores every mission and lists which conditions passed and which failed. Tests on a match sample the start variations, so a katydid that the referee places somewhere else doesn't break a run that only works from one spot.

### Simulation requirement for fixture contact

The contact and movement between the robot and the mission models is a physics change that belongs to the session that built the MuJoCo world in `physics/world.py`. The environment work needs these behaviors from it:

1. Collision geometry for attachments, every mission model body, loose game pieces and the border walls. Contact between parts of one rigid body stays off.
2. Mission model joints that move the way the real models do. That covers hinges, sliders, levers that latch at a detent, and parts that fall back under gravity. Mission models that use rubber bands need a spring in place of the band, because rubber bands are out of scope in `PLAN.md`.
3. A Dual Lock mount that holds a model to the mat and lets go above a set force and torque, so a robot that rams a model can pull it loose the way it does on a real table.
4. Loose game pieces with mass from their parts, which an attachment can push, lift and carry, and which can rest in a basket.
5. Friction between plastic and the mat and between plastic parts, stored as ranges, so the test runner can sample them.
6. A readout of the state the scoring needs: each joint angle, each body pose, whether a body is inside an area, and whether a model is touching the robot or its equipment, which the No Equipment Constraint needs.
7. A reset that puts the field back to its start state with a chosen start variation, and the same result for the same random seed.
8. Speed: a full field with about 20 mission models and a robot with an attachment runs a 150 second match in no more than 150 seconds on this machine, or the app has to play it back after running ahead.

The checks for that work are a hinged model that turns when the robot pushes it, a Dual Lock model that stays put under a 5 N push and comes loose above its set force, and a loose piece that the robot carries in an attachment and drops inside an area.

## Builder

Every action in the builder writes one TDL statement, so the TDL file is the save format and the builder never holds state that TDL can't express. The text pane shows the TDL as you build, and an edit to the text re-places the model. Undo removes the last statement, and redo puts it back.

1. Pick a part from the palette. Parts are grouped by kind (beams, axles, pins, gears, SPIKE electronics) and show their check-sheet image.
2. The part follows the cursor with its connectors drawn as small arrows, the same as the check sheets.
3. Click one of its connectors, then click a free connector on the model. The server tries the `connect` statement and returns either the new placement or the diagnostic with its suggested fix.
4. Where the connection has more than one valid result, the rotate and flip buttons cycle through the `angle`, `side` and `spin` options that TDL already has.

After each edit the server runs `validate` and the overlap check, colors overlapping parts red with the selection coloring from `render`, and updates a `describe` panel with the degrees of freedom, gear ratios, gear play and overhanging gears. A Try button drives each motor through the kinematic simulation, so you see an arm lift before you write any program.

You assign a port by clicking a motor or sensor and choosing a letter from A to F, and the builder writes the port into the TDL `hub:` block.

Subassemblies come in through TDL imports. A student can start from the corrected Advanced Driving Base and add an attachment from `examples/fll/bioglow/`, with the attachment's own file kept separate, the same way those files are organized now.

The catalog needs every element from the 45678 and 45681 inventories. Take the element lists from the set inventories, check which ones are missing from `catalog.yaml`, add LDraw parts with their LDCad connectors, and use the M11 generator for any part LDraw doesn't have.

## Risks

| Risk | Effect | What to do |
|---|---|---|
| MuJoCo with attachment and field colliders runs slower than real time | Live runs stutter, and 20-run tests take too long | Measure in M14 before adding colliders. Use convex hulls on simplified meshes, and fall back to run-ahead playback |
| Connector picking in 3D is fiddly on small parts | Students give up on the builder | Show connector arrows only near the cursor, snap to the nearest free connector, and keep the TDL pane as a second way in |
| Contact friction values are guesses | Pushing and lifting missions score differently from the real field | Store them as ranges, test across the range, and measure on real parts with the method in the research document |
| Student Python programs on a shared server | A program reads other students' work or attacks the server | Run each Python program in bubblewrap with no network and its own folder only. Test the sandbox in M20 with programs written to break out |
| Server capacity | A class of 25 waits for runs | Size the worker pool from the M14 measurement, and queue 20-run tests behind live runs |
| Field and mission copyright | Season fields can't be published | Keep season fields private. Ship only the Competition Ready fields and fields you design |
