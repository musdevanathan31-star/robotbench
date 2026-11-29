# Robot Bench

Robot Bench lets you build a LEGO SPIKE Prime robot on the computer and test it before you try it on a real table. You can drive it around an FLL field, where the mission models move and get scored the same way they do at a tournament, and you can draw a path on the mat so the app writes the program for you.

The project is also a Python library called `robotbench`. You describe a LEGO model in a text format called TDL, and the library places every part, checks how the model moves, draws pictures of it, animates it and runs SPIKE programs on it. TDL is a kind of YAML, which is a plain-text format for lists and settings, and it names each part and says which hole or axle joins which. It's simple enough that an AI model like Claude can write it too. [PLAN.md](PLAN.md) explains the design, and [docs/tdl.md](docs/tdl.md) is the full guide to the language.

LEGO is a trademark of the LEGO Group, which doesn't sponsor or endorse this project.

## The app

Start the app with this command, and it opens in your web browser:

```
uv run robotbench studio
```

It runs on your own computer at http://127.0.0.1:8780. Add `--port` to pick a different port, or `--no-browser` if you'd rather open the page yourself.

When you make a new project, you pick a starting robot and a season field. The pictures below come from a project with the Advanced Driving Base on the BIOGLOW 2026-27 field.

### Running a program on the field

![A run on the BIOGLOW field with the score and what went wrong](docs/images/run-on-the-field.png)

The Program tab has the word blocks on the left and the field on the right. When you press Run, the robot drives through the field and pushes the mission models around, and the app scores the run with the season's rules. The box in the corner tells you what went wrong. In this run the robot hit the M01 Drone Survey model, both wheels slipped, and the robot ended 24 cm from where the program meant it to go. The blue line is where the robot really drove, and the orange line is where it would have driven with nothing in the way.

### Drawing a route

![Draw a route with three points and the program the app wrote](docs/images/draw-a-route.png)

Click "Draw a route" and click on the mat where the robot should go. You can steer by the middle of the robot, the front of the robot or any spot you pick, so if an attachment has to reach a mission model, you click where the attachment should end up. "Make the program" writes the word blocks for you, with gyro turns and straight drives. Each point gets a label that says how far the program will miss it, and in this route the misses are 4 mm, 1 mm and 5 mm.

### Building the robot

![The Advanced Driving Base in the Build tab](docs/images/build-robot.png)

The Build tab shows the robot in 3D. You can add parts from the list on the left, and the Checks panel warns you about parts that overlap and parts the app can't fit into place.

![The lift arm on the robot, with the robot shown see-through](docs/images/build-lift-arm.png)

Attachments are separate files that sit on the robot. This is the lift arm from LEGO's Competition Ready building instructions, shown on the see-through robot so you can check where it mounts.

## Setup

You need [uv](https://docs.astral.sh/uv/), which is a tool that installs Python and the packages a project needs. You also need a graphics card with Vulkan, DirectX 12 or Metal drivers. The project uses Python 3.13, and uv installs it for you.

```
uv sync
uv run robotbench ldraw fetch
```

`uv sync` also installs the Blender, MCP and MuJoCo packages. People who only use the library don't need them, but they're installed by default for development. `ldraw fetch` downloads two things into your cache folder. The first is the LDraw parts library (`complete.zip`, about 147 MB), which has the shape of every LEGO part. The second is the LDCad shadow library, which says where each part's holes, pins and axles are. On Windows the cache folder is `%LOCALAPPDATA%\robotbench\Cache`. Set `ROBOTBENCH_CACHE` to put it somewhere else, or set `LDRAW_DIR` to use an LDraw library you've already unpacked.

## Writing a model

This model is two beams held together by two axles, with a small gear on one axle and a big gear on the other:

```yaml
tdl: 0.1
name: Gear pair
parts:
  frame_a: {part: beam-9, color: black}
  frame_b: {part: beam-9, color: black}
  in_axle: {part: axle-5}
  out_axle: {part: axle-5}
  small: {part: gear-8}
  big: {part: gear-24}
connect:
  - {insert: in_axle, into: [frame_a.hole[3], frame_b.hole[3]], at: [1, 4]}
  - {insert: out_axle, into: [frame_a.hole[5], frame_b.hole[5]], at: [1, 4]}
  - {mount: small, on: in_axle, at: 2}
  - {mount: big, on: out_axle, at: 2}
```

```
uv run robotbench validate gears.tdl.yaml
uv run robotbench describe gears.tdl.yaml
uv run robotbench render gears.tdl.yaml --view sheet -o gears.png
```

`validate` lists each problem with a code, the line it's on and a way to fix it. `describe` tells you which parts move together as one piece, how many ways the model can move, every pair of gears that mesh with their gear ratio, and how fast each part turns when the motor runs at full speed. It also tells you where a design might fail. It reports the wiggle in each gear train, the force that pushes gears apart when the motor stalls, and any gear that sits past the last support on its axle.

`robotbench catalog list` shows the 160 parts in the catalog. `robotbench catalog show beam-15` lists the holes and pins on one part, and `robotbench catalog sheets` draws a check sheet for every part with each hole and pin marked by a labeled arrow.

## Commands

| Command | What it does |
|---|---|
| `robotbench studio` | Start the app in the browser. |
| `robotbench validate MODEL` | Check a TDL file. `--json` prints the problems in a form other programs can read. |
| `robotbench describe MODEL` | Describe how the mechanism moves, in plain text. |
| `robotbench render MODEL` | Draw a PNG picture with the built-in renderer. `--view sheet` gives four views, `--highlight` colors the parts you pick, and `--engine blender` renders with Blender's Cycles renderer. |
| `robotbench instructions MODEL` | Make building-step pages and a parts list as a PDF. |
| `robotbench animate MODEL` | Run the motors and write an animated `.glb` file and a page to watch it. |
| `robotbench export MODEL -o model.mpd` | Write an LDraw file that opens in Studio, LeoCAD or LDCad. |
| `robotbench import model.mpd -o model.tdl.yaml` | Turn an LDraw model into TDL. |
| `robotbench spike run PROGRAM --model MODEL` | Run a SPIKE 3 Python program, a word-block `.llsp3` file or word blocks written as text on a virtual hub. |
| `robotbench spike serve --model MODEL` | Open a block editor in the browser at http://127.0.0.1:8770. |
| `robotbench generate beam 15` | Make a new part with its holes and pins and add it to the catalog. |
| `robotbench prompt`, `robotbench schema`, `robotbench mcp` | Give an AI model the instructions, the JSON Schema and an MCP server so it can write TDL. |
| `robotbench eval score DIR` | Score AI answers against the test tasks. |

## Simulation

The simple kind of simulation is what `animate` does, and what `spike run` does without `--physics`. It moves every part exactly the way the motors tell it to, and it runs in real time even for big models.

With `spike run --physics`, a physics engine called MuJoCo works out the forces too. Each SPIKE motor follows its own speed and position control 100 times a second, and it can't push harder than the torque and speed limits on LEGO's motor fact sheets. Gears have a little play between their teeth, tires can slip, and the color sensors read a picture of the mat:

```
uv run robotbench spike run examples/programs/line-follow.py --model examples/spike/driving-base-simple.tdl.yaml --physics --mat examples/mats/line-oval.png -o run.glb
```

Add `--ideal` to take out the play in the gears and give the tires full grip, so you can compare your design with how it would act if every part were perfect. The numbers for gear play and friction are estimates, because nobody has published measurements for LEGO parts. [docs/research/backlash-slip-flex.md](docs/research/backlash-slip-flex.md) has the numbers and explains how to measure them.

The line follower in `examples/programs` follows the oval with the compact driving base at 250 degrees per second and a gain of 1.2. The Advanced Driving Base's color sensor sits much farther in front of its wheels, so it loses the line at those settings and needs 150 degrees per second and a gain of 3.

## Examples

| Folder or file | What's in it |
|---|---|
| `examples/spike/advanced-driving-base/` | The LEGO SPIKE Prime Advanced Driving Base, copied from LEGO Education's five instruction books. Each book is its own file, and `robot.tdl.yaml` puts them together into the whole robot, which has 234 parts. |
| `examples/spike/driving-base-simple.tdl.yaml` | A small robot with two motors and a color sensor. |
| `examples/mechanisms/` | Gear trains, a worm drive, bevel gears, a four-bar linkage, a crank and slider, and motor modules, each with the output of `describe`. |
| `examples/programs/` | SPIKE 3 Python programs and word-block programs written as text. |
| `examples/environments/` | The FLL fields for BIOGLOW and three past seasons, plus a training camp field, with the mission models, the rules and the scoring. |

## Tests

```
uv run pytest
```

Tests that need the LDraw library are skipped when it isn't in the cache, and tests that draw pictures are skipped when there's no graphics card. The saved pictures that the drawing tests compare against are in `tests/data/golden`. If you change the renderer on purpose and those pictures change, run the tests with `ROBOTBENCH_UPDATE_GOLDEN=1`, look at the new pictures yourself, and commit them.

## License

The code is under the Apache License 2.0. [NOTICE](NOTICE) lists the credits for the LDraw library, the LDCad shadow library, the test model and fll-practice.
