# robotbench

A Python library for LEGO Technic and SPIKE Prime models. You describe a model in TDL, a YAML format that names parts and says which connector joins which, and the library places every part, checks the mechanism, renders it, animates it, and runs SPIKE programs on it in simulation. TDL is designed so that LLMs can write it too. See [PLAN.md](PLAN.md) for the design and [docs/tdl.md](docs/tdl.md) for the language reference.

LEGO is a trademark of the LEGO Group, which does not sponsor or endorse this project.

## Setup

You need [uv](https://docs.astral.sh/uv/) and a GPU with Vulkan, DirectX 12 or Metal drivers. The project uses Python 3.13, which uv installs for you.

```
uv sync
uv run robotbench ldraw fetch
```

`uv sync` also installs the Blender, MCP and MuJoCo packages, which are optional for users of the library but installed by default for development. `ldraw fetch` downloads the LDraw parts library (`complete.zip`, about 147 MB) and the LDCad shadow library, which holds connection data, into your cache folder. On Windows the cache is `%LOCALAPPDATA%\robotbench\Cache`. Set `ROBOTBENCH_CACHE` to put it somewhere else, or `LDRAW_DIR` to use an LDraw library you've already unpacked.

## Writing a model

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

`validate` lists problems with a code, the line and a suggested fix. `describe` reports the rigid bodies, the degrees of freedom, every gear mesh with its ratio, and how fast each part turns at full motor speed. It also reports what makes a design fragile: the play in each gear train, the force pushing gears apart at motor stall, and gears that sit past the last support of their axle.

`robotbench catalog list` shows the 160 catalog parts, `robotbench catalog show beam-15` lists a part's connectors, and `robotbench catalog sheets` draws a check sheet for every part with its connectors as labeled arrows.

## Commands

| Command | What it does |
|---|---|
| `robotbench validate MODEL` | Check a TDL file. `--json` prints machine-readable diagnostics. |
| `robotbench describe MODEL` | Plain-text account of the mechanism. |
| `robotbench render MODEL` | PNG with the built-in renderer. `--view sheet` gives four views, `--highlight` colors chosen parts, `--engine blender` renders with Cycles. |
| `robotbench instructions MODEL` | Build-step pages and a parts list as a PDF. |
| `robotbench animate MODEL` | Simulate the motors and write an animated `.glb` and a viewer page. |
| `robotbench export MODEL -o model.mpd` | LDraw file that opens in Studio, LeoCAD or LDCad. |
| `robotbench import model.mpd -o model.tdl.yaml` | Convert an LDraw model to TDL. |
| `robotbench spike run PROGRAM --model MODEL` | Run a SPIKE 3 Python program, a word-block `.llsp3` file or the text form of word blocks on a virtual hub. |
| `robotbench spike serve --model MODEL` | Block editor in the browser at http://127.0.0.1:8770. |
| `robotbench generate beam 15` | Generate a part with its connectors and add it to the catalog. |
| `robotbench prompt`, `robotbench schema`, `robotbench mcp` | Prompt pack, JSON Schema and MCP server for LLMs. |
| `robotbench eval score DIR` | Score LLM answers against the eval tasks. |

## Simulation

Kinematic simulation (`animate`, and `spike run` without `--physics`) moves the mechanism exactly as the motors command and runs in real time for large models.

With `spike run --physics`, MuJoCo simulates the forces. Each SPIKE motor follows its 100 Hz position and speed controller, limited by the torque-speed line from the LEGO fact sheets. Gear meshes have backlash, tires have finite grip, and the color sensors read a floor mat image:

```
uv run robotbench spike run examples/programs/line-follow.py --model examples/spike/driving-base-simple.tdl.yaml --physics --mat examples/mats/line-oval.png -o run.glb
```

Add `--ideal` to turn backlash off and give the tires full grip, so you can compare a design against its ideal behavior. The backlash and friction values are estimates, since nobody has published measurements for LEGO parts. See [docs/research/backlash-slip-flex.md](docs/research/backlash-slip-flex.md) for the numbers and how to measure them.

The line follower in `examples/programs` follows the oval with the compact driving base at 250 deg/s with a gain of 1.2. The Advanced Driving Base, whose color sensor sits much farther ahead of its wheels, loses the line at those settings and needs 150 deg/s with a gain of 3.

## Examples

- `examples/spike/advanced-driving-base/`: the LEGO SPIKE Prime Advanced Driving Base, transcribed from the five LEGO Education instruction books. Each part book is its own file, and `robot.tdl.yaml` imports and assembles them (234 parts).
- `examples/spike/driving-base-simple.tdl.yaml`: a compact two-motor base with a color sensor.
- `examples/mechanisms/`: gear trains, a worm drive, bevel gears, a four-bar linkage, a crank and slider, and motor modules, each with its `describe` output.
- `examples/programs/`: SPIKE 3 Python programs and word-block programs in text form.

## Tests

```
uv run pytest
```

Tests that need the LDraw library skip when it isn't in the cache, and render tests skip when there's no GPU. Golden images live in `tests/data/golden`. If a renderer change alters them on purpose, run the tests with `ROBOTBENCH_UPDATE_GOLDEN=1`, check the new images by eye, and commit them.

## License

The code is under the Apache License 2.0. See [NOTICE](NOTICE) for the LDraw library, LDCad shadow library, test model and fll-practice attributions.
