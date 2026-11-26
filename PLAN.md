# Technic and SPIKE Prime assembly library: plan

Working name: `robotbench` (Python package), with assembly files in a format called TDL (Technic Description Language). Both names are placeholders. Don't put "LEGO" in a published package name, because LEGO is a registered trademark and the LEGO Fair Play policy asks third parties not to use it in product names.

This plan covers five things you asked for:

1. A Python library that renders Technic and SPIKE Prime assemblies.
2. 3D models for parts, generated only where existing models are missing.
3. A text format that other LLMs can write to describe an assembly.
4. Animation of the mechanisms (a later phase, but the data model has to support it from day one).
5. Control of those mechanisms from SPIKE Prime word-block programs (also a later phase).

Facts in this plan were checked against the sources listed at the end on November 23, 2026.

## Status on November 24, 2026

All milestones from M0 to M11 are built and tested, and the table below gives the result for each one. Three exit criteria couldn't be checked as written. For M3, LeoCAD isn't installed here, so each exported `.mpd` was rendered with the library's own LDraw renderer and compared pixel by pixel with the TDL render instead. For M6, no API key was available for `robotbench eval run`, so the baseline in `evals/baseline.md` was run with Claude Sonnet 5.5 through Claude Code agents. For M9, a `.llsp3` file saved from the SPIKE App reads, converts both ways and runs, but there's no physical robot here for the 5-degree comparison with real motor angles.

| Milestone | Result |
|---|---|
| M2 | The catalog has 153 parts, with connectors from the LDCad shadow library, hand-written overrides and the gear table, a check sheet for every part, and SPIKE motors split into a housing and a turning output. |
| M3 | All five books of the LEGO Education Advanced Driving Base instructions are transcribed into TDL, and every connection places without error (234 parts in the assembled robot). The rebuild in commit 5ed073e left the assembled robot and each book file with 0 overlaps, and both wheels and both ball casters within 0.1 mm of the floor plane, and `tests/test_adb.py` checks this. `.mpd` export round-trips to the same placement. |
| M4 | The four-bar closes with 1 degree of freedom, the reduction example gives 15:1 as calculated by hand, and every diagnostic code has its own test. |
| M5 | The library writes build-step PDFs, four-view sheets and selection-colored renders, and renders Blender Cycles stills on the GPU. |
| M6 | The LLM toolkit has the part reference, a prompt pack with 10 worked examples, a JSON Schema, an MCP server, 40 eval tasks with a baseline of 35 passed, and LDraw import. |
| M7 | The reduction's output turns at 1/15 of the input speed, the four-bar runs through full turns, and the glTF animation plays in the three.js viewer. |
| M8 | `motor.run_for_degrees(port.A, 360, 500)` turns the output of the 15:1 train by 24.0 degrees on the virtual hub. |
| M9 | The `.llsp3` reader and writer, the text form of word blocks, the interpreter and the Blockly editor all work and are tested. |
| M10 | MuJoCo simulates motor torque limits, gear backlash, tire friction and a floor mat, and both the compact driving base and the Advanced Driving Base follow a line with their color sensors. |
| M11 | A generated 15-hole beam has the same connectors as LDraw `32278`, and generated or imported parts join the catalog. |

Backlash, tire slip and member flex are in the simulation so that students can design robots that keep working despite them. Gear backlash and tire friction are part of M10, and `describe` reports the play in each gear train, the force pushing gears apart at motor stall, and gears that sit on overhanging axles. Beam and axle flex, gear separation under load and tooth skipping are proposed as M12 in `docs/research/backlash-slip-flex.md`, together with a plan for measuring them, because none of those values has been measured for LEGO parts.

## Decisions

These are the choices the rest of the plan depends on. Each one is explained in its own section.

| Area | Decision |
|---|---|
| Part meshes | LDraw official library (CC BY 4.0). Every SPIKE Prime electronic element is already in it. |
| Connection data | LDCad shadow library (CC BY-SA 4.0), parsed by our own code, plus a primitive scanner and hand-written overrides |
| Gear data | Our own table, since no existing source has tooth counts and pitch radii in machine-readable form |
| Missing parts | Parametric generator built on `trimesh` and `manifold3d`, producing LDraw `.dat` files and connector data together |
| Internal units | LDraw units (LDU, 1 LDU = 0.4 mm, 20 LDU = 1 stud) and LDraw axes (-Y up), converted at export time |
| Assembly format | YAML that names parts and connects named connectors. No coordinates except for the first part. |
| Placement | A constraint solver places parts from connections, then closes kinematic loops numerically |
| Built-in renderer | `pygfx` on `wgpu`, offscreen, for previews, multi-view sheets and tests |
| High-quality renderer | Blender through `bpy` 5.x (pip-installable, Python 3.13) or a Blender subprocess |
| Interchange | Export LDraw `.mpd` (opens in Studio, LeoCAD, LDCad), glTF 2.0 `.glb` with animation, MuJoCo MJCF |
| Kinematics | Joint graph with gear couplings, solved per frame with SciPy |
| Dynamics | MuJoCo, for driving bases, contact and sensors (later phase) |
| Programs | Read `.llsp3` files from the SPIKE App 3, plus a plain-text form of word blocks, run by a virtual hub |
| Python version | 3.13 (matches `bpy` 5.x wheels, which are cp313 only from 5.1 on) |
| Code license | Apache-2.0 for code. The derived connector database ships as a separate data package under CC BY-SA 4.0. |

## Prior art and what to reuse

Several projects overlap with parts of this plan. None of them covers the whole thing, and two of them can't be reused as code.

[yoff/LegoTechnicSimulation](https://github.com/yoff/LegoTechnicSimulation) is the closest match. It parses `.ldr` files, finds connection points by scanning for hole and stud primitives, groups parts into rigid units, detects revolute joints and gear meshes with ratios, and writes a Blender script or MuJoCo MJCF. It has no license file, which means you can read it for ideas but can't copy its code. Its gear rule (pitch radius = 1.25 LDU per tooth) matches the Technic gear spacing, and this plan uses the same rule.

[SimStudio](https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator) is an MIT-licensed browser simulator in TypeScript with Rapier physics. It has connection maps, colliders, gears and motors. Its connection maps are worth comparing against ours during testing, and the MIT license allows reuse with attribution, but check where its data came from before importing any of it.

[anteloc/ldraw-mecha](https://github.com/anteloc/ldraw-mecha) (AGPL-3.0) uses an AI agent to infer mechanisms from an `.mpd` file. It works in the opposite direction from this plan, which has the LLM write the connections and lets software compute the geometry.

For SPIKE programs, [mrubens/fll-practice](https://github.com/mrubens/fll-practice) (MIT) has a word-block editor, `.llsp3` import and export, and an opcode table in `spec.js`. [astrospark/flippertools](https://github.com/astrospark/flippertools) (GPL-3.0) documents the opcodes and their input names in `strings.json`. Read the GPL project for reference only and take code only from MIT sources.

[CMU's Virtual SPIKE Prime](https://www.cmu.edu/roboticsacademy/roboticscurriculum/virtual_curriculum/spike-virtual.html) is the only established SPIKE simulator, and it's paid and closed. LEGO doesn't publish one.

None of these projects has an assembly format meant for LLMs to write, places parts from connections alone, or takes a text description through to renders, animation and a running block program in one Python library.

## Architecture

```
src/robotbench/
  ldraw/        LDraw parser, library resolver, mesh flattening, colors, MPD export
  parts/        part catalog, connector model, LDCad SNAP parser, primitive scanner, overrides
  generate/     parametric part generator (beams, axles, pins, gears, custom)
  tdl/          TDL schema, parser, macros, subassemblies, diagnostics
  solve/        placement solver, rigid-body grouping, loop closure, collision checks
  mech/         joint graph, gear couplings, DOF analysis, kinematic simulation
  render/       pygfx renderer, Blender backend, multi-view sheets, build steps, BOM
  export/       glTF, LDraw MPD, MJCF, STL
  spike/        hub and device models, virtual hub runtime, word-block interpreter, llsp3 I/O
  physics/      MuJoCo bridge (later)
  llm/          catalog generator, prompt pack, MCP server, eval harness
  cli.py        robotbench validate | describe | render | export | simulate | catalog
data/
  catalog/      curated part list with friendly names (our data, Apache-2.0)
  connectors/   derived connector database (CC BY-SA 4.0, separate package)
  gears.yaml    gear table
examples/       reference assemblies with expected describe output
tests/
```

Data moves through the library in one direction:

```
TDL file -> parse -> resolve parts (catalog -> LDraw/generated mesh + connectors)
         -> place (connections -> transforms) -> group bodies -> joint graph
         -> check (collisions, gear meshes, unplaced parts, loops)
         -> render / export / describe
         -> (later) simulate: inputs from motors -> joint values per frame -> animation
         -> (later) virtual hub runs a block program and drives the motors
```

The model keeps joints and rigid bodies from the first milestone on, even though animation comes later. If the static renderer threw that information away, animation would need a second version of the format.

## Part geometry

### LDraw library

Use the official LDraw library as the mesh source. The library has about 16,500 shapes, and `complete.zip` is 147 MB. Parts carry CC BY 4.0 (older ones CC BY 2.0 and 4.0), so you can redistribute meshes derived from them with attribution. Download it on first use into a user cache directory instead of shipping it in the package. Also support the unofficial library (`ldrawunf.zip`, 91 MB, rebuilt daily) as an opt-in second search path, because new parts appear there first.

The parser has to handle:

- line types 0 to 5, `0 FILE` and `0 NOFILE` blocks in `.mpd` files, and the search paths `parts/`, `parts/s/`, `p/`, `p/48/` and `p/8/`
- color codes 16 (inherit the parent's color) and 24 (edge color), read from `LDConfig.ldr`
- BFC winding statements (`CERTIFY CCW`, `CW`, `INVERTNEXT`) so faces point the right way
- type 2 edge lines and type 5 conditional lines, which the renderer draws as outlines in the style of LEGO instructions
- `!TEXMAP` and `!DATA` for printed parts such as the hub's face patterns, deferred to after the first release

Flattening a part means resolving every subfile into one triangle list with per-triangle color slots. Cache the result per part as a compressed `.npz` file. Keep color 16 as a slot instead of baking in a color, so one cached mesh works for every color of that part and the renderer can draw repeated parts as instances. Smooth normals by an angle threshold (about 30 degrees), and keep edges hard where LDraw has a type 2 line.

### Units and axes

Keep everything inside the library in LDU with LDraw's axes (-Y up, right-handed). Technic geometry is exact in these units:

| Quantity | LDU | mm |
|---|---|---|
| Stud pitch and Technic hole pitch | 20 | 8 |
| Plate height | 8 | 3.2 |
| Brick height | 24 | 9.6 |
| Thick liftarm thickness | 20 | 8 |
| Thin liftarm thickness | 10 | 4 |
| Hole center above the bottom of a Technic brick | 14 | 5.6 |

Store transforms as 4x4 float64 matrices, and snap rotation parts to exact values (0, ±1, cos and sin of standard angles) after composing grid-aligned connections, so a 40-part chain doesn't build up rounding error. Convert to meters and Y-up or Z-up only in exporters: glTF is Y-up meters, MuJoCo is Z-up meters.

### Local frames of common parts

These come from reading the raw `.dat` files, and the connector names in the catalog follow them.

- `32278` (Technic beam 15, thick liftarm): origin at the center hole, length along Z, holes at z = -140 to +140 in 20 LDU steps, hole axes along Y. Width is 18 LDU, not 20.
- `3705` (axle 4): axis along X, ends at x = ±40.
- `2780` (pin with friction): axis along X, two mirrored halves meeting at the origin.
- `3713` (bush): axis along Z.
- `3648b` (24-tooth gear): teeth in the XY plane, axis along Z.
- `3700` (Technic brick 1 x 2 with hole): hole axis along Z, hole center at y = 10.

The axes differ from part to part, and that's why TDL never asks the author for a rotation: the connector frames carry the orientation.

### SPIKE Prime elements

Every SPIKE Prime electronic element is in the official LDraw library.

| Element | Set no. | LDraw file | BrickLink |
|---|---|---|---|
| Hub | 45601 | `45601c01.dat` (with battery), patterns `45601p01`, `45601p02` | 53444c01 |
| Large angular motor | 45602 | `54675c01.dat` (gray-back version `69730.dat`) | 54675c01 |
| Medium angular motor | 45603 | `54696p01c01.dat` | 54696c01 |
| Distance sensor | 45604 | `37316c01.dat` | 37316c01 |
| Color sensor | 45605 | `37308c01.dat` | 37308c01 |
| Force sensor | 45606 | `37312c01.dat` | 37312c01 |
| Small angular motor (SPIKE Essential) | 45607 | `68488c01.dat` | 68488c01 |
| Light matrix (Essential) | 45608 | `47592c01.dat` | 47592c01 |
| Small hub (Essential) | 45609 | `67351c01.dat` | 67351c01 |

The motors need special handling, because each one is two rigid bodies, the housing and the rotating output hub. In `54675.dat`, `54696p01.dat` and `68488.dat` the output sits at (0, -50, 0) with its axis along -Y. Split the `c01` composite into a housing mesh and an output mesh at load time, using the subfile that draws the output, so the output can turn during animation. The hole positions on the housings aren't documented anywhere, so read them from the subparts with the primitive scanner and check each one by eye on a connector sheet (see below).

The `c01` files include a coiled cable, which the renderer hides by default until cable routing between ports is added in a later phase.

### Generating missing parts

LDraw covers almost every Technic part, so you need the generator only when a part is missing from both the official and unofficial libraries, when someone wants a custom or third-party part such as a 3D-printed adapter, or when tests need simple parts with exact, known connectors.

Build the generator on `trimesh` for mesh handling and `manifold3d` for boolean operations, which gives watertight results without OpenCASCADE. Each generator is a function of a few parameters that returns both a mesh and its connectors, so a generated part never lacks connection data:

- `beam(length, thickness=thick|thin, holes=round|axle pattern)`, covering straight liftarms and Technic bricks
- `axle(length, stop=None|end|middle)`
- `pin(kind=friction|frictionless|axle-pin|long|3L)`
- `gear(teeth, kind=spur|double-bevel|single-bevel|worm|rack, hub=axle|round)`, with involute teeth at module 1 mm (pitch radius 1.25 LDU per tooth)
- `box_part(size, holes=[...])` for quick stand-ins for hardware such as a motor with only its hole pattern correct

Write generated parts out as LDraw `.dat` files with a `0 !LDRAW_ORG Unofficial_Part` header and a license line, so they work in Studio and LeoCAD too. For imported STL or STEP files, require a sidecar YAML with the connectors, and refuse the part until it has one.

Mark generated stand-ins as approximate in the BOM and the `describe` output. A stand-in with the right hole pattern is enough for mechanism work even if it looks plain.

## Connectors

A connector is a named point on a part where another part can attach. Each connector has:

- a type, such as `pin_hole`, `axle_hole`, `pin`, `axle`, `stud`, `antistud`, `ball`, `socket`, `gear_teeth`, `rack_teeth` or `worm`
- a gender (male or female)
- a frame: origin, axis direction and a reference direction perpendicular to the axis
- a length along the axis, and for female round holes, whether a part may slide through
- for cross-shaped connectors, the rotational symmetry (90 degrees for a Technic axle)
- a stable name, such as `hole[7]`, `axle_hole`, `end_a`, `output` or `teeth`

### Where connector data comes from

The pipeline tries three sources in order:

1. The LDCad shadow library. Its `SNAP_CYL` metas describe round and axle holes and pins with section lists (`R 8 2 R 6 16 R 8 2` is the beam hole: a round section of radius 8 and length 2, then radius 6 and length 16, then radius 8 and length 2). `SNAP_INCL` pulls connectors in from primitives, and most Technic parts get theirs that way from `beamhole.dat`, `axlehole.dat`, `connhole.dat` and similar files. `SNAP_GEN` and `SNAP_CLP` cover clips and odd parts. No Python parser exists, so you write one (about 400 lines). A spot check of 60 common Technic parts found 43 with their own shadow file. The rest, including `3713` bush, `3647` 8-tooth gear, `94925` 16-tooth gear and `32270` 12-tooth double bevel, rely on primitive inheritance or have nothing.
2. A primitive scanner. Walk the flattened subfile tree and emit a connector wherever a known primitive appears (`beamhole`, `peghole`, `axlehole`, `axle`, `connect`, `confric`, `stud`), using the placement matrix of that subfile. This is the method yoff/LegoTechnicSimulation uses, and it fills most gaps the shadow library leaves.
3. Hand-written overrides in `data/connectors/overrides/<part>.yaml`, for parts where both automatic sources are wrong or incomplete: SPIKE motor housings, gear tooth data, turntables, the differential, ball joints, linear actuators.

The LDCad data is CC BY-SA 4.0. The connector database built from it counts as a derived work, so publish it as its own package (`robotbench-connectors`) under CC BY-SA 4.0 with attribution to Roland Melkert, and keep the code under Apache-2.0. BrickLink Studio's `.conn` files are binary, undocumented and carry no license that allows redistribution, so don't use them.

### Naming connectors

LLMs need names they can predict from the part's shape without seeing a picture. Derive names from geometry with fixed rules, then let overrides rename where the rules give poor names.

- Straight beams and liftarms: `hole[1]` to `hole[n]`, counted from end A. End A is the end at the part's negative long axis.
- Bent liftarms: `hole[1..n]` along the arm, plus aliases `bend`, `end_a` and `end_b`.
- Frames and plates with a hole grid: `hole[row,col]`, with row 1 at end A.
- Axles: one continuous male connector with stations measured in studs from end A (`at: 0` is the tip at end A, `at: 3` is three studs in). Aliases `end_a` and `end_b`.
- Pins: `a` and `b` for the two halves of a 2-stud pin, plus `a`, `b`, `c` for 3-stud pins. Axle-pins get `pin` and `axle`.
- Gears and wheels: `center` (the hub hole) and `teeth` or `tire`.
- Connectors such as `32184` (axle and pin connector, perpendicular): named per hole by direction, for example `axle_x`, `pin_y[1]`, `pin_y[2]`. These need overrides.
- SPIKE devices: `output` for the motor's turning hub, `housing_hole[...]` for the frame holes, and `port` for the cable.

Each female round hole also has a positive side, the side its axis points toward. TDL uses that to say which side of a beam another part sits on.

### Connector check sheets

For every part in the curated catalog, render a sheet with the part from three views and each connector drawn as a labeled arrow. You go through these sheets once by eye when adding parts, which catches connector errors before any example model depends on them. The same images go into the LLM part reference.

### Catalog

The full LDraw library is too large for an LLM to choose from. Keep a curated catalog of friendly names, starting with about 200 parts that cover SPIKE Prime sets 45678 and 45681 plus common Technic parts:

```yaml
beam-3:        {ldraw: "32523", kind: beam, length: 3, thickness: thick}
beam-15:       {ldraw: "32278", kind: beam, length: 15, thickness: thick}
axle-4:        {ldraw: "3705", kind: axle, length: 4}
axle-8:        {ldraw: "3707", kind: axle, length: 8}
pin-friction:  {ldraw: "2780", kind: pin, length: 2, friction: true}
gear-24:       {ldraw: "3648b", kind: gear, teeth: 24, gear_type: spur}
spike-large-motor: {ldraw: "54675c01", kind: motor, max_speed_dps: 1050}
```

Friendly names follow a pattern (`<kind>-<size>[-<variant>]`), so an LLM can guess `axle-7` or `beam-11` correctly without the list in front of it. Raw LDraw IDs are accepted too (`part: ldraw:32278`), for parts outside the catalog.

### Gear table

No existing data source has gear facts in a form a program can use, so keep `data/gears.yaml` by hand. Technic gears use a module of 1 mm, so the pitch radius is 1.25 LDU per tooth and two spur gears mesh when their axles are (z1 + z2) / 16 studs apart. That makes 8 + 24 a two-stud spacing, 16 + 16 two studs, 24 + 40 four studs, and 8 + 40 three studs. Each entry has these fields:

| Field | Example for 24-tooth spur |
|---|---|
| `teeth` | 24 |
| `type` | spur, double_bevel, single_bevel, worm, rack, crown, clutch, differential, turntable |
| `pitch_radius_ldu` | 30 |
| `face_width_ldu` | from the mesh |
| `bevel_cone` | for bevel gears, the cone angle and apex distance |
| `hub` | axle or round (round hubs turn freely on an axle) |
| `clutch_torque_ncm` | for the white clutch gear |

## TDL: the assembly language

### Requirements

An LLM writes TDL from a description such as "a SPIKE large motor drives a 15:1 gear reduction to a crank". The format has to make that easy and make mistakes cheap to find:

- No coordinates or rotation matrices. LLMs are poor at 3D spatial arithmetic and good at naming relations, so the author states which connector joins which, and the solver computes where everything goes.
- A small vocabulary with predictable names.
- Every statement local enough that an error can point to it.
- Defaults that give a sensible result when the author leaves something out.
- Plain YAML that validates against a JSON Schema, so models with structured output can produce it directly.
- Joints recorded in the format, so the same file later drives animation.
- Subassemblies, so a large model can be written and checked piece by piece.

### Example

This is a SPIKE large motor driving a two-stage reduction (8:24 then 8:40, 15:1 overall) between two 15-hole beams, with a crank on the output. Connector names on the motor and hub are illustrative until the catalog fixes them.

```yaml
tdl: 0.1
name: Two-stage reduction with crank

parts:
  frame_l:  {part: beam-15, color: black}
  frame_r:  {part: beam-15, color: black}
  motor:    {part: spike-large-motor}
  hub:      {part: spike-prime-hub}
  in_axle:  {part: axle-5, color: dark-bluish-gray}
  mid_axle: {part: axle-5}
  out_axle: {part: axle-8}
  g8a:      {part: gear-8}
  g24:      {part: gear-24}
  g8b:      {part: gear-8}
  g40:      {part: gear-40}
  crank:    {part: beam-3, color: red}

anchor: frame_l            # placed at the origin, all other parts follow from connections

connect:
  # Axles through both beams. at: stud station on the axle that sits in each hole.
  - insert: in_axle
    into: [frame_l.hole[3], frame_r.hole[3]]
    at: [1, 4]
  - insert: mid_axle
    into: [frame_l.hole[5], frame_r.hole[5]]
    at: [1, 4]
  - insert: out_axle
    into: [frame_l.hole[8], frame_r.hole[8]]
    at: [1, 4]

  # Gears between the beams. 8 + 24 teeth mesh 2 studs apart, 8 + 40 mesh 3 studs apart.
  - {mount: g8a, on: in_axle,  at: 2}
  - {mount: g24, on: mid_axle, at: 2}
  - {mount: g8b, on: mid_axle, at: 3}
  - {mount: g40, on: out_axle, at: 3}

  # Crank on the output, outside frame_r, pointing up at the start.
  - {mount: crank.hole[1], on: out_axle, at: 6, spin: 90}

  # Motor on the outside of frame_l, output driving in_axle.
  - {insert: in_axle, into: motor.output, at: 0}
  - join: [motor.housing_hole[1], frame_l.hole[1]]
    with: pin-friction
  - join: [motor.housing_hole[2], frame_l.hole[5]]
    with: pin-friction

  # Hub below the frame, held by two pins so it can't swing.
  - join: [hub.side_hole[1], frame_l.hole[11]]
    with: pin-friction
    side: "-"
  - join: [hub.side_hole[3], frame_l.hole[13]]
    with: pin-friction
    side: "-"

electronics:
  hub: hub
  ports: {A: motor}

program:
  blocks: |
    when program starts
      set speed of A to 75 %
      run A clockwise for 3 rotations
```

### Statements

| Statement | Meaning | Joint it creates |
|---|---|---|
| `insert: X, into: Y.c, at: s` | Male part X goes into female connector `Y.c` with station `s` of X at the connector's center | Depends on the connector types, see below |
| `mount: X[.c], on: Y, at: s` | Same as `insert`, written from the female part's side, for gears, wheels, bushes and liftarms on axles | Same |
| `join: [A.c, B.c], with: P` | Creates an unnamed part P (pin, axle-pin, short axle) that joins two connectors, so the LLM doesn't have to name every pin | Two joints, one per half |
| `stack: [A.c, B.c, C.c], with: P` | Several holes on one longer pin or axle, in order along it | One per hole |
| `place: X, pose: {...}` | Free placement in studs and degrees, for the anchor or for parts with no connections | None |
| `mesh: [G1, G2]` | Declares a gear mesh. Optional, since the checker finds meshes, but a declared mesh makes the checker report an error if the gears end up apart | Gear coupling |
| `use: sub, as: name, ports: {...}` | Instance of a subassembly, whose exposed ports connect like connectors | Whatever the subassembly contains |

Any connection takes these options:

- `side: "+"` or `"-"` puts the moving part on the positive or negative side of the hole axis. Default `+`.
- `angle: deg` sets the starting angle of a revolute joint, measured from the parent part's reference direction. Default 0.
- `spin: deg` turns the part about the axis for rigid connections. For an axle in an axle hole, it must be a multiple of 90.
- `flip: true` reverses the male part end for end.
- `slide: true` lets an axle slide in a round hole. By default it's locked axially, as if held by bushes.
- `drive: true` marks a joint as an input for animation when no motor is attached.

### Joint types from connector pairs

The solver decides the joint type from the two connector types, so the author never writes it:

| Male | Female | Joint |
|---|---|---|
| axle | axle hole | fixed (rigid) |
| axle | round hole | revolute (plus slide if `slide: true`) |
| pin, friction or not | round hole | revolute. Friction affects dynamics only |
| axle end of axle-pin | axle hole | fixed |
| ball | socket | spherical |
| stud | antistud | fixed |
| motor output | axle | fixed, and the output body is driven by the motor |

Two bodies joined by two or more revolute joints whose axes are parallel but not collinear can't move relative to each other, so the solver merges them into one rigid body. That's how two pins through a pair of beams make a rigid joint, and it's why the hub in the example has two pins.

### Subassemblies

```yaml
subassemblies:
  wheel_module:
    parts:
      axle:  {part: axle-6}
      wheel: {part: wheel-56}
      bush:  {part: bush}
    connect:
      - {mount: wheel, on: axle, at: 1}
      - {mount: bush,  on: axle, at: 2.5}
    ports:
      drive: axle.end_b        # exposed connector

parts: ...
connect:
  - use: wheel_module
    as: left_wheel
  - {insert: left_wheel.drive, into: motor_l.output, at: 0}
```

An LLM can write and validate `wheel_module` first, then build the larger model from checked pieces. Subassemblies also become build steps in rendered instructions.

### Diagnostics

The validator is the main tool for getting good output from an LLM. It returns a list of diagnostics, each with a code, the YAML path of the statement, a message in plain words, and a suggested fix where one exists:

```json
{"code": "E203", "path": "connect[4]", "message": "gear-24 'g24' meshes with no gear. g8a's axle is 3.0 studs away and an 8 + 24 mesh needs 2.0.",
 "fix": "Put mid_axle in hole[5] of both beams, or use gear-40 for g24 (8 + 40 needs 3.0)."}
```

| Range | Covers |
|---|---|
| E1xx | Syntax and schema: unknown part, unknown connector, missing field |
| E2xx | Connection: wrong connector types, station outside the axle, two parts in one hole, gear not meshing |
| E3xx | Geometry: parts overlap, connector already used, part unreachable from the anchor |
| E4xx | Loops: a closed chain that can't be closed, conflicting gear ratios that lock the mechanism |
| W5xx | Warnings: axle sticks out further than usual, no bush on a free axle, motor not wired, approximate part |

A message such as "Unknown connector `hole[16]` on beam-15, valid: `hole[1]` to `hole[15]`" lets an LLM fix the line in one pass, while a bare "invalid" usually leads to several wrong guesses.

### describe

`robotbench describe model.tdl.yaml` prints a plain-text account of the model, computed from the solved geometry. An LLM compares it against the request, and the example tests compare it against stored output:

```
Two-stage reduction with crank: 12 parts + 4 pins, 4 rigid bodies, 1 degree of freedom
Input: motor A (large angular motor)
Gear train: g8a -> g24 (3:1), g8b -> g40 (5:1). Total 15:1.
At 100% (1050 deg/s on in_axle), out_axle turns at 70 deg/s in the same direction (two external meshes).
Free joints: none. Locked joints: none.
BOM: beam-15 x2 black, axle-5 x2, axle-8 x1, gear-8 x2, gear-24 x1, gear-40 x1, beam-3 x1 red, pin-friction x4, ...
```

The exact wording gets settled in M4.

### Interop

- Export LDraw `.mpd` so you can open any TDL model in Studio, LeoCAD or LDCad and compare.
- Import LDraw `.ldr` and `.mpd` into TDL by matching connectors that coincide in space. The import is lossy: it names connections, picks an anchor and adds `angle` values, but it can't know which pin type the designer meant for an empty hole. It still gives you a path from existing models to TDL and a large source of test cases.

## Placement solver

1. Parse, then expand macros (`join`, `stack`, `use`) into plain male-to-female connections.
2. Build a graph with parts as nodes and connections as edges.
3. Breadth-first from the anchor, place each part by matching its connector frame to the already-placed connector: axes opposite for male into female, origin offset by the station, then `side`, `spin` and `angle` applied.
4. When a part is reached a second time through another path, compare the two transforms. If they agree within 0.5 LDU and 0.5 degrees, the connection is consistent, and if they don't, the edge closes a loop.
5. Group parts into rigid bodies with union-find over fixed joints, then merge pairs of bodies held by two or more non-collinear revolute joints.
6. Solve loops. The unknowns are the angles of the revolute joints in the loop, and the residual is the mismatch at the closing connection. Use `scipy.optimize.least_squares`, starting from the author's `angle` values. A four-bar linkage closes this way. If no solution exists, report E4xx with the size of the gap.
7. Find gear meshes. For each pair of gears on different bodies, check axis geometry (parallel for spur, perpendicular and intersecting for bevel) and center distance against the gear table, within 0.5 LDU.
8. Check collisions with a broad phase on bounding boxes, then a mesh test with `trimesh` on simplified meshes (convex pieces per part). Ignore parts that touch because they share a connection, and report overlaps deeper than 1 LDU.

Placement is deterministic, so the same file always gives the same model and image tests stay stable.

## Rendering

### Built-in renderer (pygfx)

`pygfx` on `wgpu` renders offscreen on Windows through `rendercanvas`'s offscreen backend and handles per-object materials and instancing. The alternatives each have a problem:

- `pyrender` hasn't had a release since 2021 and has no Windows offscreen path.
- Open3D's headless mode is Linux only.
- `moderngl` works through WGL but means writing every shader yourself.
- PyVista works but is slow to set up 2,000 separate actors unless you merge meshes by color.

Confirm `pygfx` offscreen on your machine in M1 before building on it.

Renderer features, in order of priority:

1. Part meshes with LDraw colors, one instanced draw per part type and color.
2. Instruction-style outlines from LDraw edge lines and conditional lines.
3. Camera presets (isometric, front, top, side) framed to the model's bounding box, and an orthographic option.
4. A multi-view sheet with four views in one PNG and optional part labels, which a vision-capable LLM looks at to check its own model.
5. Selection coloring, which draws one part, one body or one joint in color and grays out the rest, for diagnostics.
6. Connector overlay for check sheets.
7. Exploded view along the build order.
8. Build-step images, one per subassembly or per N connections, plus a BOM image per step.

### Blender backend

For good-looking stills and videos, write the scene to Blender with materials for LEGO plastic (solid, transparent, metallic, rubber), studio lighting and Cycles. Use `bpy` from PyPI (5.3.0 at the time of writing, Python 3.13), or run an installed Blender as a subprocess when the versions don't match. Animation comes across as keyframes on each rigid body. Don't depend on the ImportLDraw add-on, because you already have the flattened meshes and the solved transforms, and building meshes directly keeps those transforms exact.

### Web viewer

A small static three.js page loads the exported `.glb`, plays its animations, and later shows block programs and the hub state. It comes with the animation work in M7, and the block editor goes into it in M9.

## Animation and kinematics (later phase)

### Joint graph

After placement, the model has rigid bodies and joints between them: fixed (already merged), revolute, prismatic, cylindrical and spherical. Couplings tie joints together:

- spur and bevel gear mesh: ω₂ = -(z₁ / z₂) ω₁ for external spur gears, with the sign for bevel gears taken from the axis directions
- worm and wheel: ω_wheel = ω_worm / z_wheel, not backdrivable
- rack and pinion: v = r ω
- differential: ω_carrier = (ω_left + ω_right) / 2
- linear actuator: extension per turn of the input axle
- clutch gear: a coupling that slips above its torque limit (dynamics only)
- universal joint: the exact angle relation, which matters for joint angles above about 20 degrees

### Degrees of freedom

Build the constraint Jacobian at the starting pose and take its rank to count degrees of freedom. `describe` reports the count, and it catches two common mistakes. A mechanism with 0 degrees of freedom that the author meant to move is locked, often by a gear loop with conflicting ratios. A body with an extra degree of freedom is loose, often because a pin is missing.

### Kinematic simulation

Each motor or `drive: true` joint gets an input trajectory: a constant speed, a target angle, or a curve over time. For each frame the simulator does four things in order:

1. Set the input joint values.
2. Propagate linear couplings (gears) through the coupling graph.
3. Solve the loop closure equations with Newton's method, starting from the previous frame.
4. Compose body transforms down the joint tree.

When a loop can't close because the linkage hits a dead point or a limit, report the frame and the joint. Kinematic mode needs no masses or forces and runs in real time for any model of reasonable size.

### Animation output

- glTF animation channels (rotation and translation per rigid body) in the `.glb`, which play in the web viewer, Blender and most 3D tools
- Blender keyframes and rendered video
- An image sequence from the built-in renderer

### Dynamics with MuJoCo

Kinematics can't drive a robot across a floor, push a ball, or read a force sensor. For those, export MJCF:

- one MuJoCo body per rigid body, with mass from part volume times ABS density (1.04 g/cm³), and the hub's listed 63 g without battery
- hinge, slide and ball joints from the joint graph
- gear couplings as joint equality constraints with linear `polycoef`
- motors as actuators with a linear torque-speed curve from the LEGO fact sheets:

| Motor | No-load speed | Stall torque | SPIKE 3 max speed |
|---|---|---|---|
| Large 45602 | 175 rpm at 7.2 V | 25 N·cm | 1050 deg/s |
| Medium 45603 | 185 rpm at 7.2 V | 18 N·cm | 1110 deg/s |
| Small 45607 | 110 rpm at 5 V | 5 N·cm | 660 deg/s |

- collision geometry only for wheels, tires, the floor, obstacles and sensor targets. Contact between all other parts is off, because connected parts touch everywhere and computing contact between them adds nothing.
- the firmware's speed controller on top: a PID loop at 100 Hz with an acceleration limit (1000 deg/s² by default in the SPIKE 3 API), so simulated motors speed up and slow down the way real ones do

Pybricks' firmware has fitted per-motor models (`lib/pbio/src/motor/servo_settings.c`, MIT) that you can use to tune the controller.

## SPIKE Prime control (later phase)

### Virtual hub

The virtual hub is the single interface between programs and the simulated model. Its API follows the SPIKE 3 Python modules, so the word-block interpreter and Python programs drive the same code:

| Module | What to implement |
|---|---|
| `motor` | `run`, `run_for_degrees`, `run_for_time`, `run_to_absolute_position`, `run_to_relative_position`, `stop` with COAST, BRAKE and HOLD, `velocity`, `absolute_position`, `relative_position`, `reset_relative_position`, `set_duty_cycle` |
| `motor_pair` | `pair`, `move` with steering -100 to 100, `move_for_degrees`, `move_for_time`, `move_tank` and its variants, `stop` |
| `color_sensor` | `color` (ids BLACK 0 to WHITE 10, -1 unknown), `reflection` 0 to 100, `rgbi` |
| `distance_sensor` | `distance` in mm, -1 when nothing is in range |
| `force_sensor` | `force` in decinewtons 0 to 100, `pressed` |
| `hub` | `light_matrix`, `motion_sensor.tilt_angles` in decidegrees, `sound.beep`, `button.pressed`, `port` |
| `runloop` | `run`, `sleep_ms`, `until`, on simulated time |

The LEGO fact sheets give these device numbers:

- Motor encoders count 360 per turn and update at 100 Hz, and absolute position covers ±180 degrees.
- The distance sensor reads 50 to 2000 mm within a ±35 degree cone.
- The color sensor reads best with the surface 16 mm away.
- The force sensor registers a touch at 0.5 to 1.0 N and measures up to 10 N.

The scheduler steps simulated time at 10 ms to match the hub's 100 Hz update, with finer physics sub-steps when MuJoCo is on.

Each sensor gets its reading from the simulated scene:

- Distance: cast rays in a ±35 degree cone from the sensor frame against the scene meshes and return the nearest hit between 50 and 2000 mm.
- Color: cast a ray from the sensor face to the surface below and sample the floor texture at the hit point. The floor is a competition mat image you supply, or plain colors. Classify the sample into the SPIKE color set by nearest color in HSV, and compute reflection from luminance.
- Force: from MuJoCo contact forces on the plunger body. In kinematic mode, a script sets the value.
- Motion sensor: from the hub body's orientation and acceleration.
- Light matrix: drawn as a 5x5 texture on the hub face in renders.

### Word-block programs

The SPIKE App 3 saves word-block projects as `.llsp3`, a zip with `manifest.json`, `icon.svg` and `scratch.sb3`. `scratch.sb3` is itself a zip that holds a Scratch 3 `project.json`. The manifest's `type` field is `word-blocks` or `python`, and Python projects store `projectbody.json` in place of `scratch.sb3`. The older `.llsp` files from SPIKE 2 also contain `scratch.sb3`.

The blocks use Scratch 3 structure with LEGO opcodes, for example:

| Opcode | Inputs |
|---|---|
| `flipperevents_whenProgramStarts` | none |
| `flippermotor_motorTurnForDirection` | PORT, DIRECTION, VALUE, UNIT |
| `flippermotor_motorStartDirection` | PORT, DIRECTION |
| `flippermotor_motorStop` | PORT |
| `flippermotor_motorSetSpeed` | PORT, SPEED |
| `flippermotor_motorGoDirectionToPosition` | PORT, DIRECTION, POSITION |
| `flippermove_move`, `flippermove_steer` | DIRECTION or STEERING, VALUE, UNIT |
| `flippermove_startSteer`, `flippermove_stopMove` | STEERING, none |
| `flippermove_setMovementPair`, `flippermove_movementSpeed` | PAIR, SPEED |
| `flippersensors_*` | color, reflectivity, distance, force, isPressed, orientationAxis, resetYaw, timer |
| `flipperlight_*`, `flippersound_*` | light matrix and sound |

Programs also use the standard Scratch opcodes for control (`control_forever`, `control_repeat`, `control_if`, `control_wait`, `control_wait_until`), operators, variables, broadcasts and My Blocks. Menus are shadow blocks, each with a field named `field_<menu opcode>`, and SPIKE Essential's icon blocks use the `horizontalevents_*`, `horizontalmotor_*` and `horizontalmove_*` opcodes.

LEGO doesn't publish the opcode list. Build the table from MIT-licensed sources (fll-practice `spec.js`), check it against `.llsp3` files you save from the SPIKE App yourself, and keep a test file per opcode. When the interpreter meets an unknown opcode, it reports the opcode and the block's position instead of skipping it.

The interpreter runs a program in five steps:

1. Read `project.json` into a block tree.
2. Start one thread per hat block (`whenProgramStarts`, `whenColor`, `whenPressed`, broadcast receivers).
3. Run threads cooperatively with Scratch's rules. A thread yields at the end of each loop pass and while any "wait" or "run for" block is in progress, and a broadcast-and-wait waits for every receiver to finish.
4. Call the virtual hub for each motor, movement, sensor, light and sound block.
5. Convert speeds from percent, with 100% mapped to the motor's maximum (1050, 1110 or 660 deg/s).

### Text form of word blocks

LLMs can't produce `project.json` reliably, because it's a flat dictionary of block IDs linked by parent and next pointers. Define a plain-text form that reads like the blocks and converts both ways to and from `.llsp3`:

```
when program starts
  set movement motors to A + B
  set movement speed to 50 %
  move forward for 20 cm
  run C clockwise for 90 degrees
  forever
    if color of D is red then
      stop moving
      play beep 60 for 0.2 seconds
```

Each line is one block, nesting is by indentation, and the wording follows the block text in the SPIKE App so a student can match it to what they see. The parser reports an unknown line along with the closest known block. This form goes in the `program:` field of a TDL file, and it's what an LLM writes when asked for a program.

### Python programs

Run SPIKE 3 Python programs against the same virtual hub by putting stand-in `hub`, `motor`, `motor_pair`, `runloop` and sensor modules on the import path, with `runloop` driven by simulated time. Run user programs in a subprocess with a time limit.

### Block editor

The last step is an editor in the web viewer: Blockly with word blocks that match the SPIKE block meanings and wording, a run button, and the 3D view playing the result. Write your own block definitions and icons, and don't copy LEGO's block artwork, icons or app assets.

## LLM support

These pieces make TDL practical for an LLM to write:

1. A part reference. `robotbench catalog --format md` generates one entry per catalog part with the friendly name, size in studs, every connector with its name and position, and the check-sheet image. A short version with names and connector lists only fits in a prompt.
2. A JSON Schema for TDL, exported from the `pydantic` models, for structured output and editor validation.
3. A prompt pack with the format rules, ten worked examples from simple (axle with a wheel) to hard (four-bar linkage, differential, driving base), and a list of common mistakes with the diagnostic each one produces.
4. An MCP server with tools `list_parts`, `get_part`, `validate`, `describe`, `render_views` and `simulate`. Claude or another model can then write a model, validate it, look at the four-view render, read `describe`, and fix it, all in one session.
5. An eval set of about 40 tasks, each with checks computed from `describe`: gear ratio, degrees of freedom, size limits, parts used, and which motor port drives what. Run it against each model you care about and track the pass rate as the format changes. Revert any change to TDL that lowers the pass rate.

## Milestones

Each milestone ends with something you can run and a test that proves it works.

| # | Milestone | Exit criteria |
|---|---|---|
| M0 | Project setup: `uv`, Python 3.13, `ruff`, `pytest`, CI, LDraw download into a cache | `robotbench ldraw fetch` downloads and indexes `complete.zip` |
| M1 | LDraw parsing and rendering of plain `.ldr` and `.mpd` files | A 500-part LDraw Technic model renders in under 5 s with outlines. `pygfx` offscreen confirmed on Windows. Golden-image tests pass |
| M2 | Connectors: SNAP parser, primitive scanner, overrides, catalog of 200 parts, gear table, check sheets | Every catalog part has named connectors and a reviewed check sheet. SPIKE motors split into housing and output |
| M3 | TDL 0.1: schema, parser, macros, tree placement, diagnostics, `.mpd` export | 10 example models place correctly and look the same when opened in LeoCAD |
| M4 | Checks: loop closure, gear-mesh detection, collisions, rigid-body grouping, DOF count, `describe` | Four-bar linkage closes. Gear ratios in examples match hand calculation. Each diagnostic code has a test |
| M5 | Rendering output: multi-view sheets, selection coloring, build steps, BOM, Blender backend | Build-step PDF for an example model. Blender still of the reduction example |
| M6 | LLM toolkit: catalog docs, prompt pack, MCP server, eval set, LDraw import | Eval set runs end to end, with a baseline pass rate recorded |
| M7 | Kinematic animation: joint graph, couplings, per-frame solve, glTF animation, web viewer | Reduction example animates with output at 1/15 input speed. Four-bar animates through a full turn |
| M8 | Virtual hub and SPIKE 3 Python stand-in modules | `motor.run_for_degrees(port.A, 360, 500)` turns the simulated output 24 degrees through the 15:1 train |
| M9 | Word blocks: `.llsp3` reader and writer, text form, interpreter, Blockly editor | A `.llsp3` saved from the SPIKE App runs in the simulator and matches the real robot's motor angles within 5 degrees |
| M10 | Dynamics: MJCF export, motor models, sensors, floor mats | A two-motor driving base follows a line on a mat image using the color sensor |
| M11 | Generator: parametric parts and STL or STEP import with sidecar connectors | A generated 15-hole beam matches `32278` connector positions exactly |

M0 to M6 cover rendering and the LLM language, and M7 to M10 cover animation and block control. Move M11 earlier if you hit a missing part.

Rough effort for one experienced developer, with Claude Code writing most of the code: M0 to M3 take about 3 to 4 weeks, M4 to M6 about 3 weeks, and M7 to M10 about 5 to 6 weeks. Connector review (M2) and opcode coverage (M9) are the most likely to run over, because both are manual data work.

## Dependencies

| Package | Use | License |
|---|---|---|
| `numpy`, `scipy` | transforms, solvers | BSD |
| `pydantic` | TDL models and JSON Schema | MIT |
| `ruamel.yaml` | YAML with line numbers for diagnostics | MIT |
| `trimesh` | mesh handling, collision checks | MIT |
| `manifold3d` | boolean operations for generated parts | Apache-2.0 |
| `pygfx`, `wgpu`, `rendercanvas` | built-in renderer | BSD-2 |
| `pygltflib` | glTF export | MIT |
| `bpy` (optional) | Blender backend | GPL-3.0, loaded only when the Blender extra is installed |
| `mujoco` (optional) | dynamics | Apache-2.0 |
| `mcp` (optional) | MCP server | MIT |
| `typer` | CLI | MIT |

Keep `bpy` and `mujoco` as optional extras (`pip install robotbench[blender]`, `robotbench[physics]`) so the core installs in seconds.

## Testing

- Unit tests for the LDraw parser on small hand-written files, including BFC inversion and nested subfiles.
- Connector tests: a known connector count and positions for each catalog part. A generated beam and its LDraw counterpart must produce the same connectors.
- Placement tests: each example TDL file has a stored list of part transforms, compared with a tolerance.
- Golden images: render each example at low resolution and compare with a perceptual metric, with a threshold loose enough that GPU driver differences don't fail the build.
- Round trip: TDL to `.mpd` to TDL gives the same connections.
- Mechanism tests: gear ratios, DOF counts and loop closure against hand-worked answers.
- Fuzz tests: feed the validator broken TDL (random deletions and swaps) and check that it returns diagnostics instead of raising exceptions.
- Program tests: one `.llsp3` per opcode family, with expected motor angle traces.
- LLM evals as described above, run on demand and kept out of CI because they cost money.

## Risks

| Risk | Effect | What to do |
|---|---|---|
| Connector data has gaps or errors | Parts won't connect, or connect wrong | Three sources plus check sheets. Start with 200 common parts |
| LLMs still produce spatially wrong models | Models validate but don't match the request | `describe` and four-view renders give the LLM something to check against. Track it in the eval set |
| Ambiguous connections (which side, which angle) | Model differs from intent | Defaults plus `side`, `angle`, `spin`. The validator warns when a default decided something visible |
| Closed loops with no solution or several solutions | Linkages place wrong or fail | Start from the author's angles, report the gap, let the author give a hint angle |
| SPIKE opcodes change in an app update | Old or new `.llsp3` files fail | Opcode table as data, tests per opcode, a clear error for unknown opcodes |
| Motor hole positions are undocumented | SPIKE motors attach wrong | Extract from LDraw subparts, check against a real motor with calipers |
| Flexible parts (chains, treads, rubber bands, cables, hoses) | Can't be placed by rigid connections | Out of scope until after M10. Chains and treads get a separate path solver later |
| `bpy` ties to one Python version | Install conflicts | Optional extra, with a subprocess fallback to an installed Blender |
| Licenses | CC BY-SA carries over to the connector data | Separate data package. Code stays permissive |

## Out of scope for now

- Pneumatics, chains, treads, rubber bands, string, flexible axles and hoses
- Cable routing (cables are hidden)
- Studded LEGO System building beyond what Technic models use (the format supports studs, but placement rules for brick stacking aren't tuned)
- BrickLink Studio `.io` import (the files are password-protected ZIPs with proprietary connection data)
- Pybricks block programs (Pybricks block coding is a Patreon beta, and its editor source isn't confirmed public)

## Project settings

These were decided on November 23, 2026.

| Setting | Choice | Effect on the plan |
|---|---|---|
| Render machine | NVIDIA GPU | `pygfx` runs on the GPU through DirectX 12 or Vulkan. The Blender backend uses Cycles with OptiX |
| First catalog | SPIKE Prime only | The 200-part catalog covers sets 45678 and 45681 plus common Technic parts. SPIKE Essential parts and the icon-block opcodes come after M9 |
| Publishing | Public, code under Apache-2.0 | The connector database is a separate CC BY-SA 4.0 package. Add a NOTICE file with LDraw and LDCad attribution |
| Public name | Robot Bench, chosen on November 26, 2026 | The app and the package are named Robot Bench and `robotbench`. Until the package is renamed, the internal name stays `robotbench`. The name can't contain "LEGO" |
| Blender | Not installed | Use `bpy` 5.3 from PyPI as the `blender` extra, which pins the project to Python 3.13 |

The first example models come from four groups:

1. SPIKE Prime set builds from the 45678 Core Set and 45681 Expansion Set instructions, which you can build and compare with the simulation.
2. Basic mechanisms: gear trains, a worm drive, a differential, a four-bar linkage and a crank-slider. These have hand-worked answers for ratios and motion.
3. A two-motor SPIKE driving base with color and distance sensors, which is the M10 test.
4. An FLL competition robot with attachments, which is the largest model and the stress test for placement speed and rendering.

Groups 2 and 3 come first, because they test one feature each. The set builds and the FLL robot follow once M3 places simple models correctly.

## Sources

- LDraw file format: https://www.ldraw.org/article/218.html
- LDraw license change to CC BY 4.0: https://www.ldraw.org/article/398.html
- LDraw downloads: https://library.ldraw.org/library/updates/complete.zip and https://library.ldraw.org/library/unofficial/ldrawunf.zip
- LDraw colors: https://library.ldraw.org/library/official/LDConfig.ldr and https://www.ldraw.org/article/547.html
- LDCad shadow library: https://github.com/RolandMelkert/LDCadShadowLibrary
- LDCad snap meta spec: https://www.melkert.net/LDCad/tech/meta
- Studio `.conn` reverse engineering: https://forums.ldraw.org/thread-28521.html
- yoff/LegoTechnicSimulation: https://github.com/yoff/LegoTechnicSimulation
- SimStudio: https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator
- ldraw-mecha: https://github.com/anteloc/ldraw-mecha
- `bpy` on PyPI: https://pypi.org/project/bpy/
- pygfx: https://github.com/pygfx/pygfx
- SPIKE Prime technical fact sheets: https://education.lego.com/en-us/product-resources/spike-prime/downloads/technical-specifications
- SPIKE 3 Python API (Tufts copy of the v3.4.3 help): https://tuftsceeo.github.io/SPIKEPythonDocs/SPIKE3.html
- flippertools (llsp3 layout, opcode strings): https://github.com/astrospark/flippertools
- fll-practice (llsp3 reader, opcode spec, MIT): https://github.com/mrubens/fll-practice
- Pybricks firmware and motor models: https://github.com/pybricks/pybricks-micropython
- Pybricks blocks announcement: https://pybricks.com/project/new-pybricks-blocks/
- CMU Virtual SPIKE Prime: https://www.cmu.edu/roboticsacademy/roboticscurriculum/virtual_curriculum/spike-virtual.html
- SPIKE element IDs: https://brickarchitect.com/parts/
