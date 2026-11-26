# TDL 0.1 reference

TDL describes a Technic or SPIKE Prime model by naming parts and saying which connector joins which. You never write coordinates or rotations, except for an optional `place` statement. The placement solver works out where every part goes from the connections, and the validator reports mistakes with a code, the line number and a suggested fix.

A TDL file is YAML with the extension `.tdl.yaml`.

## A first example

```yaml
tdl: 0.1
name: Gear pair

parts:
  frame_a: {part: beam-15, color: black}
  frame_b: {part: beam-15, color: black}
  in_axle: {part: axle-5}
  out_axle: {part: axle-5}
  small: {part: gear-8}
  big: {part: gear-24}

anchor: frame_a

connect:
  - {insert: in_axle, into: [frame_a.hole[3], frame_b.hole[3]], at: [1, 4]}
  - {insert: out_axle, into: [frame_a.hole[5], frame_b.hole[5]], at: [1, 4]}
  - {mount: small, on: in_axle, at: 2}
  - {mount: big, on: out_axle, at: 2}
```

Check it and look at it:

```
uv run robotbench validate gears.tdl.yaml
uv run robotbench render gears.tdl.yaml --view sheet -o gears.png
```

## Top-level fields

| Field | Meaning |
|---|---|
| `tdl` | Always `0.1`. |
| `name` | A title for the model. |
| `parts` | Every part, as `id: {part: <catalog name>, color: <color>}`. |
| `anchor` | The part placed at the origin. Defaults to the first part. |
| `connect` | The list of connection statements, in build order. |
| `imports` | Other TDL files to use as subassemblies, as `name: path`. |
| `subassemblies` | Subassemblies defined in this file. |
| `ports` | Connectors this file exposes when another file imports it. |
| `electronics` | `ports: {A: motor_id, ...}` maps hub ports to motors and sensors. |
| `program` | A word-block program (see the SPIKE section of PLAN.md). |
| `mount` | In an attachment file: the statements that hold it on the robot, in the robot file's names, with `ATT` for the attachment (`{insert: ATT/hook_pin.b, into: left/rear_beam.hole[6]}`). Placement ignores it. The studio mounts the attachment this way for a start position that names no `mount` of its own in positions.yaml. The Build tab's Put on robot writes it. |

Part ids use letters, digits, `_` and `-`. They can't contain `.` or `/`.

## Parts and colors

`part` is a catalog name such as `beam-15`, `axle-8`, `pin-friction` or `spike-large-motor`. `uv run robotbench catalog list` prints all of them. A part outside the catalog can be named by its LDraw number, as `ldraw:32278`, and gets a W504 warning.

Catalog names follow `<kind>-<size>[-<variant>]`. For example, `beam-3` to `beam-15` are thick straight liftarms, `beam-thin-3` is a thin one, `axle-2` to `axle-12` are axles, `axle-4-stop` has an end stop, and `gear-8`, `gear-24` and `gear-40` are spur gears.

`color` takes an LDraw color name in lower case with hyphens (`black`, `white`, `light-bluish-gray`, `dark-bluish-gray`, `medium-azure`, `magenta`, `yellow`, `red`, `tan`), or an LDraw color code. Leave it out to get the part's usual color in the SPIKE Prime set.

## Connectors

A connector is a named point where another part attaches. `uv run robotbench catalog show beam-15` lists a part's connectors, and `uv run robotbench catalog sheets beam-15` draws them as labeled arrows on three views of the part.

Female connectors are holes. A `pin_hole` is round, so a pin or axle can turn in it, while an `axle_hole` is cross-shaped and holds an axle so it can't turn. An `antistud` is a stud receptacle on the underside of a brick, plate, tile or slope, and a `socket` is a ball cup.

Male connectors are pins, which are split into 1-stud halves, axles, where each axle is one connector along its whole length, studs on top of bricks and plates, and balls.

Names follow fixed rules:

- Holes of a beam, frame, connector or gear: `hole[1]` to `hole[n]`. Both round and axle holes share the one sequence. On a straight beam, `hole[1]` is the end at the part's negative long axis. On a bent beam the numbers follow the arm around the bend.
- Gears and wheels: the hub's axle hole also answers to `center`. Gears have a `teeth` connector for meshing.
- A 2-stud pin: `a` and `b`. A 3-stud pin: `a`, `b` and `c`.
- An axle-pin: `pin` and `axle`. A 3-stud axle-pin with a 2-stud pin: `a`, `b` and `axle`.
- An axle: `axle`, with the aliases `end_a` and `end_b` for its two ends.
- A part with several separate pins: `pin[1]`, `pin[2]` and so on.
- SPIKE hubs, motors and sensors: holes are named by the face they open onto, as `left[i]`, `right[i]`, `top[i]`, `bottom[i]`, `front[i]` and `back[i]`. Faces use the part's LDraw axes, where top is -Y, front is -Z and right is +X. Check the part's sheet for which hole is which.
- SPIKE motors have two bodies. The turning hub has `output` (its axle hole), `output_pin[1]` to `output_pin[3]` (the three pin holes around it) and `output_back`.
- Bricks, plates, tiles and slopes: studs on top are `stud[1]` to `stud[n]`, and the receptacles underneath are `antistud[1]` to `antistud[n]`. On a brick or plate, `antistud[i]` lies right under `stud[i]`, so `mount: upper.antistud[3], on: lower.stud[3]` on two identical parts stacks them straight. On a tile, slope or jumper plate, which has no stud over each antistud, the antistuds count left to right, then front to back, in the part's LDraw axes. The stud numbers follow the part file, so check the part's sheet for which stud is which.
- Balls and ball cups: a part with one ball has `ball` (a towball pin, an axle towball, the 19 mm caster ball), and a part with one cup has `socket` (the 3 x 5 beam with a socket). Parts with more have `ball[i]` or `socket[i]`; the 6L link has `socket[1]` and `socket[2]`, one at each end.

### Studs and ball joints

A stud seats in an antistud only one way: the part with the antistud sits on the stud's side, so `side` and `flip` don't apply. One stud leaves the part free to turn on it, which suits a round plate or tile. A second stud fixes the turn:

```yaml
- {mount: top.antistud[1], on: base.stud[1]}
- {mount: top.antistud[2], on: base.stud[2]}
- {mount: tile.antistud[1], on: top.stud[5]}
```

A ball in a socket is a ball joint. A link between two towballs closes when you mount both of its cups:

```yaml
- {mount: rod.socket[1], on: ball_a.ball}
- {mount: rod.socket[2], on: ball_b.ball}
```

When the placer fits a part through a ball joint, it turns the part about the ball's axis, which on a towball points out along its stem. A link therefore finds its place when its two balls point the same way, as on a crank and a lever turning in parallel planes.

### Stations

Positions along a male connector are stations, counted in studs from end A. Station 0 is end A, and station 4 is the far end of a 4-stud axle. `at: 1` puts station 1 at the center of the hole, so one stud of axle sticks out on the end A side.

Each pin half is its own 1-stud connector, so its stations run from 0 to 1 and the default, 0.5, centers the half in its hole. For pins you rarely need `at`.

### Axis and positive side

Each hole has an axis direction, drawn as an arrow on its check sheet. The side the arrow points toward is the hole's positive side.

- A hole that goes through a part points toward -X, -Y or -Z of the part, whichever is its main direction. On a beam lying flat, the positive side of its holes is up.
- A blind hole in the face of a hub, motor or sensor points out of the part, so its positive side is outside, where a pin or a beam attaches.

## Statements

Each item in `connect` is one statement.

### insert

```yaml
- {insert: axle1, into: beam1.hole[3], at: 1}
- {insert: axle1, into: [beam1.hole[3], beam2.hole[3]], at: [1, 4]}
- {insert: pin1.b, into: beam2.hole[7]}
```

Puts a male connector into one or more holes. If the inserted part has one obvious male connector (an axle's `axle`, a pin's `a`), you can leave out the connector name. With several holes, give one station per hole. The holes can belong to different parts, which is how an axle ties two beams together.

### mount

```yaml
- {mount: gear1, on: axle1, at: 2}
- {mount: crank.hole[1], on: axle3, at: 6}
```

The same as `insert`, written from the part with the hole. Use it for gears, wheels, bushes and beams that go onto an axle or pin. `mount: gear1` without a connector uses the gear's `center` hole.

### join

```yaml
- join: [beam1.hole[1], beam2.hole[1]]
- {join: [frame.hole[4], motor.left[2]], with: pin}
```

Joins two holes with a pin that you don't have to declare. The pin's `a` half goes into the first hole and its `b` half into the second. The default pin is `pin-friction` for two round holes, `axle-pin-friction` for a round hole and an axle hole, and `axle-2` for two axle holes. `with` picks another part, such as `pin` (no friction), `axle-pin`, or a 3-stud pin.

The second part ends up on the positive side of the first hole, facing the same way as the first part. Write `side: "-"` to put it on the negative side. When a part is held by two `join` pins and comes out facing the wrong way, so its second pin can't reach, add `side: "-"` to its first `join`, since the solver keeps the facing that the first `join` gives.

### stack

```yaml
- {stack: [beam1.hole[2], beam2.hole[2], beam3.hole[2]], with: pin-3-friction}
```

Several holes on one pin or axle, in order along it.

### place

```yaml
- {place: base, pose: {pos: [0, 0, 0], rot: [0, 90, 0]}}
```

Places a part at a position in studs and a rotation in degrees about X, Y and Z, in LDraw axes. You need it only for the anchor, or for a part with no connections.

### use

```yaml
- {use: left_side, as: left}
- {join: [left.mount_front, chassis.hole[3]]}
```

Copies a subassembly into the model. Its parts get ids `left/<part id>`. The subassembly's `ports` make connectors available as `left.<port>`, and you can also refer to any part inside it directly, as `left/<part id>.<connector>`.

### mesh

```yaml
- {mesh: [gear1, gear2]}
```

Declares that two gears mesh. The checker finds meshes by itself, so this only adds a check that the gears really are in mesh.

## Options

Any connection statement takes these options.

| Option | Meaning |
|---|---|
| `side: "+"` or `"-"` | Which side of the fixed connector the moving part ends up on. The moving part is the one named first in the statement. Default `+`. |
| `flip: true` | Reverses the male part end for end. |
| `angle: <degrees>` | The starting angle of a turning joint, measured from the parent part's direction. |
| `spin: <degrees>` | Turns a rigidly fixed part about the connector axis. An axle in an axle hole takes only multiples of 90, and the checker treats quarter turns of a cross axle as the same fit. |
| `slide: true` | Lets an axle slide along a round hole. |
| `drive: true` | Marks a joint as an input for animation when no motor drives it. |
| `step: true` | Starts a new build step at this statement. |

When a part is held by two or more connections (two pins, or a pin and an axle), you can leave out `angle`, `spin` and `side`. The solver turns and flips the part until every connection lines up, and it looks through `join` pins to the part on their far side. If no turn makes them line up, you get E401 with the size of the gap. In a closed linkage it also solves the free joint angles and slides `slide: true` joints until the loop closes.

`angle: 0` lines the moving part up with its parent. Each connector's reference direction is the part's longest dimension that isn't along the connector's own axis, so two beams joined at one hole with `angle: 0` lie parallel and point the same way. With `angle: 90` the second beam is at a right angle to the first.

## Subassemblies and imports

A large model is easier to write and check in pieces. Put each piece in its own file with its own anchor and `ports`, check it on its own, then import it:

```yaml
# left_side.tdl.yaml
tdl: 0.1
parts:
  frame: {part: frame-7x11}
  motor: {part: spike-large-motor}
connect:
  - {join: [frame.hole[2], motor.left[1]]}
ports:
  mount_a: frame.hole[9]
  wheel_drive: motor.output
```

```yaml
# robot.tdl.yaml
tdl: 0.1
imports:
  left_side: left_side.tdl.yaml
parts:
  hub: {part: spike-hub}
connect:
  - {use: left_side, as: left}
  - {join: [hub.left[4], left.mount_a]}
```

Import paths are relative to the importing file.

## Diagnostics

`robotbench validate` prints one line per diagnostic, giving the code, the line number, the YAML path of the statement, what is wrong and how to fix it. `--json` prints the same as JSON. The command exits with 1 if there's an error.

| Code | Meaning |
|---|---|
| E101 | YAML syntax error |
| E102 | Missing or invalid top-level field |
| E103 | Unknown part type, with close catalog names |
| E104 | Unknown color |
| E105 | Unknown part id or subassembly |
| E106 | Unknown connector, with the valid names |
| E107 | Invalid statement or unknown field |
| E108 | Invalid option value |
| E109 | Part id used twice |
| E201 | The two connectors can't join, such as a pin in an axle hole |
| E202 | Station outside the male connector |
| E203 | Gears declared with `mesh` don't mesh |
| E204 | Axle in an axle hole turned by a non-multiple of 90 degrees |
| E205 | Two parts in one hole |
| E301 | Two parts overlap |
| E302 | Male connector already used at that station |
| E303 | Part not connected to the anchor |
| E401 | A connection can't close because the part is already placed somewhere else |
| E402 | A motor can't turn because the parts it drives are locked |
| W503 | Motor or sensor not wired to a hub port |
| W504 | Raw LDraw part outside the catalog |
| W505 | Axle placed without `at`, so it was centered |
| W506 | Part with no connections |
| W507 | Two gears close to meshing but at the wrong spacing |
| W508 | A gear turns about an axis that misses its center, for example a 24-tooth gear pinned to a motor through two of its off-center holes |

## Working method

1. Declare the parts.
2. Write the connections one at a time, in the order you'd build the model.
3. Run `robotbench validate` after every few statements and fix the first error before the rest, since one wrong hole number often causes several later errors.
4. Render with `--view sheet` and compare against the instructions or your intent.
5. When a hole name is unclear, open the part's check sheet.
