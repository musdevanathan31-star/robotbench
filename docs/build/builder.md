# Build notes: builder (M18)

Branch `build/builder`, built on `build/shell`. This file records what's done, what's next, and what other packages need to know.

## Status

Done:

- `studio/tdltext.py`: line edits to TDL text. It adds a part, adds, replaces or removes a statement, sets the anchor and writes the `electronics:` block. Comments and the student's layout outside the edited lines stay as they are.
- `studio/builder.py`: the `Builder` class, one per model file. Actions: `add_first`, `connect`, `pin`, `rotate`, `flip`, `spin`, `fit`, `set_with`, `delete_part`, `set_port`, `import_model`, `undo`, `redo` and `typed`. Every action writes TDL.
- The M18 exit check, `tests/test_builder.py::test_compact_base_built_in_the_builder_places_like_the_example`. It replays 36 builder actions from an empty model and compares every instance matrix, the join pins included, with `examples/spike/driving-base-simple.tdl.yaml`. It passes.

- `studio/buildsession.py` and `studio/buildinfo.py`: the server messages for actions, history, fits, checks, describe, ports, Try (`studio/trymotor.py`, on `KinematicWorld`), palette images from the check sheets (`studio/sheets.py`), new attachment files, the gray robot behind an attachment, and the library.
- `data/web/builder.js`: the Build tab page. Palette grouped by kind with images, connector picking, the toolbar (undo, redo, rotate, flip, spin, fit arrows, `with`, delete, connectors, robot, import), the Checks, Describe, Ports and Try panels, and the file picker with "New attachment" and "Add from library".
- Import and "Add from library". Import copies a starting robot into `library/<name>/` with the files it imports, adds it under `imports:` and adds `{use: name, as: name}`. In a file with no parts, the subassembly's anchor part becomes the anchor. "Add from library" copies an FLL Bioglow attachment and its imports into `attachments/` and opens it.

Next:

1. Check the page in a browser against docs/ux/studio-ux.md: keyboard access to the palette and the chooser, the connector markers near the cursor, and the Try panel. Import and "Add from library" were checked in a browser on November 25 and work.
2. The library lists only the starting robots and examples/fll/bioglow. A wider library needs a folder layout decided with the shell package.

## Messages

The page sends `{"type": "build", "op": ...}`. The server answers with the messages in the right column.

| op | Fields | Answer |
|---|---|---|
| `palette` | | `palette` with `groups` |
| `part` | `part` | `part_info` with connectors and bodies |
| `act` | `action`, `args` | `text`, then `act_result` (`ok`, `message`, `history`, `fits`, `confirm`), then `build_info`, `build_checks`, `build_describe` |
| `fits` | | `fits` with `n`, `of`, `axes` |
| `describe` | | `build_describe` |
| `try` | `motor`, `cmd`, `speed` | `try_state` and `pose` messages until the motor stops |
| `new_file` | `folder`, `name` | `project`, then `file` for the new file |
| `ghost` | `file` | `ghost` with the robot's instances and `connectors`, the robot's free holes and pegs, imported files' parts included |
| `library` | `kind`: `import` or `attachment` | `library` with `items` (`key`, `label`) |
| `import` | `key` | as `act` with the action `import_model` |
| `add_attachment` | `key` | `project`, then `file` for the copied file |
| `field_plan` | `file`, `choose` | `field_plan` with `position`, `program` and `choices` (`name`, `uses`, `has`, `current`) |
| `use_at_position` | `file`, `name` | `positions` (as the Program tab's), then `field_plan` |

`build_info` also carries `mounted` (the file has a `mount:` block) and a `label` on each device: where it is and what it does ("left wheel motor", "back arm motor", "right color sensor", from `buildinfo.device_names`).

## Attachments on the robot

An attachment file opens with the robot drawn behind it in its own colors made lighter (`ghost`). Only the attachment can be edited. Show robot, at the top right of the 3D view, turns the robot off for the session.

The action `put_on_robot` (`conn`, `target`, and `part` and `color` for the first part of an empty file) joins a connector of the attachment to a connector of the robot, with the same statement kinds as `connect`, written with `ATT` for the attachment (`ATT/beam_9.hole[1]`, or `ATT.port` when the connector is one of the file's `ports`). The server places the robot with the attachment mounted (`BuildTools.mounted_placer`, through `live.fit_text`) to try it:

1. The anchor's `place` statement is left out while hookups are tried, so the hookups alone place the attachment.
2. When the file has hookups already and the new connector sits on the robot connector's axis where they put the attachment, the new statement is tried with them. Otherwise it replaces them. A loop that can't close takes the solver seconds, so the axis check comes first.
3. Of the sides and angles with no new errors, the first that keeps the attachment out of the robot is used (`buildinfo.overlapping`).
4. The anchor's `place` pose is set to where the attachment ends up (`builder.matrix_pose`), so the file stays in the robot's coordinates and its `place` and `mount` agree.

`take_off_robot` removes the `mount:` block. `live.fit_text` uses the file's `mount:` when it has one, in place of a `mount` saved with the start position or copied into a test file, so Program, Match and Tests runs all use the attachment the way Put on robot left it. A file without a `mount:` block uses the start position's `mount`.

"Try it on the field" asks `field_plan`. For the robot it's the Program tab's start position; for an attachment, that position when it uses the attachment, else the first that does, else the student picks one in a dialog and `use_at_position` makes that position use only this attachment. The page then shows the Program tab, picks the position in the Start list, waits until the robot is there with the position's program open, and presses Run.

`build_info`, `build_checks` and `build_describe` carry `file` and `seq`. The page drops any with a `seq` older than the newest `build_info`.
## How the actions write TDL

| Action | TDL it writes |
|---|---|
| First part in an empty model | A line under `parts:`. The first part is the anchor, so no `anchor:` line is written |
| New part, hole to hole | `{join: [target, new]}`. The target comes first, so `side` is the side of the target hole the new part ends up on |
| New part, pin, axle, ball or stud into a hole | `{insert: new.conn, into: target, at: s}` |
| New part, hole onto a pin or axle on the model | `{mount: new.conn, on: target, at: s}` |
| New part's hole on the free half of a join pin | The `join` becomes a `stack` with the new hole at the end. A `with` is added if the join had none |
| Pin through holes on the model | `{join: [...]}` or `{stack: [...]}`, with `side: "-"` when the second hole is on the negative side of the first |
| Rotate, Flip, Spin, Fit arrows | Replace the last statement's `angle`, `side` and `spin`. Default values aren't written |
| Port | Rewrites the `electronics:` block |
| Delete part | Removes the part's line, every statement that names it, its port, and the parts held only through it (after a confirmation) |

`at` comes from where the student clicks along the axle, rounded to half studs.

### Fits

The options that apply depend on the joint: `angle` and `side` for a pin or axle in a round hole and for a join, `spin` and `side` for an axle in an axle hole, `angle` only for a stud. The fit list is every combination that places with no new errors, with duplicates of the new part's pose removed. It's worked out the first time Rotate, Flip, Spin or the fit arrows are used, or when the server asks for the "Fit N of M" count. A connection whose plain statement fails takes the first option set that fits.

When the plain statement puts the new part through another part (`buildinfo.overlapping`, only the pairs with the new part), `connect` starts on the first fit that goes through nothing, and the hint says "Press ▶ to try another way it fits." `Builder(avoid_overlaps=False)` turns this off; the M18 replay uses it, since its steps are the clicks a student made with the plain first fit.

Rotate, Flip and Spin step to the next fit that changes only that option. If none does, they step to the next fit that changes it at all. Option changes replace the last undo step, so they don't add steps.

### Pins through holes on the model

With one clicked hole, the builder looks for free holes on the same axis line, each within 25 LDU of the one before, up to the pin's length (2 holes by default). When both sides have holes, the nearer side is used, or the hole's positive side on a tie, and Flip switches sides.

With two or more clicked holes, the pin goes through them in order even if they don't line up yet, and the solver turns the parts until they do. That's how a part held at angle 0 by one pin gets its second pin.

The loop solver sometimes needs an angle hint to close a pin between two placed parts, even when the holes line up exactly (frame hole 45 and the left caster post in the compact base). The pin action tries the plain statement first, then `angle` 90, 180 and 270.

### Undo

The history is the whole file's text. A builder action is one step. Typing in the text pane is one step per pause of 2 s or more (`Builder.typed`). Undo after typing goes back to the text before typing started.

## Decisions

- The task text says ports go "into the TDL hub block". TDL keeps ports under `electronics: ports:`, which `describe` and the hub runner read, so the builder writes there.
- The builder writes connector names in full (`axle_left.axle`, `wheel_left.center`), never the short form that leaves the connector out.
- Part ids come from the catalog name (`beam_5`, `beam_5_2`). The replay test passes the example's ids.
- `scene.Placement` has a new field, `assembly`, with the placed Assembly. It isn't sent to the page.

## Notes for the physics session

Nothing needed yet. Try will use `KinematicWorld` from `solve/kinematics.py`.
