# Log: red pins pushed in for the lift arm attachments

Branch `mission/unblock-pins`. November 26, 2026.

## Change

`studio/live.py` has a new function, `pushed_through`. `fit_text` calls it on the robot text before it adds the attachment statements. When a mount statement names a robot pin end that the robot file already inserts, such as `{mount: ATT.hang_r, on: front_frame_pin_1.b}`, the robot's insert statement for that pin switches to the other end and the other side of the hole. For the Advanced Driving Base this turns

```
- {insert: front_frame_pin_1.b, into: front_frame.hole[13], side: "-", step: true}
```

into

```
- {insert: front_frame_pin_1.a, into: front_frame.hole[13], step: true}
```

which is the change `make_handouts.py` already makes for the printed pages. No flag is needed in `missions.yaml` or `positions.yaml`, and positions saved in older projects work too. The M09 ramps mount on `front_frame_pin_2.a`, so their pins stay out.

Every place that mounts a start position's attachments goes through `fit_text`: Program tab runs (`load_robot`), the mission runner, matches, tests (`testing/world.py`) and Build's Try tab. Build's robot drawn behind an open attachment (`buildsession.ghost`) now applies the same change from the attachment's own mount, or its start position's mount.

## Checks

Robot problems with the attachments mounted, from the r2 run: 0 for all 17 runs. In r1 the 11 lift-arm runs had 4 each.

Free-air check (`freeair_all.py` in the scratchpad): the robot with each position's attachments, loaded by `live.load_robot`, in `MujocoWorld` held in space, with motor D driven to each angle the position's program asks for. The worst gap is 2.0 degrees (M14 delivery linkage, -86 asked, -84 reached). All others are 0.4 degrees or less.

| Run | Problems | Worst gap |
|---|---|---|
| M02 basket | 0 | 0.4° |
| M04 fork | 0 | 0.2° |
| M05 side axle | 0 | 0.1° |
| M07 hook | 0 | 0.1° |
| M08 lift arm | 0 | 0.1° |
| M11 basket arm | 0 | 0.3° |
| M12 cane | 0 | 0.1° |
| M12 support tie | 0 | 0.1° |
| M13 short arm | 0 | 0.0° |
| M14 loose seed axle | 0 | 0.0° |
| M14 delivery linkage | 0 | 2.0° |
| M15 long arm | 0 | 0.2° |

A run on the plain mat doesn't check this. The Program tab loads the robot without attachments unless the run is on the field with physics on.

## Field runs still stop the arm

On the field the arm still stops at about 9 degrees of lift, at motor D -56 to -58 degrees, in M04, M05, M08, M11 basket arm and M12 cane. The scores in r2 are the same as in r1. The cause is in `physics/`, so it goes to the main session.

Repro: `uv run robotbench mission run "M08 lift arm" --seed 1`. At 0.20 s MuJoCo reports contacts between `b0/hull0_13` and `b131/hull131_4`, `hull131_10` and `hull131_11`. Then the rack stays 9.1 degrees up while motor D goes on to -58 and stalls. Motor D should reach -161.

- `b0` is the robot's main body. `collision.body_shapes` gives it at most 16 hulls (`MAX_PIECES`, with `ROBOT_SPLIT_FILL` 0.90), so `merge_pieces` merges far past its volume ratio. Hull 13 holds the magenta `front_frame`, the arm's `frame` and `block`, and both T-beam posts `post_r` and `post_l`. Its box is x 20 to 76 mm, y -44 to 44 mm and z 44 to 68 mm in the body frame, so it fills the open space between the two posts.
- `b131` is the arm. Hulls 4, 10 and 11 are the boom and the two bent beams `upper_a` and `upper_b`, which turn between the posts.
- `FieldWorld._arm_pairs` adds contact pairs between the arm and the rest of the robot, so the arm hits that hull.

A `lift-arm.collision.yaml` next to the arm, with the frame, block and posts set to `none` or to box shapes, would keep them out of hull 13. That doesn't work now: `assembly_shapes` looks for the sidecar at `_sidecar(Path(sub.path))`, and an imported subassembly's `SubDef.path` is `imports.att1` or `imports.arm`, not the file's path. So no `.collision.yaml` next to an imported file is ever read.

## Other failure

`tests/test_studio_field.py::test_field_scene_matches_field_tdl` fails with and without this change (M03's position, 9.31 against 10.93). It compares the environment's models with the legacy `field.tdl.yaml`, so it belongs to the BIOGLOW environment session.

## r2 table

Run on November 26, 2026 at 22:38 with seed 1. Points and the main problem are the same as r1 for every run.

| Run | Points | Ended in home | Main problem |
|---|---|---|---|
| M01 push bar | 20 of 30 | No | Stuck on the wall at 7.9 s, during 'move forward for 56 cm' |
| M02 basket | 0 of 30 | Yes | Stuck on the wall at 2.0 s, during 'move forward for 27 cm' |
| M03 push frame | 0 of 30 | No | Stuck on M03 at 1.8 s, during 'move forward for 42 cm' |
| M04 fork | 0 of 30 | No | Front arm stopped 94° short, during 'D run counterclockwise for 150 degrees' |
| M05 side axle | 0 of 20 | No | Back arm stopped 114° short, during 'D run counterclockwise for 43 degrees' |
| M06 rear bumper | 0 of 40 | No | Stuck on M15 at 6.2 s, during 'move forward for 47 cm' |
| M07 hook | 0 of 30 | No | Ended 43 cm off the drive path after bumping M15 |
| M08 lift arm | 0 of 30 | No | Back arm stopped 103° short, during 'D run counterclockwise for 161 degrees' |
| M09 ramps | 0 of 30 | No | Stuck on M01 at 6.3 s, during 'move back for 72 cm' |
| M11 side hook | 0 of 20 | No | Ended 44 cm off the drive path after bumping M15 |
| M11 basket arm | 0 of 20 | No | Front arm stopped 93° short, during 'D run counterclockwise for 150 degrees' |
| M12 cane | 0 of 30 | Yes | Front arm stopped 114° short, during 'D run counterclockwise for 171 degrees' |
| M12 support tie | 0 of 30 | No | Stuck on M12 at 5.2 s, during 'move back for 28 cm' |
| M13 short arm | 0 of 30 | Yes | Stuck on the wall at 9.5 s, during 'move back for 66 cm' |
| M14 loose seed axle | 0 of 50 | No | Stuck on M15 at 2.6 s, during 'move forward for 65 cm' |
| M14 delivery linkage | 0 of 50 | No | Stuck on M15 at 4.4 s, during 'move forward for 17 cm' |
| M15 long arm | 0 of 40 | No | Stuck on M15 at 3.5 s, during 'move back for 12 cm' |
