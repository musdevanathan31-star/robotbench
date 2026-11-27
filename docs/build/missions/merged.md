# BIOGLOW missions: merged run log

Branch `mission/merged`. It holds `milestones`, `mission/unblock-pins` and every mission branch (`mission/m01` to `mission/m15`, no M10 branch), merged in that order.

## Merges

Four merges had a conflict in `examples/fll/bioglow/handouts/missions.yaml`: M02, M08, M13 and M15. In each one, `milestones` had added `arm_start: 90` to the run, and the mission branch had changed the start. The merge keeps the mission branch's start, route and text, and sets `arm_start: 0`, because each of those four routes starts with the arm where it sits after mounting. The app always starts the arm at its file pose, so `arm_start` only changes the "Arm at the start" picture and sentence on the page.

After the merges, `make_handouts.py` regenerated the pages. Only the M02, M08, M13 and M15 pages and start pictures changed. The `.llsp3` programs changed only in the save time inside `manifest.json`, so they were left as committed.

`milestones` moved four times during this work. The last merge brought in the M11 root cover stop, the M15 hatch scoring angle, the M08 vine release, the tree platform slide and up to 32 hulls per robot body. Those changes made M08 and both M11 runs score in full, and took M09's 10 points away, because the camera trap no longer falls open by itself.

## Tests

`tests/test_preview.py` checked the M01 preview against the old route, which turned left twice. The M01 branch changed the route to 66 cm east and 66 cm straight back, so the test now expects heading 0 and a 6.1 s program. `tests/test_studio_field.py` expected the old M06 start, (1670, 110) facing north. The M06 branch moved it to (1750, 232) facing south, and the test now expects that. With both changes, `uv run pytest -q` passes: 593 passed, 1 skipped.

## Videos

`uv run robotbench mission video` rendered all 17 seed 1 runs into the scratchpad folder `mission-videos-final`. Other sessions write videos with the same names into that folder, and one of them replaced the M03 video during the first render, so check a video's length against the run before using it.

## Final runs

`uv run robotbench mission run all --seed N` for seeds 1, 2 and 3 on commit f505727, with no random changes. Every run gives the same points, total, end pose and length on all three seeds.

| Run | Points | Total | Ended in home | Seeds that score and end in home |
|---|---|---|---|---|
| M01 push bar | 20 of 30 | 40 | Yes | 3 |
| M02 basket | 30 of 30 | 50 | Yes | 3 |
| M03 push frame | 20 of 30 | 40 | No, last launch | 0 (3 score) |
| M04 fork | 30 of 30 | 50 | Yes | 3 |
| M05 side axle | 20 of 20 | 40 | Yes | 3 |
| M06 rear bumper | 40 of 40 | 60 | Yes | 3 |
| M07 hook | 0 of 30 | 20 | Yes | 0 |
| M08 lift arm | 30 of 30 | 50 | Yes | 3 |
| M09 ramps | 0 of 30 | 20 | Yes | 0 |
| M11 side hook | 20 of 20 | 40 | Yes | 3 |
| M11 basket arm | 20 of 20 | 40 | Yes | 3 |
| M12 cane | 0 of 30 | 20 | Yes | 0 |
| M12 support tie | 0 of 30 | 20 | No | 0 |
| M13 short arm | 0 of 30 | 20 | Yes | 0 |
| M14 loose seed axle (20 points) | 5 of 50 | 25 | Yes | 3 |
| M14 delivery linkage (40 points) | 5 of 50 | 55 | Yes | 3 |
| M15 long arm | 10 of 40 | 30 | Yes | 3 |

Two starts are past the curved line of the launch area in the run's own placement check: M11 basket arm by 3 cm and M14 delivery linkage by 1 cm. The runner still runs them. M14 delivery linkage ends at 29.7 s against the 30 s limit.

## What is left

- M03: the push frame has to stay at the model, and the Program tab welds every attachment to the robot. The rock is welded to the platform, so the 10-point rock bonus can't score.
- M07: the 15L lever slides off its tan pin instead of turning on it, so the mycelium falls back when the hook lets go.
- M09: the platform is now a slide up the trunk (milestones dff99dc), with a 3 N hold at 60 mm. The M09 ramps route was aimed at the old platform. It hits the tree 5 times from 4.7 to 5.9 s and the platform doesn't rise, so the route needs aiming again on the new model. The camera trap now needs a push, so it no longer gives 10 points.
- M12: the cane starts at its lower stop, and the support tie is welded into the M12 base.
- M13: the run has no keystone species piece, and the platform doesn't move.
- M14: the station's inner rods are fixed, so a seed can't reach the mat. Each run collects one field seed.
- M15: the skylight still has no joint. The hatch now scores at 75 degrees with the mat contact (milestones c97569c), and the long arm route never opens it.
- M01: the scan marker can't reach the survey area.
- M11 basket arm and M14 delivery linkage need starts inside the launch area.
