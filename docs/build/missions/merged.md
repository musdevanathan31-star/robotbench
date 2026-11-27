# BIOGLOW missions: merged run log

Branch `mission/merged`. It holds `milestones`, `mission/unblock-pins` and every mission branch (`mission/m01` to `mission/m15`, no M10 branch), merged in that order.

## Merges

Four merges had a conflict in `examples/fll/bioglow/handouts/missions.yaml`: M02, M08, M13 and M15. In each one, `milestones` had added `arm_start: 90` to the run, and the mission branch had changed the start. The merge keeps the mission branch's start, route and text, and sets `arm_start: 0`, because each of those four routes starts with the arm where it sits after mounting. The app always starts the arm at its file pose, so `arm_start` only changes the "Arm at the start" picture and sentence on the page.

After the merges, `make_handouts.py` regenerated the pages. Only the M02, M08, M13 and M15 pages and start pictures changed. The `.llsp3` programs changed only in the save time inside `manifest.json`, so they were left as committed.

`milestones` moved six times during this work. Its fixes since the mission branches last merged it changed four results. The M11 root cover stop, the M08 vine release and up to 32 hulls per robot body made M08 and both M11 runs score in full. The tree platform became a slide and the camera trap got a stop, so M09's 10 points, which the trap gave by falling open on its own, are gone. One of the milestones commits merged in d4f58c9 (b807b0d to a2c42bc) made M06 score 0, see below. The likely one is 1e26c61, which keeps contact between model parts that only rest against each other. I didn't test each commit on its own. The last merge is 1db07c9, at milestones 3e3d233. Three later milestones commits (17eeeaf M15 skylight slide, 142bc7c M13 insert slide, 5b7b823 an M03 note) aren't in this branch.

## Tests

`tests/test_preview.py` checked the M01 preview against the old route, which turned left twice. The M01 branch changed the route to 66 cm east and 66 cm straight back, so the test now expects heading 0 and a 6.1 s program. `tests/test_studio_field.py` expected the old M06 start, (1670, 110) facing north. The M06 branch moved it to (1750, 232) facing south, and the test now expects that. With both changes, `uv run pytest -q` passes on 1db07c9: 598 passed, 1 skipped. `test_run_waits_for_playback_and_steps` in `tests/test_liveruns.py` failed once on d4f58c9 and then passed and failed on reruns of that test alone. It times a pause and one step against the wall clock, and the mission branches don't touch it or the code it tests.

## Videos

`uv run robotbench mission video` rendered all 17 seed 1 runs into the scratchpad folder `mission-videos-final`. Other sessions write videos with the same names into that folder, and one of them replaced the M03 video during the first render, so check a video's length against the run before using it.

## Final runs

`uv run robotbench mission run all --seed N` for seeds 1, 2 and 3 on commit 1db07c9, with no random changes. Every run gives the same points, total, end pose and length on all three seeds.

| Run | Points | Total | Ended in home | Seeds that score and end in home |
|---|---|---|---|---|
| M01 push bar | 20 of 30 | 40 | Yes | 3 |
| M02 basket | 30 of 30 | 50 | Yes | 3 |
| M03 push frame | 20 of 30 | 40 | No, last launch | 0 (3 score) |
| M04 fork | 30 of 30 | 50 | Yes | 3 |
| M05 side axle | 20 of 20 | 40 | Yes | 3 |
| M06 rear bumper | 0 of 40 | 20 | Yes | 0 |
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

On f505727, before the last two milestones merges, M06 scored 40 of 40 in home on all three seeds and everything else matched this table.

Two starts are past the curved line of the launch area in the run's own placement check: M11 basket arm by 3 cm and M14 delivery linkage by 1 cm. The runner still runs them. M14 delivery linkage ends at 29.95 s against the 30 s limit. On d4f58c9 it ran out of time, stuck on M02 at 20.6 s, and scored 0.

## What is left

- M03: the push frame has to stay at the model, and the Program tab welds every attachment to the robot. The rock is welded to the platform, so the 10-point rock bonus can't score.
- M07: the 15L lever slides off its tan pin instead of turning on it, so the mycelium falls back when the hook lets go. On 1db07c9 the run no longer reaches the 20 points it held from 5.3 to 6.7 s on f505727. The back arm stops 4 degrees short in "D run clockwise for 34 degrees", and the robot hits M06 3 times from 3.6 to 4.3 s.
- M06: the robot follows the same path as on f505727 to 4.5 s (the traces match to the millimeter), then passes the south side of M06 at about (1648, 811) heading west. Now that more model parts collide, it hits M06 there and pulls the model off its Dual Lock at 4.5 s, so the ant never reaches the nest. The route needs to pass further south, or the part it hits needs checking. Repro: `uv run robotbench mission run "M06 rear bumper" --seed 1` on 1db07c9.
- M09: the platform is now a slide up the trunk (milestones dff99dc), with a 3 N hold at 60 mm. The M09 ramps route was aimed at the old platform. It hits the tree 5 times from 4.7 to 5.9 s and the platform doesn't rise, so the route needs aiming again on the new model. The camera trap now needs a push, so it no longer gives 10 points.
- M12: milestones now starts the cane on the mat (range 0 to 111) and hangs the support tie as a loose gripped piece. Both M12 routes were aimed at the old model. The cane run's arm stops 114 degrees short and both wheels slip at 2.6 s. The support tie run is stuck on M12 from 5.2 s.
- M13: the run has no keystone species piece, and the platform doesn't move.
- M14: the station's inner rods are fixed, so a seed can't reach the mat. Each run collects one field seed.
- M15: the skylight has no joint on this branch (milestones 17eeeaf adds a slide, not merged here). The hatch now scores at 75 degrees with the mat contact (milestones c97569c), and the long arm route never opens it.
- M01: the scan marker can't reach the survey area.
- M11 basket arm and M14 delivery linkage need starts inside the launch area.
