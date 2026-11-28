# Build notes: BIOGLOW mission runs and videos

Branch `worktree-agent-a2daba02c3843223a`, built on `milestones`. This file is the progress log for the BIOGLOW missions. It lists the commands that run each start position the way the app runs it, the latest result of every run, and the problems each run shows. When you change a mission, run the table again and add a dated line to the log at the end of this file.

## Commands

Run one start position, or all 17:

```
uv run robotbench mission run "M01 push bar" -o mission-runs
uv run robotbench mission run all -o mission-runs
```

Without `--project`, each command makes a new BIOGLOW project in a temp folder with the app's starter, so the attachments, programs, start positions and docks are the ones in `examples/fll/bioglow/` and `examples/environments/bioglow-2026/` now. Pass `--project PATH` to run a project you changed in the app. The name can be the start of a name when only one position matches it ("M13").

Other options: `--seed` (default 1), `--seconds` (the program's time limit, default 30), `--random-changes`, `--workers` (at most 6) and `--score-every` (seconds between score samples, 0 for none).

`--spread N` runs each start position N more times, each from the start moved at random by up to `--spread-mm` (default 5) in x and in y and `--spread-deg` (default 2) in heading, the way a hand placement is off. The same seed gives the same moves. A move that puts the robot inside a wall or a mission model is drawn again. A run passes when it scores at least the points the unshifted run scored for the mission and ends in home. The runs go to `<position>-spread/01` and on, and `result.json` gets a `spread` block with how many passed, how many scored full points, how many ended in home, and the worst run with its move.

Make a video of a saved run, or of every run in a folder:

```
uv run robotbench mission video mission-runs/m01-push-bar
uv run robotbench mission video mission-runs --scoring -o videos
```

`--scoring` renders only the runs that score points for their own mission. Each MP4 gets a poster JPG with the same name. `--seconds` renders only the start of a run, and `--hold` sets how long the final score stays on screen (default 2 s).

## How a run works

`studio/missionrun.py` drives the Program tab's own code with a session that has no browser. For each run it creates `program_tab.ProgramTab`, calls `on_position_pick` with the start position's name and then `on_run_start` with the position's program, physics on, the field mat, "As fast as possible" and the seed. So the robot is loaded with the position's attachments and mount statements (`live.load_robot`), the field world is `FieldWorld` with the project's docks (mine M13, farm M14, city M15), and the score and "What went wrong" come from the same `_score` and `_went_wrong` calls that fill the app's score box. A start the app would refuse, such as a robot inside a wall, is reported as refused.

With `all`, each start position runs in its own worker process on its own copy of the project, at most 6 at a time. Each worker builds its own field world, so no run starts from another run's field. All 17 runs took 87 s on November 26, 2026, and each run took 19 to 32 s, most of it the field build. The first `all` on a machine takes longer, 152 s here, while the caches fill.

The runner also samples the score every 0.25 simulated seconds while a run plays, for the video. It reads the field state and the events the run has already taken, and changes nothing in the run.

### What a run writes

Each run gets a folder named after its start position, such as `m01-push-bar/`, with two files.

`trace.json` is the Program tab's saved-run trace: `started` (the robot's instances and the field groups), `frames` (30 per simulated second, with the robot's body poses `g` and the field models' `f` and `fg`) and `done` (the score and the grouped event lines).

`result.json` is the Program tab's `result.json` plus a `mission` block:

| Key | What it holds |
|---|---|
| `position`, `id`, `name` | The start position, its mission and the mission's name |
| `seed` | The run's seed |
| `points`, `full_points` | The mission's points and its full points from environment.yaml's scoring |
| `total`, `missions` | The run's total and every mission that scored |
| `conditions`, `failed` | Each scoring condition of the mission, and the ones not done |
| `in_home`, `end_pose` | Whether the robot ended in home, and its end pose in mat mm and degrees |
| `events` | The grouped event lines, such as "Hit M01 Drone Survey 2 times, 1.3 to 4.3 s" |
| `went_wrong` | The causes of the score box's "What went wrong" |
| `score_timeline` | The score samples: time, total, points per mission, conditions passed, and why a mission scores 0 |
| `robot_problems` | The robot file's error count with the attachments mounted |
| `main_problem` | The table's one-line problem |
| `environment_folder`, `docks`, `mission_models` | What the video needs to draw the field and aim the camera |

`full_points` counts `points`, `points_each` times the bodies the count matches, and the best `one_of` branch. M07's 10-point bonus needs the other team's robot, so no run here can reach M07's 30.

`summary.md` in the output folder holds the table below.

## The video

`studio/missionvideo.py` renders a saved run at 1280 x 720 and 30 frames per second with pygfx offscreen on the GPU (Vulkan on the RTX A1000 here). The robot's parts and the mission models are the LDraw part meshes, instanced per part and color, moved with the trace's `g`, `f` and `fg` the same way `program.js` and `field.js` move them in the app. The table, the walls and the mat image come from `studio.field.read_field`. LDraw edge lines are drawn too, half way between each part's edge color and its face color.

The camera follows the robot. It stands behind the robot, 40 degrees above the mat and 55 degrees to one side of the line from the robot to the mission's models (from environment.yaml), and comes as close as it can while the robot and the models stay below the text and above the event lines. Until the robot is within 50 cm of the models it frames the robot and the mat 50 cm ahead of it toward them. The camera keeps one side for the whole run, the side nearer the middle of the table. Its direction, target and distance are worked out for every frame first and then smoothed over about half a second each way, so it doesn't jerk when the robot turns.

The text on the frame is sized for a phone held sideways: the mission's name at 34 px, the time and score at 30 px and the event lines at 24 px.

- Top left: the mission's name, the run, the time, the score and the mission's points out of its full points.
- Bottom left: the last three event lines, and a line each time a mission's points change, such as "M01 drone no longer touching the mat at 1.3 s, +20 points" or "M01 scores 0 at 1.6 s: the robot touches the model".
- After the run, top right: the final score with each mission that scored and whether the robot ended in home, held for 2 s.

The MP4 is H.264 in yuv420p at CRF 27, encoded with imageio-ffmpeg (in the dev dependency group) with `+faststart`, so the index is at the front and a browser on a phone starts playing before the file has loaded. The M01 and M09 videos are 1.8 MB and 1.2 MB. Each video gets a poster frame next to it, the run's first frame as a JPG with the same name.

A run of 10 simulated seconds (M07 hook) renders in 28 s, and M01's 8.6 s run in about 30 s.

## Results

Run on November 26, 2026 with `uv run robotbench mission run all`, seed 1, no random changes.

| Run | Points | Total | Events | Ended in home | Main problem |
|---|---|---|---|---|---|
| M01 push bar | 20 of 30 | 50 | Hit M01 Drone Survey 2 times, 1.3 to 4.3 s; The push bar slid along the bottom wall from 1.3 to 3.3 s.; The push bar touched the bottom wall at 3.9 s. (+1 more) | No | The robot ended 35 cm from where the drive path said it would, because it bumped M01. Not done: LiDAR map completely flipped over, scan marker at least partly in the survey area. |
| M02 basket | 0 of 30 | 30 | None | Yes | The front arm stopped 82° short of where the program sent it, during the block 'D run counterclockwise for 139 degrees'. Not done: Seeds no longer touching the stalk. |
| M03 push frame | 0 of 30 | 30 | M03 Flip the Rock came loose at 1.5 s; Hit M03 Flip the Rock 3 times, 1.5 to 2.1 s | Yes | Not done: Research flag down. |
| M04 fork | 0 of 30 | 30 | None | No | The front arm stopped 93° short of where the program sent it, during the block 'D run counterclockwise for 150 degrees'. Not done: One leaf completely removed and not touching the nest. |
| M05 side axle | 0 of 20 | 30 | Hit M05 Reaching Roots at 3.4 s | No | The back arm stopped 114° short of where the program sent it, during the block 'D run counterclockwise for 43 degrees'. Not done: Plant root extended. |
| M06 rear bumper | 0 of 40 | 20 | Hit M11 Window to the Past 2 times, 3.7 to 3.9 s; Hit M06 Leafcutter Frenzy at 8.7 s; M10 spider habitat came loose at 11.9 s (+5 more) | No | The robot got stuck on M15 Biocentric Architecture at 15.4 s, during the block 'move forward for 54 cm'. Not done: The ant touching the nest. |
| M07 hook | 0 of 30 | 30 | None | Yes | The back arm stopped 114° short of where the program sent it, during the block 'D run counterclockwise for 54 degrees'. Not done: Mycelium completely extended. |
| M08 lift arm | 0 of 30 | 30 | None | No | The back arm stopped 103° short of where the program sent it, during the block 'D run counterclockwise for 161 degrees'. Not done: The vine touching the mat. |
| M09 ramps | 10 of 30 | 30 | None | Yes | Not done: Research platform raised. |
| M11 side hook | 0 of 20 | 30 | None | Yes | Not done: Root cover down, touching the mat. |
| M11 basket arm (collects the seed) | 0 of 20 | 30 | Hit M11 Window to the Past 2 times, 3.1 to 3.3 s; Motor D caught on M11 Window to the Past 2 times, 3.5 to 4.0 s | No | The front arm stopped 93° short of where the program sent it, during the block 'D run counterclockwise for 150 degrees'. Not done: Root cover down, touching the mat. |
| M12 cane | 0 of 30 | 30 | M12 Forest Elder came loose at 1.4 s; Hit M12 Forest Elder at 1.4 s | Yes | The front arm stopped 114° short of where the program sent it, during the block 'D run counterclockwise for 171 degrees'. Not done: Cane completely raised, touching the tree. |
| M12 support tie | 0 of 30 | 30 | None | Yes | The front arm stopped 104° short of where the program sent it, during the block 'D run counterclockwise for 54 degrees'. Not done: Cane completely raised, touching the tree. |
| M13 short arm | 0 of 30 | 30 | None | Yes | Not done: Keystone species on the restoration platform, young trees raised. |
| M14 loose seed axle (20 points) | 0 of 50 | 30 | Hit M11 Window to the Past 3 times, 2.8 to 2.8 s; M11 Window to the Past came loose at 2.8 s; Hit the bottom wall 2 times, 8.9 to 9.0 s | No | Not done: Seeds contained in the replantation station. |
| M14 delivery linkage (40 points) | 0 of 50 | 20 | A wheel came off the mat 2 times, 0.0 to 9.4 s; Hit M11 Window to the Past 15 times, 3.0 to 11.4 s; Hit M10 spider habitat 12 times, 6.2 to 12.4 s (+1 more) | No | The robot ended 8 cm from where the drive path said it would, because it bumped M11. Not done: Seeds contained in the replantation station. |
| M15 long arm | 0 of 40 | 30 | M15 Biocentric Architecture came loose at 2.2 s; Hit M15 Biocentric Architecture 2 times, 2.2 to 3.5 s | Yes | The back arm stopped 4° short of where the program sent it, during the block 'D run counterclockwise for 64 degrees'. Not done: Nesting canopy raised. |

Two runs score their own mission: M01 push bar (20 of 30) and M09 ramps (10 of 30). M09's 10 points come in every run, because the camera trap drops open on its own at 2.1 s (see M09 below), so only M01's points come from the robot. "Total" includes M10's 20 points for leaving both habitats in place and those free M09 points, so 30 is the score of a run that does nothing. A second `all` run in fresh processes gave the same end pose and total for all 17 runs, and M03 with `--score-every 0` ended where it ends with the score samples on.

Videos made from these runs: M01 push bar and M09 ramps, the two runs that score their mission.

## Problems by mission

The table puts each problem in one of three groups: the physics (the simulation itself), the field model (the BIOGLOW models in `examples/environments/bioglow-2026/`, their joints, Dual Lock mounts, loose pieces and scoring), and the route, program or attachment (the handout routes and programs and the attachment files in `examples/fll/bioglow/`). No run showed a problem that only the physics can explain, so that column is empty.

Three problems affect many runs.

The app moves most starts before the run. Positions written as y 110 in `handouts/missions.yaml` run from y 142, because at y 110 the robot is in the bottom wall, and M02's start moves from x 330 to x 298. The routes were measured from the handout starts, so each first drive starts 32 mm further north than the handout expects.

Eleven of the 17 runs load the robot with 4 errors. The lift-arm attachments mount on `front_frame_pin_1.b` and `front_frame_pin_2.b`, which the robot file already has in the magenta frame (E302), and the pins can't close the frame (E401, a gap of 1 stud). This is the pins-pushed-in problem in docs/build/fieldruns.md. In each of those runs the arm motor stops 80 to 115 degrees short of its target, so no lift-arm mission can score until the robot gets a pins-pushed-in variant or the mounts change. It affects M02, M04, M05, M07, M08, M11 basket arm, both M12 runs, M13, both M14 runs and M15.

M09's camera trap opens by itself 2.1 s into every run and scores 10 points no robot earned.

| Run | Physics | Field model | Route, program or attachment |
|---|---|---|---|
| M01 push bar |  | The drone lifts at 1.3 s for 20 points. M01 drops to 0 while the robot touches the model (no-equipment scoring) and is back at 20 from 5.1 s. environment.yaml has no hinge for the LiDAR map and no slide for the scan marker, so the 10-point bonus can't score. | The robot bumps M01 at 1.3 s and ends 35 cm from the end of its drive path, at (268, 536), out of home. |
| M02 basket |  |  | The arm stops 82 degrees short while lowering, so the basket never reaches the seed and the robot never touches M02. |
| M03 push frame |  | The push frame pulls the whole M03 model off its Dual Lock at 1.5 s, so the flag joint never turns past 80 degrees. | The robot pushes 42 cm and returns home. The rock bonus needs the flag first. |
| M04 fork |  |  | The arm stops 93 degrees short, the fork never touches M04, and the robot ends out of home. |
| M05 side axle |  |  | The arm stops 114 degrees short. The robot hits M05 at 3.4 s and the root doesn't turn past 15 degrees. |
| M06 rear bumper |  | The M10 spider habitat comes loose when the robot hits it, which costs 10 points. | The robot hits M11 at 3.7 s and ends 44 cm from the end of its drive path. It reaches M06 at 8.7 s, drives on into M10, M14 and M15, and is stuck against M15 from 15.4 s. The ant never touches the nest. |
| M07 hook |  |  | The arm stops 114 degrees short and the hook never touches M07. The other team's 10-point bonus can't score in a run with one robot. |
| M08 lift arm |  |  | The arm stops 103 degrees short and the arm never touches the tree. |
| M09 ramps |  | The 10 points are the camera trap opening on its own. | The robot drives up to the tree and back with no contact, so the ramps never reach the research platform. |
| M11 side hook |  |  | The robot drives out and back without touching M11 and ends 2 cm from its start, so the side hook passes beside the root cover. |
| M11 basket arm |  |  | The arm stops 93 degrees short, and motor D catches on M11 at 3.5 s. The root cover stays up. |
| M12 cane |  | The robot pulls the whole M12 model off its Dual Lock at 1.4 s. | The arm stops 114 degrees short. |
| M12 support tie |  |  | The arm stops 104 degrees short and the robot never touches M12. |
| M13 short arm |  | The team's keystone species piece isn't modeled. | The short arm has the same mounting errors, and the robot never touches M13 on the mine dock. |
| M14 loose seed axle |  | The robot pulls M11 off its Dual Lock at 2.8 s. | The robot hits M11 at 2.8 s and the bottom wall at 8.9 s. The run starts with no seed in the attachment; the seed comes from the M02 or M11 runs, which a single start position can't carry over and a match plan can. |
| M14 delivery linkage |  | The M10 spider habitat comes loose at 9.3 s, which costs 10 points. | A wheel comes off the mat at the start and again at 9.4 s. The robot hits M11 15 times from 3.0 s and the spider habitat 12 times from 6.2 s. |
| M15 long arm |  | The robot pulls M15 off the city dock at 2.2 s. | The arm stops 4 degrees short, and no part of M15 turns past its scoring angle. |

### Log

Add a dated line here for each change to a mission, its model or its attachment, with the command you ran and the new points.

- November 26, 2026. First run of all 17 start positions, the table above.

## Tests

`tests/test_missions.py` has 5 tests. Three fast ones check the full points from the scoring, the names and the summary table, and the video's event lines. `test_runner_scores_a_run_and_repeats_it_with_the_seed` (slow, library) runs M03 push frame twice with seed 7 on one Program tab, the way pressing Run again does, and checks the score, the events, the score samples and that the second run ends where the first did. `test_video_renders_one_second_of_a_run` (slow, library, gpu) renders the first second of that run and checks the MP4's size, frame rate and frame count.
