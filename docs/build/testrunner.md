# Build notes: test runner (M17)

Branch `build/testrunner`. The code is in `src/robotbench/testing/`, the tests in `tests/test_testing.py`, and the worked example in `examples/tests/line-follow.test.yaml`.

## Done

- `changes.py` has the twelve random changes from the plan's Testing section, with the names and one-line descriptions from the UX spec, the numbers for A little and A lot, and the presets "Perfect conditions" and "Practice table". Bendy beams is marked not available, and a test file that turns it on gets it off.
- The sampler `draw(settings, seed)` returns the values it drew. Each change has its own generator seeded from the run seed and the change key, so turning one change off doesn't change another's values.
- A run draws a value between the normal condition and the setting's number. At A lot, Dusty wheels gives a grip from 70% to 100% of normal, and Start position a bit off gives up to 10 mm in a random direction and up to 3 degrees either way. Wobbly gears draws a backlash inside a range.
- `testfile.py` reads the plan's format plus the UX spec's `kind`, `attachments`, `program_start`, `referee_setup` and `variants`, and adds `name`, `seed`, `mat_size_mm` and `start.point`.
- `world.py` is the adapter to the physics. It builds a `MujocoWorld` for a mat image or a `FieldWorld` for an environment folder with the drawn values, places the robot and reads its pose and tilt.
- `run.py` runs one test in worker processes, one per CPU core, with one perfect-conditions run first. It also has "Find what breaks it" and replay.
- `checks.py` has the robot end position and no-tip checks, and a score hook for `robotbench.environment`.
- `command.py` is `robotbench spike test FILE`, registered in `cli.py` with two lines.

## Test file details

Paths are relative to the test file. When `field` is an image file, it's a mat lying flat and centered on the world origin, with its printed size in `mat_size_mm` (default 1200 x 900). When it's an environment folder or its `environment.yaml`, the run uses that environment's table, mat and mission models, and `mat_size_mm` becomes the environment's mat size.

Mat coordinates are millimeters from the mat's bottom-left corner, x to the right and y up. A start `heading` of 0 faces the robot along +x, and 90 faces it along +y.

The start x and y place the center of the hub seen from above. `start.point: PART` places that part instead, and for a color sensor looking down it places the sensor's spot on the mat. The end position check and the end positions in the report use the same point.

The robot's forward direction comes from driving it for 0.4 s in a separate world with the SPIKE movement-pair signs, with the left motor at -300 deg/s and the right at +300 deg/s. The drive motors are the motors that turn a wheel, in port order, and the first is taken as the left one. The rule `_forward` in `physics/linefollow.py` uses the wheel axis, and for the compact driving base it points backward.

`seed` (default 1) sets every run's seed: run i gets `seed * 100000 + i`, and run 0 is perfect conditions.

## Random changes and the current physics

The changes that have an effect depend on the field.

On a mat image, `world.build` makes a `MujocoWorld` with a `Realism`, and three changes have an effect:

| Change | How it's applied |
|---|---|
| Start position a bit off | The robot is placed at the start plus the drawn offset |
| Dusty wheels | `tire_mu` is 0.85 times the drawn grip, for every tire |
| Wobbly gears | `backlash_mm` is the drawn value, for every gear mesh |

On an FLL environment folder, `world.build` makes a `physics.field.FieldWorld` with the walls, the mat and the mission models, and resets it with the drawn values (`world.field_values`). Each worker process builds the world once per robot and environment and resets it for every run, because a full BIOGLOW field takes minutes to build. Eight changes have an effect:

| Change | How it's applied |
|---|---|
| Start position a bit off | The robot is placed at the start plus the drawn offset |
| Mission models moved a bit | Each model's drawn offset, as FieldWorld's `model_offsets`. `world.mission_models` gives the names the runner draws for |
| Dusty wheels | Every tire's friction is 0.85 times the drawn grip |
| One wheel slips more | The tires on the drawn side, left or right of the robot's forward direction, lose the drawn fraction of their grip |
| Table not level | The gravity tilts by the drawn angle toward the drawn direction |
| Low battery | Every motor's stall torque and top speed are scaled by the drawn level |
| Wobbly gears | Every gear mesh gets the drawn backlash |
| Worn tires | Every wheel's radius is scaled by 1 minus the drawn amount |

The other changes are drawn and recorded with each run, and the report lists them under `waiting_for_physics`: Dusty mat and Bumpy mat on both kinds of field, and the five above on a mat image. Bendy beams isn't available yet. "Find what breaks it" runs only the changes that have an effect on the test's field (`world.supported(spec)`) and lists the rest as "waiting for physics" or, for Bendy beams, "not available yet".

Perfect conditions means no backlash and a tire friction of 0.85. The `spike run --physics` default has 0.1 mm of backlash, so the two differ.

The wobbly gears ranges, 0.05 to 0.1 mm for A little and 0.2 to 0.3 mm for A lot, are placeholders. No measured backlash exists for LEGO gears.

On an environment folder, the start x and y are in the environment's mat coordinates, and the robot is set down on the mat with `FieldWorld.place_robot`. The score comes from `FieldWorld.field_state`, so moved models and turned joints count.

## For the physics session

- Dusty mat needs friction patches on the mat, and Bumpy mat needs a mat surface with waves. Different room light works on both kinds of field since November 26, 2026: it sets `Realism.light_offset`, and each run seeds the sensor noise with its own seed, so a replay reads the same values.
- The runner needs a tip report (SIM-34). It measures the hub's lean from upright every tick for now.

## For the environment package

The score hook calls `robotbench.environment.scoring.score_run(field, world, hub)` if that function exists. It should return a mapping with `total` (points) and `missions` (mission id to points), and may add `in_home` (True or False). Without it, score, total and robot-in-home checks are skipped, and the report says why.

## Report layout

`run_test` returns a mapping that is saved as JSON next to the test file (`NAME.report.json`) unless `--out` is given:

- `test` holds the test as read, with absolute paths, and `inputs` holds the SHA-256 of the model, program and mat.
- `perfect` is the perfect-conditions run, and `runs` holds the runs with random changes.
- Each run has `index`, `seed`, `levels`, `drawn`, `drawn_words` (such as "Dusty wheels, grip 76% of normal"), `applied`, `waiting_for_physics`, `start`, `end` (x_mm, y_mm, heading_deg), `max_tilt_deg`, `score`, `checks`, `passed`, `error` and the simulated and wall seconds.
- `summary` holds the pass count and rate for both, the score spread (lowest, middle, highest), a pass count per check, the end positions with their spread, and `advice` when the perfect run passes and some random runs fail.
- `find_what_breaks`, when asked for, lists each change with its failed count and its runs.

`robotbench spike test FILE --replay N` runs run N from the report again and says whether it ends in the same place.

## Not done yet

- Copying input files into a report folder, as the UX spec asks. The report stores each input's hash for now.
- Attachments, arm angles at the start, start areas, referee setup, variants and match tests. These need the environment work (M16) and are recorded in the report's `notes`.
- The HTML report export and the Tests screen.
- The M17 exit criterion asks for a 20-run report for one mission. Without scoring there is no mission yet, so it was measured on the line follower instead (next section).

## Measured on November 25, 2026

`robotbench spike test examples/tests/line-follow.test.yaml --find-what-breaks` on the 24-core development machine, with other sessions running:

| What | Result |
|---|---|
| Workers | 10, limited by free memory |
| 21 runs of 8 simulated seconds | 44 s |
| Perfect conditions | Passed |
| Practice table | 20 of 20 passed, end positions within 19 mm of each other |
| Find what breaks it, 15 runs | 23 s |
| Start position a bit off | 2 of 5 failed |
| Dusty wheels | 0 of 5 failed |
| Wobbly gears | 0 of 5 failed |

## Workers and memory

The default is one worker per CPU core, but no more than the free memory holds at 700 MB per worker (`WORKER_MB` in `run.py`). The first try with 21 workers ran out of memory, because each worker's OpenBLAS started 24 threads with their own buffers. The pool now sets `OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS` and `MKL_NUM_THREADS` to 1 for its workers. If a worker dies anyway, the runs it hadn't finished run again with half as many workers.

## Git

`.gitignore` ignores `build/`, which includes `docs/build/`, so this file is added with `git add -f`.

## Dependencies

None added.
