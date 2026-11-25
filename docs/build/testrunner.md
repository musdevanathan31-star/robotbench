# Build notes: test runner (M17)

Branch `build/testrunner`. The code is in `src/technik/testing/`, the tests in `tests/test_testing.py`, and the worked example in `examples/tests/line-follow.test.yaml`.

## Done

- `changes.py` has the twelve random changes from the plan's Testing section, with the names and one-line descriptions from the UX spec, the numbers for A little and A lot, and the presets "Perfect conditions" and "Practice table". Bendy beams is marked not available, and a test file that turns it on gets it off.
- The sampler `draw(settings, seed)` returns the values it drew. Each change has its own generator seeded from the run seed and the change key, so turning one change off doesn't change another's values.
- A run draws a value between the normal condition and the setting's number. At A lot, Dusty wheels gives a grip from 70% to 100% of normal, and Start position a bit off gives up to 10 mm in a random direction and up to 3 degrees either way. Wobbly gears draws a backlash inside a range.
- `testfile.py` reads the plan's format plus the UX spec's `kind`, `attachments`, `program_start`, `referee_setup` and `variants`, and adds `name`, `seed`, `mat_size_mm` and `start.point`.
- `world.py` is the adapter to the physics. It builds a `MujocoWorld` with a `Realism` from the drawn values, places the robot and reads its pose and tilt.
- `run.py` runs one test in worker processes, one per CPU core, with one perfect-conditions run first. It also has "Find what breaks it" and replay.
- `checks.py` has the robot end position and no-tip checks, and a score hook for `technik.environment`.
- `command.py` is `technik spike test FILE`, registered in `cli.py` with two lines.

## Test file details

Paths are relative to the test file. When `field` is an image file, it's a mat lying flat and centered on the world origin, with its printed size in `mat_size_mm` (default 1200 x 900). An environment folder or file is refused until the field world exists.

Mat coordinates are millimeters from the mat's bottom-left corner, x to the right and y up. A start `heading` of 0 faces the robot along +x, and 90 faces it along +y.

The start x and y place the center of the hub seen from above. `start.point: PART` places that part instead, and for a color sensor looking down it places the sensor's spot on the mat. The end position check and the end positions in the report use the same point.

The robot's forward direction comes from driving it for 0.4 s in a separate world with the SPIKE movement-pair signs, with the left motor at -300 deg/s and the right at +300 deg/s. The drive motors are the motors that turn a wheel, in port order, and the first is taken as the left one. The rule `_forward` in `physics/linefollow.py` uses the wheel axis, and for the compact driving base it points backward.

`seed` (default 1) sets every run's seed: run i gets `seed * 100000 + i`, and run 0 is perfect conditions.

## Random changes and the current physics

Three changes have an effect now, through `MujocoWorld` and `Realism`:

| Change | How it's applied |
|---|---|
| Start position a bit off | The robot is placed at the start plus the drawn offset |
| Dusty wheels | `tire_mu` is 0.85 times the drawn grip, for every tire |
| Wobbly gears | `backlash_mm` is the drawn value, for every gear mesh |

The other nine are drawn and recorded with each run, and the report lists them under `waiting_for_physics`. "Find what breaks it" runs only the three changes that have an effect and lists the rest as "waiting for physics" or, for Bendy beams, "not available yet".

Perfect conditions means `backlash_mm` 0 and `tire_mu` 0.85. The `spike run --physics` default has 0.1 mm of backlash, so the two differ.

The wobbly gears ranges, 0.05 to 0.1 mm for A little and 0.2 to 0.3 mm for A lot, are placeholders. No measured backlash exists for LEGO gears.

## For the physics session

- `world.build` is the one place that creates a world. When `FieldWorld` (SIM-38) exists, build it there with the drawn values and the field, and return the keys it applied. `world.supported()` must then return those keys.
- One wheel slips more needs a friction per tire (SIM-21), and Low battery needs a scale on stall torque and top speed (SIM-25). `MOTOR` in `physics/world.py` is a module-level table, so the runner doesn't change it.
- The runner needs a tip report (SIM-34). It measures the hub's lean from upright every tick for now.
- The runner sets the robot's free joint directly (`qpos[0:7]`) to place it, as `physics.world.place` does. A `place_robot` call (SIM-38) would replace that.

## For the environment package

The score hook calls `technik.environment.scoring.score_run(field, world, hub)` if that function exists. It should return a mapping with `total` (points) and `missions` (mission id to points), and may add `in_home` (True or False). Without it, score, total and robot-in-home checks are skipped, and the report says why.

## Report layout

`run_test` returns a mapping that is saved as JSON next to the test file (`NAME.report.json`) unless `--out` is given:

- `test` holds the test as read, with absolute paths, and `inputs` holds the SHA-256 of the model, program and mat.
- `perfect` is the perfect-conditions run, and `runs` holds the runs with random changes.
- Each run has `index`, `seed`, `levels`, `drawn`, `drawn_words` (such as "Dusty wheels, grip 76% of normal"), `applied`, `waiting_for_physics`, `start`, `end` (x_mm, y_mm, heading_deg), `max_tilt_deg`, `score`, `checks`, `passed`, `error` and the simulated and wall seconds.
- `summary` holds the pass count and rate for both, the score spread (lowest, middle, highest), a pass count per check, the end positions with their spread, and `advice` when the perfect run passes and some random runs fail.
- `find_what_breaks`, when asked for, lists each change with its failed count and its runs.

`technik spike test FILE --replay N` runs run N from the report again and says whether it ends in the same place.

## Not done yet

- Copying input files into a report folder, as the UX spec asks. The report stores each input's hash for now.
- Attachments, arm angles at the start, start areas, referee setup, variants and match tests. These need the environment work (M16) and are recorded in the report's `notes`.
- The HTML report export and the Tests screen.
- The M17 exit criterion asks for a 20-run report for one mission. Without scoring there is no mission yet, so it was measured on the line follower instead (next section).

## Measured on November 25, 2026

`technik spike test examples/tests/line-follow.test.yaml --find-what-breaks` on the 24-core development machine, with other sessions running:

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
