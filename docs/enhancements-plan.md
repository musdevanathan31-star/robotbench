# Enhancement plan for the solver and the simulator

This plan covers nine changes to the TDL solver and the MuJoCo simulation. Three read-only planning passes on November 25, 2026 measured each problem before designing its fix, so every section starts with what the code does now and the numbers behind it. The other sessions kept the machine near 96% CPU during that work, so treat timings as measured under load. Evaluation counts and distances don't depend on load.

Two of the original guesses turned out wrong. The compact base doesn't lose distance at the tire; the motor target moves in 10 ms steps and kicks the wheels on every tick. The Advanced Driving Base (ADB) doesn't spend its load time loading; 24 OpenBLAS threads compete for the CPU inside `analyze`.

## Order of work

| Step | Change | Size | Needs |
|---|---|---|---|
| 1 | Loop closure counts evaluations instead of seconds | Small | Nothing |
| 2 | Smooth motor target and tire turning friction | Small | Nothing |
| 3 | Faster mechanism analysis: one BLAS thread, idle bodies folded, one solve per connected group | Medium | Step 1 |
| 4 | The library file that hangs | Medium | Step 3 |
| 5 | Solver gaps: two motors on one part, bricks stacked on one axle, rack and pinion | Small to medium each | Step 3 for the rack |
| 6 | Faster simulation: idle bodies folded in the MuJoCo model, Python costs, sleep, benchmark | Medium to large | Step 2 |
| 7 | Cache for the analyzed mechanism | Medium | Steps 1 and 3 |
| 8 | Several collision shapes per attachment body, and arm-to-chassis contact | Medium to large | Step 6 |
| 9 | Simulator slice 2: mission model joints, Dual Lock, events, field state | Large | Steps 6 and 8 |
| 10 | Calibration kit for a real robot | Medium | Steps 2 and 6 |
| 11 | Gyro error and sensor noise as random changes | Medium | Step 6 |

Steps 1, 2 and 5 can each land on their own. Step 3 comes before 4, 5 and 7 because they edit the same code in `solve/mechanism.py` and `tdl/assemble.py`. The cache comes last among the solver changes, because its key includes a hash of the source code and would be invalidated by every change before it.

## 1. Loop closure counts evaluations

Done on November 25, 2026, without the incremental re-placement. That part can follow on its own.

`BUDGET = 6.0` seconds of wall-clock time (`solve/loops.py:18`) bounds each `close_loops` call. The clock starts at `loops.py:117` and is checked at two places: before trying further starting points (`:125`) and before trying further flip sets (`:152`). A single `least_squares` call isn't bounded by it.

A sweep of 126 files with the budget raised to 120 s found 60 `close_loops` calls in 51 files, and all 60 close. The most residual evaluations any call needs are 2001 (four-bar), 1254 (break-dance), 812 (driving-base-tools stand) and 596 (coach). An evaluation costs between 1.5 ms and 18 ms, so 6 s allows anywhere from 330 to 4000 evaluations depending on the model and the load. Break-dance and coach need 7 to 10 s under load, which is why they pass on one run and report E401 on the next.

The fix replaces the clock with `MAX_EVALS = 4000` residual evaluations per call, twice the largest measured need. `close_loops` takes it as a parameter. Each `least_squares` call gets `max_nfev = min(200, remaining // (n + 1))`, so one call can overshoot by at most one Jacobian. A second change makes each evaluation cheaper. It re-places only the parts below the moved path edges and recomputes only the residuals of checks that touch them, which cuts the work per evaluation 3 to 6 times.

Tests:
- With `time.perf_counter` patched to jump 100 s per call, break-dance and coach still close.
- A failing loop stops within `MAX_EVALS` plus one call's worth of evaluations.
- The 126-file sweep gives byte-identical `--json` diagnostics serially and with 24 processes at once, three times each.
- Every part matrix stays within 1e-9 of its value before the incremental re-placement.

Results can still differ between machines when a case sits right at the limit, because CPU and SciPy versions change the iteration path. The 2x margin covers the cases measured.

After the change, a sweep of 126 files found E401 only where a loop really doesn't close. The finished break-dance model has one loop that is still open after 16,602 evaluations, and three BIOGLOW field files (`m01`, `m01-stand` and `field.tdl.yaml`) report E401 after 581 evaluations, well under the cap. Run alone or as 6 copies at once, dozer-on-adb reports no E401.

## 2. Smooth motor target and tire turning friction

Done on November 25, 2026. A 1 m drive on the compact base now covers 995 to 996 mm at 250, 500 and 1000 deg/s, and a spin turn worked out for 360° turns 340°. The one-wheel test runs at 1000 deg/s with 10000 deg/s² acceleration, where a tire at 75% grip ends the robot 49 mm left of the line.

A 1 m drive at 500 deg/s on the compact base covers 928 mm. The motor turns exactly 2046°, so the loss is at the tire. It grows by about 15 mm per second of driving at any speed (879 mm at 250 deg/s, 971 mm at 1000 deg/s).

`MujocoWorld.step` (`physics/world.py:797-812`) holds each motor target for all ten 1 ms substeps, and the hub moves the target once per 10 ms tick (`spike/hub.py:292`). At 500 deg/s the target jumps 5° per tick, the PD controller saturates at 0.15 N·m, wheel speed swings between 436 and 594 deg/s, the tire load swings between 0 and 10.9 N, and the caster lifts on every tick. The tires slip on each kick.

Setting the target inside each substep to `ang_ref − vel_ref × (time left in the tick)` gives 996 mm, the same at tire grip 0.6, 0.85 and 1.0 and at 250, 500 and 1000 deg/s. The remaining 0.4% is the 0.2 mm the tire sinks into the floor. The ADB already reaches 998 mm because it is heavier and has 88 mm wheels.

A spin turn of 360° at 300 deg/s reaches only 249° with the smoothed target. The tire's turning friction is 0.02 m (`world.py:395`), which stands for a 20 mm contact patch. A 14 mm wide tire with a 5 mm long patch works out to about 0.0017. At 0.002 the spin reaches 341°.

The change:
1. Smooth the target in `step`.
2. Add `Realism.tire_torsion = 0.002`, used by the tire geom and the FieldWorld tire pairs.

Tests:
- The compact base covers 990 to 1002 mm over 1 m at 250, 500 and 1000 deg/s, with tire grip from 0.6 to 1.0.
- The spin turn reaches 335° to 350°.

`test_one_wheel_slips_more` (`tests/test_field.py:193`) fails after this change, because a robot that doesn't slip no longer veers. With a tire at 75% grip the robot ends 20 mm off the line only at 10000 deg/s² acceleration. The test and the "One wheel slips more" check in `docs/simulator-requirements.md` need new numbers, and that file belongs to the app session.

## 3. Faster mechanism analysis

Done on November 26, 2026. Across the 128 example files, dof and dof_total are unchanged, and so are the idle counts, the motor speeds and E402. The ADB's `analyze` takes 0.10 to 0.13 s instead of 1.9 s, and its motor checks and speeds take 0.25 s instead of 5.7 s, both with OpenBLAS's default threads on a loaded machine. The checks of all 128 files take 5.2 s instead of 157 s with one BLAS thread in both runs, and those of the BIOGLOW field take 0.5 s instead of 138 s. `dof_total` is `dof` plus the idle count. Two files, `m08-09` and the BIOGLOW field, merge two more bodies in the rigid-merge pass than before, because one relative-motion test sits at the 1e-7 limit (1.2e-7 before, 5.5e-8 after). Their degrees of freedom don't change. Break-dance gives E401 on some runs and not on others, with the old code and the new, because its loop closure isn't repeatable.

Loading and analyzing `examples/spike/advanced-driving-base/robot.tdl.yaml` took 3.9 s for `load` and 25.4 s for `analyze` under load, and 24.5 s of that is `np.linalg.svd` over 5 calls. These come from `_nullspace` (`solve/mechanism.py:546`) and four `matrix_rank` calls in `dof()` (`:250`, `:251`, `:473`). With `OPENBLAS_NUM_THREADS=1`, `analyze` takes 4.2 s. The constraint matrix is 1417 x 996 and 0.4% non-zero, and 105 of its 166 bodies are idle pins and axles.

The change, all in `mechanism.py`:
1. Limit BLAS to one thread inside `analyze`, `body_speeds` and `close_loops` with `threadpoolctl`, a new dependency.
2. Fold each idle body into the neighbor its idle row locks it to before building the matrix. The matrix drops from 996 to 366 columns. `dof_total` adds the idle count back.
3. Split the matrix by connected group (joints and gear meshes). A body with no joints adds 6 degrees of freedom without an SVD.
4. Compute rank and null space from one SVD per pass, with `full_matrices=False` where the shape allows.

The test is that `dof`, `dof_total` and `idle` are unchanged on all 126 files, and that the ADB loads and analyzes in under 8 s on an idle machine. Folding idle bodies has to keep the merge candidates that pass through idle pins (`mechanism.py:182-194`).

## 4. The library file that hangs

Done on November 26, 2026. A generated file with 3000 unknown parts, 3000 known parts and 6000 `place` statements builds in 0.5 s instead of 17 s, with 3000 E103 and no E105. Parsing it takes another 3 to 4 s. 3000 loose parts analyze to 6(n − 1) degrees of freedom. On all 83 SPIKE files the sweep returns the same overlaps as the pair loop, in the same order and with the same points.

`examples/library/github-telemarkfirst--telemarkfirst.github.io/scripts-assets-fll-practice-robot-parts.tdl.yaml` has 103,510 parts and 103,510 `place` statements. Parsing its 16 MB takes about 2 minutes and finishes. The hang is in `Builder.expand` → `_st_place` (`tdl/assemble.py:632`) → `resolve` (`:255-266`). 61,711 declarations are LDraw primitives that the catalog drops with E103. Each of their `place` statements reaches the E105 branch, which sorts all 41,799 known ids and runs `difflib.get_close_matches` at 88 ms a call. That adds up to hours. Past that point, `analyze` would ask for 469 GiB for a 250,794² matrix, and collision checking would fail on 26,552 parts with no triangles.

The library session fixed the importer that produced the primitives (embedded part blocks in MPD files and flexible cable segments), and the telemark bundle now imports in seconds. The solver still needs to handle a file like the old one, because nothing stops another source from producing it:
1. `resolve` skips ids that `add_part` already dropped, with no E105.
2. Suggestions are built once from a cached sorted list and only for the first 20 unknown ids.
3. `Catalog.suggest` is memoized.
4. `analyze` works per connected group (step 3).
5. `find_overlaps` skips parts with no triangles. Its pair loop becomes a sweep over boxes sorted by x, which keeps the same pair order so the reported overlap points don't move.

Tests:
- A generated file with 3000 unknown parts and 3000 `place` statements builds in under 5 s with 3000 E103 and no E105.
- 3000 isolated parts analyze to `dof = 6(n − 1)`.
- The sweep returns the same overlaps as the old loop on all SPIKE examples.

## 5. Solver gaps behind false errors

### Two motors driving one part (E402)

Done on November 25, 2026. Repeat-5-times and place-your-order now validate with no E402.

`_motor_can_turn` (`tdl/check.py:133-152`) holds the motor housing still (`:144`) on top of holding the ground. When the ground is on the motor's output side, or the housing hangs from its own output, that freezes the joint. In repeat-5-times the anchor sits in the motors' output group, and both housings connect to it only through the motor joints. In place-your-order, `motor_high`'s housing hangs from its own output.

The fix finds the bodies the housing reaches without crossing this motor's joint. If the ground is among them, the housing isn't held. Otherwise the housing is held only when nothing but pins and axles hangs on it. A trial patch cleared all 3 false E402s in the SPIKE examples, changed no other motor, and kept the existing E402 test case firing. The fix can miss one real case: a locked gear train driven by a motor that carries parts on its housing and hangs from its own output.

### Bricks stacked on one axle (E302)

Done on November 25, 2026, with a smaller change than the one below. The station check leaves out the part of a hole that runs through the part's own stud layer, split evenly between the two ends, so the check stays before placement.

E302 is checked in `_occupancy` (`tdl/assemble.py:1124-1160`) before placement, from stations alone. The axle hole of `brick-2x4-axle-holes` is 28 LDU long and reaches into the 4 LDU stud layer, so two stacked bricks on one axle overlap by 0.1 stud. The fix moves the check after placement and loop closure, computes each hole's span from world positions, and ignores the part of a hole that lies in the part's stud layer. The old station check stays for parts that aren't placed. E302 then appears after E401 in the diagnostics.

### Import names shared across files

Done on November 26, 2026. A `use` looks its name up in the file that holds the statement first, then in the files around it. The m15 case and the two-trees case are test files in `tests/data/imports`. Before the change the first raised RecursionError and the second built the outer tree inside the forest. A subassembly that uses itself now reports E105.

Import names live in one table for the whole document (`_st_use` looks them up in `doc.subassemblies`), so a name declared inside an imported file can clash with one in the file that imports it. In the BIOGLOW field, `models/m15-on-dock.tdl.yaml` imports `m15.tdl.yaml` as `m15`, and a field file that imports `m15-on-dock` as `m15` recurses until Python raises RecursionError. `m12-forest-elder` imports `tree` and `post`, so a field that also uses `tree` for another model loads the wrong one inside M12. The fix scopes each import name to the file that declares it, in `parse.py` and `assemble.py`. The Bioglow session's `make_field.py` works around it with `field-` prefixed names until then.

### Rack and pinion

Done on November 26, 2026. The Game Module validates with no E301. In `tests/data/models/rack-and-pinion.tdl.yaml`, turning the 12-tooth pinion 90° moves the rack 23.562 LDU in the kinematics and 23.561 LDU in MuJoCo, against π × 15 / 2 = 23.562. The rack's pitch line sits 5 LDU out from its center line, halfway between the tooth tips (7.5) and roots (2.5), and a pinion meshes when its center is within 1.5 LDU of one pitch radius from that line. Veggie Love's sweeper rack now meshes with its gear, which takes one degree of freedom off that model. MuJoCo couples the rack only when it sits on a slide joint whose body shares a parent with the pinion's hinge body. A second slide connection on the same axle becomes point constraints in `mechanism_xml`, which stop the slide, so the test rack's axle sits in one frame hole.

`rack-13` and `rack-7` are gears in `data/catalog.yaml:121-122` but have no entry in `data/gears.yaml`, so no mesh is found and the pinion's teeth inside the rack report E301 (game-module). The fix adds rack entries (travel direction, toothed face, tooth tip and root), a rack case in `_mesh` that couples the pinion's turn to the rack's travel through the existing velocity row (`mechanism.py:451`), kinematics support, and guards in the backlash, force and off-center gear checks. The simulation then needs a matching slide-to-hinge coupling in `physics/world.py`, which skips meshes that aren't between two turning joints (`world.py:525`). The rack's pitch line comes from one transcription, so the accepted distance band is an estimate.

## 6. Faster simulation

The ADB alone costs 0.24 s of CPU per simulated second in `MujocoWorld`, and 0.19 s of that is `mj_step`. It has 123 bodies, 131 degrees of freedom, 250 equality constraints and about 770 constraint rows per step, because 105 of its bodies are idle. Folding the 101 idle bodies whose joints all go to one other body gives 30 degrees of freedom, 8 equality constraints and 44 rows, and 0.079 s per simulated second. The 1 m drive ends at 995.8 mm instead of 998.4 mm. Changing the time step, cone type, impratio or solver after the fold gave nothing more.

After the fold, Python takes most of the time:
- `poses` makes 18,573 `np.linalg.inv` calls in 5 s.
- `motor_angle` and `_motor_limits` run 4000 times per simulated second.
- `FieldWorld._substep` scans contacts after every 1 ms substep.

The change:
1. Fold idle bodies in `mechanism_xml` behind `BuildOptions.fold_idle`. A body whose joints go to several groups (4 joiner pins on the ADB) goes to its first neighbor, and its other joints become hinges or loop constraints between the host and the other body. Folded parts keep their own pose through a `body_id(g)` lookup, so `part_poses()` still reports every part.
2. Compute `poses` for all bodies at once, cache motor limits and joint addresses, and scan contacts once per tick.
3. Turn on MuJoCo sleep for `FieldWorld`, which lets resting mission models and pieces skip computation. The robot never sleeps because its motors keep it awake. Sleep breaks exact replay as it stands: the first run after building a world ends 1.9 mm away from later runs with the same seed. Creating a fresh `MjData` in `reset` fixes that. Results with sleep differ from results without it, so the setting is fixed per world and reported in `drawn_values()`.
4. Add `physics/bench.py`, which reports build time, model size, CPU per simulated second split into MuJoCo and Python, and the 1 m distance. It covers the compact base, the ADB, the ADB with a basket, the ADB with a basket on a 20-model field, and the BIOGLOW field.

The other planning pass measured a 20-model field with 13 Dual Lock models and 7 loose pieces. With Dual Lock models welded, as now, the field runs 1.2 to 1.6 times faster than real time; with idle bodies folded and sleep on, 3.8 to 4.5 times. When Dual Lock models become free bodies held by a weld (step 9), the field drops to 0.3 to 0.4 times real time without the fold and runs at 1.66 times real time with it.

Tests:
- The folded ADB has at most 32 degrees of freedom.
- Folded parts match their host within 1e-9.
- Folded and unfolded runs end within 3 mm over 1 m.
- With sleep on, a replay matches within 0.01 mm after a rebuild.
- A crate that has slept for 2 s moves when pushed.
- A slow speed test: the ADB alone runs at 0.10 s per simulated second or less, and the ADB with a basket on the 20-model field at 0.33 s or less.

`pyproject.toml` asks for `mujoco>=3.3`, and sleep needs a newer release (4.0.1 is installed).

## 7. Cache for the analyzed mechanism

Done on November 26, 2026. `robotbench validate` on the ADB takes 27 s the first time and 1.2 s after that, most of it starting Python and the catalog. A hit reads the 0.44 MB entry in 10 ms. The parser already kept every imported file's path and text in `Document.deps`, and the cache stores their hashes. Vectorizing `_mj` and caching hull volumes had already landed with step 6, so this step left `physics/world.py` alone. `physics.field` and the studio still call `load`; the docstring of `tdl/cache.py` says how to switch them to `load_analyzed`.

A new `tdl/cache.py` stores the analyzed mechanism, with its assembly, as a pickle (0.38 MB for the ADB, written in 11 ms and read in 8 ms). The key is a SHA-256 over:
- a format number,
- the source of `robotbench/tdl`, `solve`, `parts` and the LDraw flattener,
- the catalog, override and gear data,
- the generated part sidecars,
- the LDraw library stamp,
- the numpy and SciPy versions,
- the main file's path and bytes.

`parse_text` records the path and hash of every imported file, and a lookup rehashes them, so editing any imported file misses the cache. Writes go through a temporary file and `os.replace`. `ROBOTBENCH_NO_CACHE=1` turns it off, and entries older than 30 days are pruned. `load()` keeps its meaning; the CLI, `FieldWorld` and the test runner call `load_analyzed()`.

Building a `FieldWorld` on the ADB took 7.3 s, of which `_part_inertia` is 3.7 s. 2.3 s of that comes from 699,198 calls to the per-vertex `_mj` conversion (`physics/world.py:125`, `:182`). Vectorizing `_mj` and caching each part's hull volume belong with this step.

Tests:
- A cache hit returns the same diagnostics, matrices and degrees of freedom as a fresh load.
- Editing an imported file, the data or the code misses the cache.
- A corrupt entry is rewritten.
- 4 processes writing one key raise no errors.

Pickle runs code when it loads, which is acceptable for a cache folder the user owns.

## 8. Several collision shapes per attachment body

Done on November 26, 2026, in `physics/collision.py`. A 5x7 frame gives 4 hulls, a 3x5 L-beam 2 and a 15-long beam 1, and the middle of the frame's opening is outside every hull. The test basket's arm body is 29% full and gets 16 hulls, the cap; the chassis is 45% full and keeps one. The basket arm has 23 contact pairs with the chassis. Driven down at 300 deg/s, it turns 39° and stops on the chassis with the front motor at its 0.18 N·m stall limit and 0.02 mm of overlap. With those pairs switched off it turns 58°, until the basket meets the mat. A loose cube carried 113 mm above the mat drops out of the tipped basket at (1654, 443), inside the target area. The environment's shapes go in a `collision:` block of a model in the new `physics.yaml`, because environment.yaml's format is closed. On the benchmark, building the ADB on the test field takes 2.3 to 3.6 s instead of 1.9 s, and the BIOGLOW field 37 s instead of 26 s, mostly the split of its models' frames; the split pieces are cached per part on disk. Running cost didn't change: the ADB with the basket ran at 0.065 s per simulated second split and 0.086 s unsplit, and BIOGLOW at 0.144 s against 0.148 s, all within the load noise.

`mechanism_xml` gives each rigid body one convex hull (`physics/world.py:429-438`, at most 48 vertices). An attachment's hull is mostly empty space. The lift arm's arm body has 11 parts, its hull is 274 cm³, and its parts add up to 46 cm³. The m02 basket's 19-part body is 11% full. A loose piece can't sit in a basket whose opening is solid, so the "Carry" and "Snag" checks can't pass.

The plan splits by LEGO part, which needs no new library and gives the same result on every build:
1. Straight beams and axles are already convex. Frames, L-beams and bent beams are split along their holes and merged while each merged hull stays within 1.15 times the volume of its pieces, so a 5x7 frame becomes 4 sides and an L-beam 2 legs. Results are cached per catalog part.
2. A body is split only when it is less than 30% full. The arm and the m03 push frame are split; the chassis (45%) and blocks keep one hull. Each body is capped at 16 hulls, and the pair that wastes the least volume is merged first.
3. A `<model>.collision.yaml` file next to a TDL file, or a `collision:` block in an environment, can name shapes by hand: hull, split or none per part, or a box, capsule or sphere placed by the part's connectors.
4. Arm-to-chassis contact uses explicit contact pairs. MuJoCo already filters parent-child pairs, and every moving robot body is a child of the chassis, so enabling self-collision bits adds no contacts. At build time each motor-driven arm is turned through 360° in 5° steps, and the arm-to-chassis part pairs that come within 5 mm at some angle, without overlapping at the build angle, become pairs.

Splitting every robot body cost 47% more time per simulated second (724 ms against 492 ms on the test field at top speed), which is why only hollow bodies are split.

Test models, built from Technic parts in `tests/data/`:
- a basket attachment on a 36-tooth gear driven by the ADB's front motor
- a robot file that imports the ADB and the basket

Tests:
- A 5x7 frame gives 4 hulls, an L-beam 2 and a 15-long beam 1.
- A point inside the frame's opening lies outside every hull.
- The test arm driven into the chassis stops with its motor at the stall limit and less than 1 mm of overlap.
- A loose cube carried in the basket and tipped over the target area ends inside it.

## 9. Simulator slice 2

Done on November 26, 2026, in `physics/fieldevents.py`, `physics/fieldmodels.py` and `physics/field.py`, with the test field `tests/data/environments/test-field-2` and its `physics.yaml`. Every check below passes in `tests/test_field_slice2.py`. A 5 N push on the Dual Lock block reads 5.0 N after the filter and the block stays within 0.1 mm; a 12 N push lets it go at a filtered 10.5 N, over its 10 N limit. The ADB at 200 deg/s into the block peaks at 12.6 N and pulls it loose. The latch gate stays within 5° of shut under 0.8 times its 0.05 N·m detent and opens under 1.2 times it. With a 50 g load, the basket arm overshoots its target by 3.3° with no backlash and 6.4° with 0.3 mm per mesh, and settles 2.3° from the target, inside its 2.9° of play. Reversing at 1000 deg/s jolts the hub 4.0 m/s² with no backlash, 6.1 with 0.1 mm and 6.6 with 0.6 mm, measured over 10 ms. The jolt doesn't grow steadily between close gap sizes, because the teeth rattle at 0.3 restitution; with restitution 0 it grows from 6.0 to 6.4 m/s² over gaps from 0.05 to 0.6 mm.

Changes from the plan. The contact events read the contacts after every substep, so a hit shorter than a tick still counts and its peak force is the largest of any substep; the other events are checked once per tick. A held model doesn't touch the mat while it is held, so its weld carries its whole weight and the weight is taken off the weld force exactly. The weld is anchored on the mat under the model's center of mass. Joint settings, holds, springs, dock releases and collision shapes live in `physics.yaml` next to environment.yaml. Watched conditions are checked every 25 ticks by default, because each check works out a whole FieldState; `watch(every_ticks=...)` changes that. `field_state()` on BIOGLOW takes 0.03 to 0.05 s instead of 0.23 s, from a faster outline for the area tests. After the Dual Lock change, the BIOGLOW benchmark runs at 0.355 s per simulated second with the watch on and about 0.21 s with it off, against 0.144 s before slice 2, so the field stays 2.8 times faster than real time.

Slice 2 covers SIM-7 to SIM-13, SIM-31 to SIM-34, SIM-37 and SIM-44 to SIM-49 in `docs/simulator-requirements.md`. Each mechanism was checked in MuJoCo 4.0.1:
- A weld anchored at a model's footprint reads a 5 N push back as exactly −5 N.
- A joint limit reports the torque it applies.
- A spatial tendon with `springlength="0 L"` pulls only when stretched, as a rubber band does.

Dual Lock (SIM-8): each Dual Lock model gets a free joint held by a weld. Its constraint force is low-pass filtered with a 10 ms time constant, because a hit at top speed gives a 38.7 N peak over 1 ms but only 3.5 N averaged over 20 ms. Above the model's force or torque limit, the weld turns off and a release event is logged. The limits are ranges with a default and a measurement method, like the friction values.

Mission model joints (SIM-7) take their range, damping, friction, return spring and detent from the environment. A detent is a sawtooth torque that resists turning until the push on it passes a set torque, and it logs a latch event when it lets go. Rubber bands (SIM-10) are spatial tendons. A dock (SIM-9) uses the Dual Lock hold with a release lever.

Events (SIM-47) come from the contact arrays each substep:
- A contact event closes after 50 ms without contact and records its start, end, the two bodies and the peak force.
- A stuck event fires when the drive motors turn more than 90° in 1 s while the hub moves less than 5 mm.
- A tip event fires when the hub tilts past 45°.
- A wheel-lift event fires when a tire is off the floor for more than 50 ms.
- A snag event fires when a non-drive motor sits at its limit at under 10% of its reference speed for more than 200 ms while its body touches a model.

`state()` gains contacts, owners with their kind and how far they moved, home, and the backlash jerk (SIM-49). The field state can be exported and imported between runs (SIM-37). All of it stays plain physics-side data, which the adapter to the app's `FieldState` and `FieldEvent` maps.

The work goes in this order. Each item lands with the pass checks named after it.
1. The step 6 speed work.
2. Contacts and the contact, stuck and tip events: the Stuck, and Climb and tip checks.
3. Dual Lock: the Dual Lock and Wrong model checks.
4. Joints and detents: the Hinged model check and a latch that stays shut at 0.8 times its torque and opens at 1.2.
5. Springs and docks.
6. Equipment, team pieces, and field state export: the Equipment left behind check.
7. Snags: the Snag check, which needs step 8.
8. Watched conditions and home.
9. Backlash jerk: the Arm overshoot, Reverse jerk and No backlash checks.

Test models, all built from Technic parts:
- a hinged lever
- a latch gate
- a Dual Lock block
- a low step for the climb test
- a second test environment that holds their joint, hold and spring settings

## 10. Calibration kit for a real robot

Done on November 26, 2026, in `physics/calibrate.py`, with `Realism.to_dict` and `from_dict` and the command `python -m robotbench.physics.calibrate program|fit`. On the compact base, results simulated with grip 0.7, radius scale 0.985 and turning friction 0.004 fit back to 0.7000, 0.98505 and 0.004003, with 13 simulated tests in 8.4 s of CPU time. The fast drive then differs from its simulation by less than 0.001 mm. On the gearbox example, an arm play simulated at 0.25 mm of backlash fits back to 0.25 mm. These parts differ from the plan.
- The spin has three tries, and a simulated spin is the mean of 12 spins with the tire grip spread over 1% either way. One simulated spin changes by up to 0.5° between two nearly equal settings, because each tire's contact with the floor switches between one and two points as the robot leans, and that alone moved the fitted turning friction by 4%.
- Backlash comes from the arm's play while the motor holds: you push the arm's tip gently up and down and measure the angle between its two stops. An arm lifted against gravity rests on the same tooth face the whole way, so its hold error doesn't show the backlash. The simulation pushes the arm 0.01 N m each way with gravity off.
- The tilt angle sets the tire grip through the caster's share of the weight, taken from the simulated contact forces, because the caster slides at 0.1.
- The top-speed run lifts the wheels off the table and prints each motor's speed over the last 0.5 s.
- The arm drop is printed and recorded but not fitted, because the simulated hub keeps driving a coasting motor along its slowing speed profile.
- The spin also sets the gyro scale, the still test the gyro bias, and the reflection readings the room-light offset and the reflection noise.

`physics/calibrate.py` writes a SPIKE Python program for a given robot, with ports, wheel diameter and wheel spacing filled in, and fits the simulation to what that program measures on the real robot. The program uses only what the runner supports, and each test waits for a press of the hub's left button. The tests:
- Drive 1 m at 250 and 750 deg/s, three tries each.
- Spin 360° at 300 deg/s.
- Run 1 s at top speed.
- Raise an arm 90°, hold it, then let it drop.
- Raise a tilt board until the robot slides, ten tries.
- Stand still for 60 s and read the yaw.
- Take 100 reflection readings each on white and black.

You enter the results in a short YAML file. The fit sets one value at a time, with 6 to 8 simulations each:
1. Tire grip comes from the tilt angle directly.
2. Wheel radius scale comes from the slow drive.
3. Motor speed scale comes from the top-speed run.
4. Tire turning friction comes from the spin.
5. Backlash comes from the arm hold error.

The fast drive is only compared, not fitted. The gyro and color results go to step 11's settings. `Realism` gains `to_dict` and `from_dict` so a fit can be saved and loaded.

The fit test builds a measured file from known values (grip 0.7, radius scale 0.985, turning friction 0.004). It checks that the fit recovers each value within 2% in under 60 s of CPU time.

## 11. Gyro error and sensor noise

Done on November 26, 2026. 60 s standing still reads 2.4° of yaw at 0.04 deg/s and exactly 0 with the defaults. A spin with a 1.01 scale reads 3.4° more than the 340° the robot turns. Reflection reads with 1 point of noise stay whole numbers from 0 to 100 and average within 0.4 of the true value plus the offset. The same seed gives the same reads, and two reads in one tick agree. `field.SENSOR_ERRORS` holds the small and large settings of the table below, and the research notes have the method and sources. The hub's `SensorModel` keys its noise on the seed, a stream (the yaw rate, a reflection port or a distance port) and the tick. `VirtualHub(seed=...)` sets the seed; without it the hub uses the world's `seed`. `Environment.read(..., "distance_mm")` gives the true distance before the range limits, so the bias can move a reading in or out of range. Every existing test passes with the defaults.

`tilt_angles` (`spike/hub.py:334-352`) is the true hub pose rounded to tenths of a degree. `angular_velocity()` returns zero, and reflection and distance are exact. Motor positions are already whole degrees.

New `Realism` fields, all ideal by default so existing tests don't change:
- gyro bias, scale error and noise
- reflection noise and room-light offset
- distance noise and bias

`RandomChanges` draws them from a second generator seeded from the reset seed, so the values drawn today don't move, and reports them in `drawn_values()`. The hub integrates the gyro error each tick and adds it to `tilt_angles`. `angular_velocity` returns the hub body's real angular velocity with the error applied. Reflection and distance noise come from a generator keyed on the seed and the tick, so two reads in one tick return the same value, as a 100 Hz sensor would.

| Effect | Small setting | Large setting | Basis |
|---|---|---|---|
| Gyro bias after calibration | ±0.04 deg/s, about 2.4° per minute | ±0.1 deg/s | LSM6DS3 datasheet temperature change of 0.05 dps per °C; a Pybricks user measured an offset that moved from 0.98 to 0.94 deg/s in 5 minutes |
| Gyro scale error | ±0.5% | ±1%, 3.6° per turn | Pybricks says each hub reports a slightly different full turn |
| Reflection noise | ±1 point | | No published figure; the calibration kit measures it |
| Room-light offset | ±3 points | ±10 points | Same as `testing/changes.py` |
| Distance error | bias ±5 mm, noise 3 mm | bias ±20 mm | Distance sensor fact sheet: ±20 mm over 50 to 2000 mm |

Tests:
- A robot standing still for 60 s with a 0.04 deg/s bias reads 2.4° ± 0.2 of yaw. With the defaults it reads exactly 0.
- A 360° spin with a 1.01 scale reads 3.6° ± 0.3 too far.
- Reflection reads stay whole numbers from 0 to 100 around the true value plus the offset.
- The same seed gives the same read sequence.

The test runner's adapter, owned by the app session, has to pass the seed and the drawn values through to the hub.

## Decisions

Sri made these on November 25, 2026:

- Stuck detection in step 9 also requires a heading change under 5°, so a spin turn in place isn't reported as stuck. A robot pinned at one corner and pivoting against a wall isn't reported either.
- `pyproject.toml` raises the MuJoCo minimum to 4.0 for sleep in step 6.
- Step 3 adds `threadpoolctl` and limits BLAS to one thread inside the solver.
- The "One wheel slips more" check runs at 10000 deg/s² acceleration after step 2, where a tire at 75% grip turns the robot measurably over 1 m.

## Work for other sessions

- The library session fixed the importer bugs that produced the hanging file's primitives and is re-importing `examples/library/`. The fix is uncommitted.
- The app session's test-runner adapter passes the seed and drawn sensor values to the hub (step 11). Step 11 is done on the physics side. The adapter in `testing/world.py` still has to pass the run seed to `VirtualHub(seed=...)` or `FieldWorld.reset`, set `light_offset` from Different room light (as `Realism(light_offset=...)` in `build` and as a drawn value in `field_values`), and add `room_light` to `SUPPORTED` and `FIELD_SUPPORTED`. This session is already writing the adapter from `FieldWorld.state()` to `FieldState` and the merged BIOGLOW field.

## After the plan

### Loose bodies split from held models

Done on November 26, 2026. physics.yaml's `loose_bodies` names bodies of held models that sit on the model without being fastened. BIOGLOW lists nine: `m01.scan-marker`, `m02.seed-1` to `seed-3`, `m04.leaf-1`, `m04.leaf-2`, `m04.katydid`, `tree.seed` and `m11.seed`. Each one becomes a free body with every body group that holds one of its parts, and the rest of the model stays held. If a loose body takes the model's root group, the rest of the model gets a new root. The part ids come from environment.yaml's `bodies` when the world is built, so a body with an empty list stays part of its model. Today only `m01.scan-marker` has parts there. `tests/test_field_loose.py` puts the lists from `examples/fll/bioglow/field/pending-bodies.json` into a loaded copy of the environment.

Convex hulls of parts that sit on each other overlap: a tile's hull fills its stud's space, and a pin's hull lies inside its beam. `collision.separate` cuts each loose body's hulls back to the face plane that removes the least, and drops a piece thinner than 0.5 mm after the cut. Free bodies alone weren't enough. Seeds 2 and 3 fell 104 and 111 mm at the start, the tree seed 163 mm and the M11 seed 73 mm, because they hang on pegs that convex hulls can't hold. Each loose body therefore gets a grip, a weld to the body it rests on that lets go above 1 N or 0.02 N·m, filtered like a Dual Lock hold (`physics.fieldmodels`). The leaves and the katydid have `grip: none` and rest by their weight. A cut that left 0.02 mm of overlap pushed against the grip with 1 N while nothing touched the seed. Gripped bodies are therefore cut to touch with no overlap, and ungripped ones keep 0.02 mm.

On BIOGLOW at reset, each loose body touches its own model and nothing else. After 3 s at rest none moves more than 0.1 mm, and the untouched field scores M10 20 and nothing else. The compact robot driving east along the stalk's south side at 200 deg/s knocks seed 1 off with its wheel. The seed lands clear of the stalk, M02 scores 10, and M02 stays on its Dual Lock. Driven north into the seed, the robot knocks it off its grip, but the seed falls against the stalk's foot and still touches it. Test field 2 has a Dual Lock perch with a gripped cap for the fast tests.

`loose_bodies()` lists the names. `pose_of`, `move_body` and `remove_body` take them, `owner_names()` ends with them, and FieldStates report them with kind "piece". A loose body's pose is the middle of its footprint and its model's heading. `move_body` keeps its height on the model, and moving a model carries its loose bodies. `state()["owners"]` gives each loose body's `gripped`. A grip that lets go logs no event.

### M01 drone pulled off its Dual Lock

Done on November 26, 2026. The run was reproduced on a new BIOGLOW starting project: the Advanced Driving Base with the push bar of "M01 push bar", placed with `field.start_from_mat` and `origin_pose`. Before the change the model let go at 1.13 s with 4.35 N and 0.74 N·m filtered, over the 0.5 N·m limit.

The bar never reaches the part environment.yaml calls the scan marker. `m01.scan-marker` lists `tile_1x1_round_3`, which the import places 11 mm above the mat, tilted 12°, more than 50 mm from every other M01 part and about 450 mm east of where the bar meets the model. The bar meets group 0, the red sled at the model's west end: `p3032_1`, two `p3039`, `brick_2x2_1`, two `p3700`, two `p3001`, four round-bottom `p2654a`, `p3010_1` and `p87079_1`. The sled is 29 mm tall, and the handout's bar runs about 32 mm up with a block under its tip to catch it, so the hit is right and only the label is wrong. The sled holds the TDL anchor part, so it was the model's root, and environment.yaml gives it no body of its own, so it reads as `m01.base`.

The sled is joined to the drone, and the drone to the plate at the east end, by four 32-long axles on pins. environment.yaml names no M01 joints, so all of it was one rigid 580 mm body, and the push on the sled reached the weld. The weld was anchored under the whole model's center of mass, not under a Dual Lock patch, while the research notes define the release torque about the patch's middle. Making the sled a loose body didn't help either. The grip let go, and the free sled then drove into the rigid axles, which pulled the model loose at 1.14 s with 0.63 N·m.

The fix has four parts:
- physics.yaml gives a model `moving:` parts, whose joints are kept without a reading. M01 lists its four axles.
- `hold: {part: ...}` names the part the Dual Lock holds, which becomes the model's root. M01 names `p11213_1`, the plate at the east end where the far axles hinge.
- The weld is anchored under the root body's own center of mass. For a model with no moving parts this is the same point as before.
- Only a held model's root body lets go of the mat. Parts that turn on it rest on the mat.

With the fix, the same push slides the sled 422 mm east, the drone rises 239 mm, and the plate moves less than 0.001 mm. The bar's first hit, off the sled's middle, still reaches the plate through the two parallel axles as a twist of 0.91 N·m after the 10 ms filter, with or without sleep and with ideal or default realism. The default of 0.5 N·m is a guess from the research notes, whose range of 0.2 to 1.0 N·m has never been measured, so M01's hold gets `torque_nm: 1.5`. A model held by several Dual Lock squares should hold more torque than one held by a single square. The repository has no square count or positions per model, so the limit doesn't scale yet. Sri kept 1.5 N·m on November 26, 2026, until a Dual Lock square is measured with the tilt-board method in `docs/research/backlash-slip-flex.md`. M01 still scores 0, because `m01.drone` claims every unnamed group below it in the joint tree, the sled on the mat included.

### Field build time

Done on November 26, 2026. Field models and equipment load through `tdl.cache.load_analyzed`. `physics.fieldcache` keeps each model's MJCF pieces, hulls, area outlines and footprint, and the robot's, as a pickle in `<cache>/field-models`. The key is the model file's analyzed-model key, the hash of every file it imports, the source of `world.py`, `collision.py` and `fieldcache.py`, the build options without the root pose, the realism settings, and the mechanism's root and joints. The root pose goes in after the lookup. A second build of an unchanged field loads no part meshes for its models.

`python -m robotbench.physics.bench --build` times each field case in a new process. The first build runs with `ROBOTBENCH_NO_CACHE=1`, and the second runs with the caches filled:

| Case | First build | Second build |
|---|---|---|
| adb-test-field | 2.2 s | 0.3 s |
| adb-basket | 4.0 s | 0.4 s |
| adb-bioglow | 39.5 s | 0.9 s |

In a profiled second BIOGLOW build of 1.3 s, compiling the MuJoCo model three times takes 0.25 s and reading the pickles 0.13 s. Nothing else takes more than 0.1 s. The first build still reads the per-part hole splits from the collision cache, which `ROBOTBENCH_NO_CACHE` doesn't turn off.

### Work for the Bioglow and app sessions

- Bioglow: move the part lists of `pending-bodies.json` into environment.yaml's `bodies`. `m11` has no `seed` body yet, so `m11.seed` needs a new entry.
- Bioglow: `m01.scan-marker` should list the red sled's parts with `pin_1` and `pin_2`, not `tile_1x1_round_3`. The sled is pinned to the axles, so once it has a body, take `m01.scan-marker` out of physics.yaml's `loose_bodies`. Otherwise the sled comes away from its axles and the drone no longer rises. A body for the four axles keeps `m01.drone` to the drone's own parts, so "Drone no longer touching the mat" can pass.
- App: `matchrun._referee_takes` treats a body as loose only when its model is loose or let go. Treat every name in `FieldWorld.loose_bodies()` as loose too. The referee setup already works, because `owner_names()` includes the loose bodies, so `pose_of(name)` turns a piece about its own middle.

### Open calibration item: the M01 sled follows the push bar back

In FieldWorld, the M01 push-bar route (examples/fll/bioglow/handouts, commit 0ce69e9) pushes the red sled east and lifts the drone. When the robot then backs up 30 mm, the sled comes back 30 mm with it (from 1019 to 989 mm) and stays against the bar, so the next left turn stalls at 2 to 6 degrees and M01 scores 0. In the team video (iFuf68nOwbY) the robot turns left right after the push and the marker stays where the push left it. The difference comes from two values nobody has measured: the sled's friction on the mat, and how far the lifted drone's weight pulls the sled back through the four cables. Settle it on a real table. Push the sled with a ruler until the drone lifts, pull the ruler back 3 cm, and note whether the sled stays. Then set the sled's friction or the cable geometry so FieldWorld does the same.
