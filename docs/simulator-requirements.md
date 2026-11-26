# Simulator requirements for FLL fields

These requirements are for the MuJoCo simulation in `src/robotbench/physics/world.py`. They come from the virtual SPIKE Prime app plan in `docs/virtual-environment.md` and the UX spec in `docs/ux/studio-ux.md`. The app needs the simulation to run a SPIKE Prime robot with its attachments on an FLL Challenge field, with the mission models, game pieces and table walls, and to score the result. The app also needs the random changes from the Testing section of the plan, so students can see whether a robot and its program still work when conditions at the table differ.

Requirement IDs (SIM-1 and so on) are for tracking. "Must" items block milestone M15 or M16 in the plan. "Should" items can follow.

## What the simulation does now

Checked against the code on November 25, 2026.

| Area | Now |
|---|---|
| Bodies | One MuJoCo body per rigid body of the mechanism, masses from part hulls at ABS density with a 0.35 fill factor, measured masses for electronics |
| Contact | Only tires, caster balls and a 5 m floor plane collide |
| Joints | Hinges and slides from the joint graph, loops closed with `connect` equalities, gear meshes as joint equalities with optional backlash |
| Motors | Torque actuators with a PD controller per 10 ms hub tick and a straight torque-speed limit from the LEGO fact sheets. The small motor isn't in the `MOTOR` table |
| Realism | One `Realism` object with `backlash_mm`, `tire_mu` and `caster_mu` for the whole robot |
| Sensors | Color sensor samples a mat image under a single downward ray. Distance sensor casts one ray. Force sensor always reads 0 |
| Time step | 1 ms physics steps inside each 10 ms hub tick |

## World and field

SIM-1 (must). Build a world from a robot assembly and an environment folder. The environment gives the table's inside size, wall height and thickness, the mat size and offset, the mat image, the mission model TDL files with their poses and mounts, the loose game pieces, and the home and launch areas. The format is in the "FLL environments" section of the plan.

SIM-2 (must). Make the border walls solid, so a robot that drives into a wall stops or turns against it. Teams square their robots against the walls, so a wall push has to behave like the real one.

SIM-50 (must). Make the border walls wooden boards with their own friction against plastic and against rubber, stored as ranges like SIM-6. Some robots and attachments slide along a wall to line up or to reach a mission, so a robot that meets a wall at a small angle has to turn parallel to it and slide along it, and a tire or guide wheel that rubs the wall has to drag the way rubber on wood does.

SIM-3 (must). Keep the mat as the floor, with its printed size and offset from the walls, and with the mat image available for the color sensor.

## Contact

SIM-4 (must). Give collision geometry to attachments, every mission model body, loose game pieces, team-built pieces and the walls. Use one convex hull per rigid body, built from a simplified mesh. Where a hull fills an opening that matters, such as a basket, a hook or a fork, the body needs several hulls or primitive shapes, and the environment or attachment file can name them.

SIM-5 (must). Keep contact off between parts of the same rigid body and between bodies joined by a joint, as it is now.

SIM-6 (must). Store friction for plastic on mat, plastic on plastic, rubber on mat and rubber on plastic as ranges, with a default value inside each range. The values are unmeasured, so record them with a measurement method in `docs/research/backlash-slip-flex.md`.

## Unplanned contact

A robot that goes off course, or runs a program with a mistake in it, hits things it wasn't meant to touch. It drives into a mission model on the way to another one, catches an attachment on a model, climbs onto a model's base and tips, or wedges itself between a model and a wall. The random changes push many test runs off course, so these collisions happen often in tests, and the simulation has to keep behaving like a real table when they do.

SIM-42 (must). Give every mission model, piece, wall and attachment its collision geometry all the time, not only near the mission a run is aiming for, so a robot that hits the wrong model is stopped, pushed off line or turned by it.

SIM-43 (must). Stay stable in a hard collision. A robot driving at its motors' top speed into a mission model, a wall or a corner between the two must not pass through it, launch into the air, or make the simulation fail, and parts in contact must not overlap by more than 1 mm.

SIM-44 (must). Let a collision change the field the way it would on a real table. A model hit hard enough comes loose from its Dual Lock, a hinged part swings, a latch can trip, and loose pieces scatter. The scoring then counts the field as it ends up, so a bumped model that is no longer in its starting position loses the points that depend on it.

SIM-45 (must). Let the robot tip, climb, get stuck and wedge. A wheel can ride up onto a model's base and lift off the mat, the robot can tip over, and a robot pushing against a model or a wall with its wheels still turning stays where it is while its tires slip and its motors reach their torque limit.

SIM-46 (must). Let attachments snag. An arm or fork can catch on a model, hold the robot back, or bend the robot's heading, and a motor driving that attachment stalls at its torque limit when it can't move.

SIM-47 (must). Report each unplanned contact as an event with the time, the mission model or wall that was hit, the part of the robot that hit it, and the peak force. Report a robot as stuck when its drive motors turn for more than 1 second while the hub moves less than 5 mm, and report a tip when the hub tilts past 45 degrees. The app shows these on the run timeline and the match result, for example "Hit M07 Humongous Fungus at 12.4 s" or "Stuck against the wall from 18.0 s".

SIM-48 (should). Keep the cost of contact low enough that a run full of collisions doesn't fall far below the speed in SIM-41. If it has to, the world can use finer time steps only while a hard contact is happening.

## Mission models

SIM-7 (must). Simulate mission model joints the way the real models move: hinges, slides, levers that stop at a limit, parts that fall back under gravity, and latches that hold at a detent until pushed past a set torque.

SIM-8 (must). Hold a model with a `dual-lock` mount to the mat until the force or torque on it passes a set limit, then let it move as a free body. A robot that rams a model can pull it loose the way it does on a real table.

SIM-9 (must). Seat a `dock` model on its dock with a latch the robot can release, as BIOGLOW Update 02 allows for M13 to M15. The match setup chooses which model goes on each dock.

SIM-10 (should). Replace each rubber band in a mission model with a spring of the same rest length and a stiffness set in the model file, because rubber bands are out of scope for placement in `PLAN.md`.

## Game pieces and equipment

SIM-11 (must). Simulate loose game pieces as free bodies with mass from their parts, so an attachment can push, lift and carry them and a basket can hold them.

SIM-12 (must). Turn equipment the robot releases on the field into a free body that keeps its identity as equipment, because the No Equipment Constraint asks whether a mission model touches equipment at the end of the match.

SIM-13 (must). Load team-built scoring pieces, such as the BIOGLOW M13 keystone species, from the project's pieces folder, and place them where the match setup says.

## Sensors

SIM-14 (must). Read the color sensor from the mat image under the sensor, or from the color of a mission model or piece the sensor sees, with the reflection and color values the SPIKE API returns.

SIM-15 (must). Cast about 9 rays across the distance sensor's ±35 degree cone and return the nearest hit between 50 and 2000 mm against walls, mission models, pieces and other robots' bodies.

SIM-16 (must). Make the force sensor plunger a slide joint with a spring, and read force from its compression, scaled so 10 N reads 100. A student must also be able to press it by clicking during a run, as a force set from outside the simulation.

SIM-17 (must). Read the hub's tilt and yaw from the hub body, so a gyro program sees the table tilt and the robot's turns.

## Random changes

The plan's Testing section names twelve random changes with values for "A little" and "A lot". The simulation has to accept each one as a setting when a world is built or reset.

| ID | Change in the app | What the simulation needs |
|---|---|---|
| SIM-18 (must) | Start position a bit off | An offset in x, y and heading applied to the robot's start position |
| SIM-19 (must) | Mission models moved a bit | An offset in x, y and heading for each mission model at reset |
| SIM-20 (must) | Dusty wheels | A scale on the friction of every tire |
| SIM-21 (must) | One wheel slips more | A separate friction value for each tire. Today `tire_mu` is one value for all tires |
| SIM-22 (should) | Dusty mat | Mat friction that differs in patches, for example a floor split into 100 mm tiles with their own friction |
| SIM-23 (should) | Bumpy mat | Waves in the mat surface, as a height field with a set wave height |
| SIM-24 (must) | Table not level | A tilt of the gravity vector by a set angle in a random direction |
| SIM-25 (must) | Low battery | A scale on each motor's stall torque and no-load speed |
| SIM-26 (must) | Wobbly gears | A backlash value per gear mesh, drawn from a range. Today `backlash_mm` is one value for all meshes |
| SIM-27 (must) | Worn tires | A scale on each wheel's radius |
| SIM-28 (should) | Different room light | An offset added to color sensor reflection and RGB readings |
| SIM-29 (should) | Bendy beams | Flex in long beams and axles, from the M12 flex work |

SIM-30 (must). Draw every random value from one seed given at reset, and report the values drawn, so the app can save them with a run and replay a failing run exactly.

## State, events and scoring

SIM-31 (must). Report at every hub tick the angle of each mission model joint, the pose of each body, whether each body is completely inside, partly inside or outside each area, and which bodies touch the robot or its equipment.

SIM-32 (must). Keep an event log of the conditions the scoring asks about during the match, because some missions score something that happened at any time, such as the BIOGLOW M04 bonus after Update 01. The scoring code tells the world which conditions to watch.

SIM-33 (must). Report whether the robot and everything it touches are completely inside home, and which home section, because a run ends there and the match rules depend on the section.

SIM-34 (must). Report whether the robot has tipped over, using the hub's tilt.

## Reset, repeat and replay

SIM-35 (must). Reset the field to its start state with a chosen referee setup, dock choice, environment variant and random-change settings, in under 1 second for a full field.

SIM-36 (must). Give the same result for the same inputs and seed on the same machine, so a test run replays exactly.

SIM-37 (must). Keep field state between runs of one match, so a model moved in run 1 stays moved in run 2, while the robot is lifted and set at its next start position with its next attachments.

## Interface to the app

SIM-38 (must). Keep the hub interface the app uses now: `step(dt, refs)` advances one hub tick with motor references, `motor_angle` reads a motor, and the sensor reads go through `Environment.read`. Add these for the app:

```python
world = FieldWorld(robot, environment, match_setup, random_changes, seed)
world.reset(seed=..., referee_setup=..., docks=..., variant=..., random_changes=...)
world.step(0.01, refs)          # one 10 ms hub tick
world.poses()                   # transform per part instance, for the browser view
world.state()                   # joints, bodies, areas, contacts, home, tipped
world.events()                  # condition events since the last call
world.drawn_values()            # the random values this reset drew
world.place_robot(pose, attachments)   # between runs of a match
world.press_force_sensor(port, newtons)
```

The names are a proposal. The app needs the behavior, and the physics session decides the names.

SIM-39 (must). Run each world in its own process with no shared global state, so the test runner can run one world per CPU core.

## Speed

SIM-40 (must). Measure the time per simulated second for the compact driving base alone, the Advanced Driving Base with the BIOGLOW lift arm alone, and the same robot on a full BIOGLOW field, and record the numbers in the plan.

SIM-41 (must). Run a full field with about 20 mission models and a robot with attachments at no slower than real time on this machine, or give the app frames fast enough to play back after running ahead. At 0.3x real time, a 21-run test of 30 s runs takes about 9 minutes on 4 workers, which the UX spec treats as the upper limit for a test a student waits for.

## Checks

| Check | Pass |
|---|---|
| Wall push | The Advanced Driving Base driven into a wall at 200 deg/s for 2 s ends square to the wall within 2 degrees |
| Wall slide | The Advanced Driving Base driven at 300 deg/s into a wall at 3 degrees ends parallel to the wall within 2 degrees, against it, and more than 1000 mm along it after 5 s |
| Hinged model | A hinged mission model turns past its scoring angle when the robot pushes it |
| Dual Lock | A Dual Lock model stays put under a 5 N push and comes loose above its set force |
| Carry | A loose piece carried in an attachment basket drops inside a target area |
| Equipment left behind | A released attachment part touching a mission model at the end is reported as equipment contact |
| Distance sensor | A wall 300 mm ahead reads between 290 and 310 mm, and a wall at 30 degrees off center is still seen |
| Force sensor | A 1 N press reads between 5 and 10 |
| One wheel slips more | With the left tire at 75% of the right tire's grip, a straight 1 m drive at 500 deg/s ends to the left of the line |
| Table not level | With a 1.5 degree tilt, a robot parked with its motors off drifts downhill or stays put according to the friction, and the hub tilt reads 15 decidegrees |
| Replay | Two runs with the same seed and inputs give the same final poses to within 0.01 mm |
| Reset | A full field resets in under 1 second |
| Wrong model | The Advanced Driving Base driven at its top speed into the side of a Dual Lock mission model stops or turns without passing through it, with no overlap over 1 mm, and the model comes loose if the force passes its set limit |
| Stuck | A robot driving into a wall for 3 s is reported as stuck within 1.5 s of hitting it, and its tires slip instead of the robot moving |
| Climb and tip | A robot driven onto a model base at an angle lifts a wheel, and a tip past 45 degrees is reported |
| Snag | An attachment arm driven into a mission model stalls at the motor's torque limit and the event names the model |

### Results on November 26, 2026

Measured with the tests in `tests/test_field.py`, `tests/test_collision.py` and `tests/test_field_slice2.py`, on `tests/data/environments/test-field` and `test-field-2`.

| Check | Result |
|---|---|
| Hinged model | The ADB driving past the test lever turns it more than 30°, and its range stops it at 100° |
| Dual Lock | 5 N reads 5.0 N and the block stays within 0.1 mm; 12 N lets it go at a filtered 10.5 N against a 10 N limit |
| Carry | A cube carried 113 mm up in the test basket drops at (1654, 443), inside the target area |
| Equipment left behind | A crate left as equipment against the Dual Lock block is a FieldState body of kind "equipment" touching `block.base`, which the No Equipment Constraint reads |
| Wrong model | At top speed the ADB stays under 1 mm of overlap with the Dual Lock barrier and the test block, and both come loose |
| Stuck | Driving into a wall is reported as stuck within 1.5 s of the first wall contact, and a spin turn in place isn't |
| Climb and tip | Driving onto the 8 mm test step at 25° lifts a wheel; a robot set on its side is reported tipped |
| Snag | The test basket lowered onto the Dual Lock block stalls at 0.18 N·m and the snag event names the block and the front motor |
| Arm overshoot | With a 50 g load: 3.3° past the target with no backlash, 6.4° with 0.3 mm per mesh, settling 2.3° from the target inside 2.9° of play |
| Reverse jerk | The hub's peak acceleration over 10 ms is 4.0 m/s² with no backlash, 6.1 with 0.1 mm and 6.6 with 0.6 mm |
| No backlash | The gears' peak angular acceleration is more than 3 times lower with no backlash than with 0.1 or 0.6 mm |

## Out of scope

Pneumatics, chains, treads, string and flexible hoses stay out of scope, as in `PLAN.md`. Cables stay hidden and don't collide.

## To do

SIM-49 (must). Simulate the jerk that backlash causes when a load's inertia crosses the gap. When a motor starts, stops or reverses, the driven side keeps moving and crosses the backlash gap freely, and the teeth then hit the other side of the gap. A heavy arm overshoots its target by up to the backlash angle and swings back, and a robot that brakes hard rocks forward on its gear train. The shock travels to the hub's accelerometer and to any piece the attachment carries.

Today each gear mesh with backlash is a tendon with a range the size of the gap. The gear turns freely inside that range, and its limit uses `solreflimit="0.002 1"`, which is stiff and critically damped. Teeth that meet therefore stop dead with no bounce, and nothing checks the size of the jerk. The work:

1. Give the tendon limit a stiffness and damping that let the teeth bounce, from a coefficient of restitution for ABS gear teeth. The value is unmeasured, so record a range and a measurement method in `docs/research/backlash-slip-flex.md`, the same as the friction ranges.
2. Keep the motor encoder on the motor side of the gap, so the hub's controller sees the motor settle while the output still swings, as on a real robot.
3. Report the peak angular acceleration across each mesh and the hub's acceleration spike in `state()`, so the app can plot them.
4. Use the per-mesh backlash values from SIM-26, so the "Wobbly gears" random change makes the jerk larger.

| Check | Pass |
|---|---|
| Arm overshoot | The BIOGLOW lift arm with a 50 g load, stopped from 500 deg/s, overshoots its target by more than the ideal gear train does and settles within the backlash angle of the target |
| Reverse jerk | A geared arm that reverses at full speed shows a hub acceleration spike when the gap closes, and the spike grows when the backlash grows |
| No backlash | With backlash set to 0, neither jerk appears |
