# Backlash, slippage and flex in Technic mechanisms

Research notes for the kinematic solver (M7) and the MuJoCo export (M10) in `PLAN.md`. November 2026.

## Recommendation

Keep M7 rigid and exact. Add one optional feature there: a per-coupling dead band (the "play operator" below), off by default, so an animation can show lost motion when a gear train reverses. The kinematic solver has no forces, so it can't decide which side of the gap a gear sits on, and backlash has nothing to act on most of the time. The clutch gear gets a rule in M7 too: when a joint downstream of a clutch hits a limit, the clutch joint absorbs the motion and the solver reports a slip instead of a locked mechanism.

In M10, model backlash with a fixed tendon per gear pair that has `limited="true"` and a range equal to the circular backlash, in place of the `polycoef` equality. That gives a true dead band with hard ends, which an equality constraint can't do. Model the clutch gear and pin friction as a hinge between the part and its axle with `frictionloss` set to the slip or friction torque, and give tires an elliptic friction cone with `impratio` 10. Leave flex out of M10, except for an option to give long drive axles a torsion spring, because the estimates below put axle twist at several degrees per stud at motor stall torque.

Put the rest (beam bending, frame compliance that lets gears separate, tooth skipping) in a later milestone, M12, along with a static check in `describe` that estimates gear separation under stall torque from beam and axle stiffness. Most of the numbers that M12 needs have never been measured for LEGO parts. Plan a short measurement campaign with a SPIKE motor and Pybricks before tuning anything.

No published measurement exists for LEGO gear backlash, pin friction torque, hole clearance, axle torsional stiffness, liftarm bending stiffness or tire friction on a mat. The clutch gear has only the "2.5 5.0 Ncm" marking molded on it. The values below that aren't from a source are calculations from nominal geometry and generic material data, and each one says so.

## Backlash

### What to model

Three sources of lost motion show up in Technic mechanisms.

Gear lash is the gap between meshing teeth. Sariel's gear tutorial gives the qualitative facts without numbers: LEGO gears always have some backlash, the 8-tooth gear has the most, the 40-tooth has the least of the spur gears, bevel gears have much less than spur gears, and lash adds up through a gear train. A steering train with three 8-tooth stages and a 27:1 reduction lets the wheels turn by hand when they hit an obstacle ([Sariel, gears tutorial](https://sariel.pl/2009/09/gears-tutorial/)). A 2001 LUGNET thread on precise positioning reports the same problem and the usual fixes (measure at the output, approach a target from one side, compensate in software), also without numbers ([LUGNET, backlash in Lego gear trains](https://news.lugnet.com/technic/?n=3616&t=f)).

Worm lash has two parts. The worm itself contributes almost no tooth lash per Sariel, but the follower gear adds its own, and a 16-tooth follower adds more than a 24-tooth one. The larger effect is axial float. A worm slides along its axle unless bushes or beams hold it, and Sariel notes that it pushes along its axle under load. One axial pitch of worm travel moves the wheel by one tooth. With module 1 the axial pitch is π m = 3.14 mm, so

    Δθ_wheel = 360° × Δx / (z_wheel × 3.14 mm)

Half a millimeter of float gives 2.4° on a 24-tooth wheel, 3.6° on a 16-tooth wheel and 1.4° on a 40-tooth wheel. This is a derived value, and the float Δx comes from the assembly geometry, which the placement solver already knows.

Clearance between a pin or axle and a round hole adds play to linkages, and clearance between an axle and an axle hole adds a small rotational play to every gear and wheel. LDraw gives no help here: in `p/axle.dat` the axle radius is 6 LDU, and in `p/beamhole.dat` the hole radius is also 6 LDU, so the nominal geometry has zero clearance. LEGO publishes no tolerance data. A 2024 University of Strathclyde paper estimates mold precision at 0.005 mm and states that no official tolerance data exists ([Air et al., DESIGN 2024](https://strathprints.strath.ac.uk/89604/1/play-well-print-well-using-lego-bricks-as-an-intuitive-benchmarking-tool-for-3d-printers.pdf)). Mold precision isn't fit clearance, so this gives no number for play.

### Numbers

No measured backlash value for any LEGO gear pair turned up in the sources searched (Eurobricks, LUGNET, Sariel, BrickNerd, FLLCasts, Philo's site and general searches). Philo's pages returned HTTP 403 to the fetch tool, so they weren't read.

Store backlash as circular backlash j in millimeters along the pitch circle, per gear pair. The angle at a gear with pitch radius r = z/2 mm is j / r. For each 0.1 mm of circular backlash:

| Gear | Pitch radius (mm) | Lash angle per 0.1 mm of j |
|---|---|---|
| 8-tooth | 4 | 1.43° |
| 12-tooth | 6 | 0.95° |
| 16-tooth | 8 | 0.72° |
| 20-tooth | 10 | 0.57° |
| 24-tooth | 12 | 0.48° |
| 36-tooth | 18 | 0.32° |
| 40-tooth | 20 | 0.29° |

The same linear gap shows up as five times the angle at an 8-tooth gear as at a 40-tooth gear, which agrees with Sariel's ranking. Until someone measures it, j is a placeholder in the gear table, marked unmeasured.

Lash referred to the output of a train is the sum over stages of each stage's lash angle at its output gear, multiplied by the ratio from that gear to the final output. In a reduction, that ratio is below 1 for every stage except the last, so the last stage contributes the most.

To measure lash with parts from the 45678 set, drive the smaller gear of the pair with a SPIKE motor, clamp the larger one, and turn the motor slowly in each direction with a low duty limit until it stalls. The difference between the two stall angles is the lash at the motor. Pybricks has `run_until_stalled(speed, then, duty_limit)`, which returns the stall angle ([Pybricks motor docs](https://docs.pybricks.com/en/latest/pupdevices/motor.html)). The encoder resolution is 1°, so for a pair of large gears put an 8-tooth to 40-tooth reduction between the motor and the pair, which shows the pair's lash five times larger at the encoder, and subtract the lash of that reduction stage measured on its own.

### Kinematic mode

Represent lash as a dead band in the coupling, applied during step 2 of the per-frame solve (coupling propagation). Each coupling keeps a state, the output angle θ_out, and computes the rigid target θ* = ratio × θ_in. With half-width b = j / (2 r_out):

    if θ* − θ_out > b:   θ_out = θ* − b
    if θ* − θ_out < −b:  θ_out = θ* + b
    otherwise:           θ_out unchanged

This is the standard backlash (play) operator. It needs an initial side, so start each coupling centered in its gap, or let a model author bias it with a load direction for outputs that carry gravity. The kinematic solver has no gravity, so the default is "centered" and the animation shows lost motion only when the input reverses.

Keep it off by default. The M7 exit criteria (output at 1/15 input speed, four-bar through a full turn) assume rigid couplings, and backlash changes neither the ratio nor the degree-of-freedom count. When a gear train closes on itself, the coupling graph has a cycle, and lash turns the consistency check on that cycle into an inequality: the cycle closes if the ratio error stays within the summed lash.

Pin and hole clearance belongs in the loop-closure tolerance in M4 rather than in the motion. With zero nominal clearance in LDraw, a four-bar whose lengths come out slightly inconsistent should still close if the residual is under a few hundredths of a millimeter. Make that tolerance a setting until clearance is measured.

### MuJoCo

MuJoCo has no dead zone in equality constraints. The `equality/joint` element takes `polycoef`, a quartic with default `0 1 0 0 0` that relates joint1's position to joint2's ([XML reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)). It can be soft through `solref` and `solimp`, but inside the soft region it still pushes. Four options exist.

The first option is a fixed tendon with limits, which gives a true dead band and is the one to use. A fixed tendon's length is a linear combination of joint positions, and fixed tendons accept `limited` and `range` like joints do. For an external spur pair with hinge joints q1 and q2 whose axes point the same way, ω2 = −(z1/z2) ω1 means r1 q1 + r2 q2 stays constant. Build a fixed tendon with coefficients r1 and r2 in meters, so its length is arc length along the pitch circle, and set its range to [−j/2, +j/2]:

```xml
<tendon>
  <fixed name="mesh_g1_g2" limited="true" range="-0.0001 0.0001"
         solreflimit="0.004 1">
    <joint joint="g1" coef="0.004"/>   <!-- 8-tooth, r = 4 mm -->
    <joint joint="g2" coef="0.012"/>   <!-- 24-tooth, r = 12 mm -->
  </fixed>
</tendon>
```

Inside the range, the two gears turn freely relative to each other. At each end, the limit constraint acts like tooth contact, with stiffness set by `solreflimit` and `solimplimit`. The sign of each coefficient follows the same axis-direction rule the plan already uses for bevel gears. Give every gear joint a small `armature`, because a light gear body with no coupling inside the band can make the joint-space inertia matrix singular. The MuJoCo modeling guide says the same about its own backlash example ([Modeling guide](https://mujoco.readthedocs.io/en/stable/modeling.html)).

The second option is the recipe from the MuJoCo modeling guide: two hinge joints with the same position and axis in one body. J1 carries the drive and has `armature="0.01"`, and J2 has `limited="true" range="-1 1"`, so the body's rotation is J1 + J2 and J2 takes up the play. This puts all the lash of a train on one body. It works for a single output (a turntable or an arm joint) where the per-stage split doesn't change the result, and it keeps the existing `polycoef` equality for the coupling.

The third option is a soft equality with position-dependent impedance. The modeling guide says `solimp` can make an equality constraint "become stronger with larger violation (so as to approximate backlash, for example)". Set `solimp` with a low d0 (it is clamped at 0.0001), d_width 0.95, and `width` equal to the half lash. The coupling is weak near zero error and stiff past the width. This keeps the existing equality export and changes only two attributes, but the gears are never fully decoupled, so it isn't a true dead band. The tendon alternative also supports a spring with a dead band: `springlength` with two values defines a range where the spring force is zero, with `stiffness` acting outside it.

The fourth option is tooth contact: collision geometry for the teeth, through either one convex geom per tooth or the first-party SDF gear plugin, which builds an involute spur gear from `diameter`, `teeth`, `thickness`, `innerdiameter` and `alpha` ([plugin/sdf/gear.cc](https://github.com/google-deepmind/mujoco/blob/main/plugin/sdf/gear.cc)). Contact gives backlash and tooth skipping without special code, but it needs small time steps, many contact points, and SDF collision by gradient descent ([Extensions](https://mujoco.readthedocs.io/en/stable/programming/extension.html)). It suits a single-pair test bench for calibration, and it is too slow for a whole robot. SimStudio, a Rapier-based Technic simulator, uses a separate gear-contact collider next to its ratio constraints and recomputes engagement when gears move ([SimStudio](https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator)). Its README gives no backlash or tolerance values.

A worm pair fits the tendon form with three terms. With the wheel hinge q, the worm hinge q_w and a slide joint x for the worm's axial float, arc length on the wheel's pitch circle is r_wheel q = (lead / 2π) q_w + x, where lead / 2π is 0.5 mm per radian for a single-start module 1 worm. A fixed tendon with coefficients r_wheel on the wheel, −0.0005 on the worm and −1 on the slide, limited to [−j/2, +j/2], carries the tooth lash, and the slide joint's own `range` (set from the bushes on either side of the worm) carries the float. Add `frictionloss` on the wheel joint large enough that the pair doesn't back-drive.

yoff/LegoTechnicSimulation, the closest existing project, exports gear meshes to MuJoCo as joint equality constraints and doesn't model backlash, slip or flex ([LegoTechnicSimulation](https://github.com/yoff/LegoTechnicSimulation)).

## Slippage

### What to model

The white 24-tooth clutch gear (60c01) is built to slip on its axle. It carries the molded marking "2.5 5.0 Ncm". No measurement of its actual slip torque was found. A LUGNET thread offers three readings of the two numbers: slip begins at 5 N·cm and re-engages at 2.5 N·cm, the numbers are thresholds for the two directions because the part isn't symmetric, or 5 N·cm is where the teeth strip. Nobody in the thread measured it ([LUGNET, clutch gear](https://news.lugnet.com/robotics/?n=12775)). Three versions exist, and the one with a light gray center needs more torque to slip than the dark gray one ([Sariel](https://sariel.pl/2009/09/gears-tutorial/)). Sariel recommends putting the clutch right after the driving gear, where torque is lowest, so it slips only at the end of travel.

Friction pins (2780) hold a pose against gravity, and free pins (3673) turn with little resistance. No torque value exists for either. The only test found compared two friction-pin designs by hanging 2×3 bricks on an 11-hole liftarm until it turned: old pins (element 4121715) held a median of 4.5 bricks, newer ones (6279875) held 3, with p = 0.03 over 10 and 8 pins. The post doesn't give the brick mass or lever length, so no torque can be computed from it ([Rambling Brick](https://ramblingbrick.com/2021/01/27/what-if-they-introduced-a-new-technic-pin-and-nobody-noticed/)).

An axle turning in a round hole has Coulomb friction proportional to the radial load. LEGO lists POM for axles and connectors and PA for gears and connectors ([LEGO materials page](https://www.lego.com/en-us/sustainability/product-safety/materials), [BrickNerd plastics guide](https://bricknerd.com/home/every-type-of-plastic-used-by-lego-2026-edition-3-12-26)). No friction coefficient for POM on ABS was found. POM on steel is 0.31 and POM on POM is 0.37 ([Wikipedia, polyoxymethylene](https://en.wikipedia.org/wiki/Polyoxymethylene)). With μ = 0.35 and the axle radius of 2.4 mm, friction torque per bearing is about 0.84 N·mm per newton of radial load. A bearing carrying 10 N costs 0.84 N·cm, which is 3% of the large motor's 25 N·cm stall torque. This is a calculation, not a measurement.

Axles slide axially in round holes unless something holds them. The plan's degree-of-freedom count already catches an axle with no bush or stop, so slip along the axis is a placement problem first.

Tires slip on the floor. No measured friction coefficient for SPIKE or Technic tires on a competition mat was found. The Brick Experiment Channel measured 33 wheel and track combinations on a tilted wooden board and published the angles in the YouTube description, and Hackaday's write-up doesn't repeat the numbers ([Hackaday](https://hackaday.com/2021/05/04/lego-wheels-and-tracks-benchmarked-for-your-pleasure), [video](https://www.youtube.com/watch?v=cDpcdVf39kA)). Philo's traction page compares 19 wheels and tracks on five surfaces, but it returned 403 and wasn't read ([philohome traction](https://philohome.com/traction/traction.htm)). For reference, a University of Florida design-lab table gives a static coefficient of 0.85 for soft rubber on dry concrete and 0.6 for hard rubber ([UF design lab](https://web.mae.ufl.edu/designlab/Class%20Projects/Background%20Information/Friction%20coefficients.htm)). Modern LEGO tires are SEBS according to LEGO and BrickNerd.

Gear teeth skip when the gear centers move apart under load. This comes from flex, so the model is in the flex section. Forum reports agree on the cause: gears between two beams held only at their ends skipped because the beams bent, and putting a beam on both sides of an 8-tooth gear stops it ([FLLCasts, gears skipping a tooth](https://fllcasts.com/tutorials/457-improving-fll-robot-game-gears-skipping-a-tooth-common-problem), [Eurobricks, gear problems](https://www.eurobricks.com/forum/forums/topic/174623-gear-problems/)).

### Numbers

| Item | Value | Source |
|---|---|---|
| Clutch gear slip torque | 2.5 to 5.0 N·cm, molded marking, meaning unconfirmed | LUGNET |
| Friction pin torque | not measured | none |
| Free pin torque | not measured | none |
| POM on POM friction | 0.37 | Wikipedia |
| Axle bearing friction torque | about 0.84 N·mm per N of radial load, calculated | this note |
| Tire on mat friction | not measured; 0.85 for soft rubber on dry concrete | UF design lab |
| MuJoCo geom friction default | sliding 1, torsional 0.005, rolling 0.0001 | XML reference |

To measure pin and clutch torque, drive the joint with a SPIKE motor at low constant speed under Pybricks and read `Motor.load()`, which estimates the load torque in mN·m ([Pybricks motor docs](https://docs.pybricks.com/en/latest/pupdevices/motor.html)). Subtract the reading with nothing attached. Tire friction comes from a tilt test on the actual mat: μ = tan θ at the angle where the robot starts to slide.

### Kinematic mode

Kinematic mode has no forces, so friction does nothing there. Two rules cover the slip that an animation should show.

For the clutch gear, treat the hub-to-axle joint as locked until the Newton solve in step 3 fails because a joint downstream of the clutch is at its limit or a linkage is at a dead point. At that point, free the clutch joint, hold everything downstream at its current pose, and report "clutch gear N slips at frame F". This is the case the clutch exists for (steering end stops, winches), and it replaces a locked-mechanism error with the motion a real model shows.

For wheels, assume pure rolling. The plan already says kinematics can't drive a robot across a floor, so tire slip belongs to M10. Pins, round-hole friction and axial sliding have no kinematic effect.

### MuJoCo

Give the clutch gear its own body and a hinge to its axle, with `frictionloss` equal to the slip torque in N·m (0.025 to 0.05) and a small `armature`. Joint `frictionloss` is dry friction implemented as a constraint, with zero position error and first-order velocity decay set by `solreffriction` ([Modeling guide](https://mujoco.readthedocs.io/en/stable/modeling.html)). It has one value, so it can't express a breakaway torque that differs from the sliding torque. If a measurement shows 5 N·cm to start and 2.5 N·cm to keep slipping, switch `model.dof_frictionloss` for that joint between the two values from Python, in the 100 Hz hub step rather than in a physics callback. Python physics callbacks (`mujoco.set_mjcb_control` and others) take the GIL on every call, which the bindings documentation says "is likely to incur a severe performance impact" ([Python bindings](https://mujoco.readthedocs.io/en/stable/python.html)).

Pin joints get `frictionloss` from the part catalog: one value for friction pins and one for free pins, both to be measured. The modeling guide warns that each `frictionloss` adds an active constraint row per joint and suggests using it only where Coulomb stiction changes the result. Here that means friction pins on arms that must hold a pose, and the clutch.

For an axle turning in round holes, use a constant `frictionloss` per bearing computed from the expected static load. MuJoCo's joint friction doesn't scale with load. If a model depends on load-dependent friction, compute the radial reaction from the constraint forces each hub step and update `dof_frictionloss`. That belongs in M12 at the earliest.

For axial sliding, add a slide joint only where TDL marks a part as free to slide (a worm with float, an axle meant to shift a gear), with `range` from the neighboring parts' faces and a small `frictionloss`.

For tires, set `friction="0.9 0.005 0.0001"` as a starting point and calibrate the first value with the tilt test. Use `condim="4"` so the contact has torsional friction, which resists a skid-steer turn the way a real tire's contact patch does, or `condim="6"` to add rolling resistance. Set `cone="elliptic"` and `impratio="10"` in `<option>`. The modeling guide says MuJoCo's soft contacts never stick exactly, that elliptic cones with `impratio` raised from its default of 1 to 10 reduce slow slipping, and that `noslip_iterations` of 1 to 3 removes most of what remains at about twice the step time. Enable noslip when the test needs wheel odometry to match the encoders over a long run, which the M10 line-following test does. Keep `solref[0]` at least twice the time step.

SimStudio has a single global friction setting and a "joint friction" term in its Rust step, with no values in the README ([SimStudio](https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator)).

## Dual Lock and gear teeth

The simulation needs three values that nobody has measured for FLL parts. Each is a range with a default, like the friction values, in `physics/fieldmodels.py` and `physics/world.py`.

| Value | Range | Default | Used for |
|---|---|---|---|
| Dual Lock release force | 8 to 25 N | 15 N, or a model's `release_n` | A Dual Lock or dock model comes loose (SIM-8) |
| Dual Lock release torque | 0.2 to 1.0 N·m | 0.5 N·m | The same, for a twist |
| Gear tooth restitution | 0.1 to 0.5 | 0.3 | How far gear teeth bounce back when they meet across the backlash gap (SIM-49) |

To measure the release force, stick a 5x7 frame to a mat offcut with one Dual Lock patch the size the field guide gives, hook a luggage scale or a force gauge to it, and pull level with the mat until it comes off. Repeat ten times with fresh presses, and pull the other way and straight up too. For the torque, glue a 15-long beam across the frame and pull its end at a right angle with the gauge; the torque is the force times the distance from the patch's middle.

To measure the restitution, hold a 36-tooth gear still on an axle, drop a second gear on a pivot arm so its teeth strike the first gear's teeth at a known speed, and film the rebound at 240 frames per second or more. The restitution is the rebound speed over the strike speed. MuJoCo takes it as the damping ratio z of the tendon limit, z = −ln e / √(π² + ln² e), with the stiff 2 ms time constant kept.

## Flex

### What to model

Three kinds of compliance change how a Technic mechanism behaves: beams and liftarms bending, axles twisting and bending, and the combination of both letting gear centers move apart until teeth skip.

### Material and section data

| Material | Used for | Young's modulus | Density | Source |
|---|---|---|---|---|
| ABS | bricks, and probably beams and liftarms | 2.28 GPa | 1.060 to 1.080 g/cm³ | [Wikipedia, ABS](https://en.wikipedia.org/wiki/Acrylonitrile_butadiene_styrene) |
| POM | axles, some connectors | 2.7 GPa (tensile modulus) | 1.410 to 1.420 g/cm³ | [Wikipedia, POM](https://en.wikipedia.org/wiki/Polyoxymethylene) |
| PA | gears, pins | not looked up | not looked up | LEGO materials page |
| SEBS | modern tires | not looked up | not looked up | LEGO materials page |

LEGO doesn't publish its grades. PASCO reports 2.3 GPa for the ABS in its own structure-kit beams, which agrees with the Wikipedia value ([PASCO](https://pasco.com/support/knowledge-base/49)). No source found gives Poisson's ratio for ABS or POM. The calculations below assume 0.35, which gives a shear modulus G = E / (2 (1 + ν)) of 0.84 GPa for ABS and 1.0 GPa for POM. The plan's mass rule uses 1.04 g/cm³ for everything, and POM axles are about 35% denser than ABS, so the catalog should carry a material per part.

Geometry comes from LDraw primitives. `p/beamhole.dat` is 20 LDU (8 mm) along the hole axis, with a 6 LDU radius bore (4.8 mm) and a counterbore of radius 8 LDU (6.4 mm) and depth 2 LDU at each face. A thick liftarm is 7.2 mm across in the plane of the arm. `p/axle.dat` draws the cross with arms 12 LDU (4.8 mm) across and 4 LDU (1.6 mm) thick.

### Bending of liftarms

These numbers are calculations from nominal geometry, ignoring the counterbores, so they overstate stiffness somewhat. Along a liftarm, each 8 mm pitch has 4.8 mm of hole and 3.2 mm of solid section. Combining the two in series gives an effective second moment of area for each bending direction.

| Bending direction | I solid (mm⁴) | I at hole (mm⁴) | I effective (mm⁴) | EI (N·mm²) |
|---|---|---|---|---|
| In the plane of the arm (load perpendicular to the hole axis) | 248.8 | 175.1 | 199 | 453,000 |
| Out of the plane (load along the hole axis) | 307.2 | 102.4 | 140 | 318,000 |

A 15-hole liftarm clamped at one end, 112 mm from the clamp to the last hole, with 1 N (about 100 g) on the last hole, bends 1.0 mm in plane and 1.5 mm out of plane by δ = F L³ / (3 EI). No measurement of Technic liftarm bending was found. BrickNerd's cantilever tests on beams built from bricks and plates found measured deflection 2.2 to 4.8 times the prediction from section properties, which the author put down to gaps between bricks and non-uniform sections ([BrickNerd, flexing with LEGO beams](https://bricknerd.com/home/beam-me-up-flexing-with-lego-beams-2-19-25)). A one-piece liftarm should come closer to its prediction, but that is unverified.

For a lumped model, a rigid segment of length l joined to the next by a hinge spring of stiffness k = EI / l reproduces the bending stiffness of the span. Per 8 mm stud, k is 56.6 N·m/rad in plane and 39.8 N·m/rad out of plane, or about 99 and 69 N·cm per degree. A large motor at stall (25 N·cm) bends a single stud of liftarm by about a quarter of a degree, so liftarm bending shows up only over long spans and when the load comes from a gear reduction.

No estimate is given for liftarm torsion. The section at a hole is two separate strips, so simple formulas give a misleading answer, and this needs measurement or a finite element model.

### Torsion and bending of axles

Again, these are calculations from nominal geometry. For the cross section with arm length a = 4.8 mm and thickness t = 1.6 mm:

| Quantity | Value |
|---|---|
| Second moment of area, I = (t a³ + a t³ − t⁴) / 12 | 15.8 mm⁴ |
| Bending stiffness EI with POM at 2.7 GPa | 42,800 N·mm² |
| Torsion constant J, thin-wall estimate (2a − t) t³ / 3, reduced for the thick arms | 10 to 11 mm⁴ |
| Torsional stiffness GJ with G = 1.0 GPa | about 10,500 N·mm² |
| Twist per stud of length at 25 N·cm | about 11° |
| Peak shear stress at 25 N·cm, τ = T t / J | about 38 MPa |

The twist is large, and the stress is a large fraction of what POM can carry in shear. Real axles have fillets and may have thicker arms than the LDraw primitive, so treat the twist as an upper estimate. No measured torsional stiffness for a Technic axle was found. A Eurobricks thread reports only that longer axles twist with less force, with no numbers ([Eurobricks, axle strength](https://eurobricks.com/forum/forums/topic/186378-how-strong-are-lego-axles-when-braced-by-12-bushes)). Even at a third of the estimate, an 8-stud axle between a motor and a gear twists 30° at stall, which a simulated motor encoder would read as motion that the output never makes.

Axle bending affects an overhanging gear. With the gear 8 mm past the last support and 22.7 N pushing it away from its mate (see the next section), the axle tip moves 0.09 mm by δ = F L³ / (3 EI). At 16 mm of overhang it moves 0.72 mm.

### Gear separation and skipping

The separating force at a spur mesh is the tangential force times the tangent of the pressure angle. LEGO doesn't publish tooth geometry, so assume the standard 20°. A large motor at its 25 N·cm stall torque driving an 8-tooth gear (r = 4 mm) gives a tangential force of 62.5 N and a separating force of 22.7 N. Module 1 teeth have an addendum of 1 mm, so the two gears engage over 2 mm of working depth.

Take the case from the Eurobricks report: each gear on an axle held by two parallel 15-hole liftarms, the liftarms supported only at their ends (a 112 mm span), the gears at mid-span and the line of centers perpendicular to the liftarms. Each liftarm carries half the separating force at mid-span and deflects F L³ / (48 EI) = 0.73 mm in plane. Both gears move, so the centers separate by about 1.5 mm out of the 2 mm working depth. The contact moves to the tooth tips and skipping becomes likely, which agrees with what builders report. With a liftarm on each side of the gear held at holes next to the gear, the same load moves the centers by hundredths of a millimeter. A static check in `describe` can find this case, because it needs only beam formulas, the gear table and the motor stall torque.

### Kinematic mode

Ignore flex. The kinematic solver drives positions, and compliance changes positions only under load, which it doesn't have. The one exception is the static gear-separation estimate above, which is a check rather than motion. Report it in `describe` with the pair, the estimated separation and the working depth.

### MuJoCo

The plan merges connected parts into one rigid body per group, and that should stay the default. Compliance goes in only at chosen joints, because stiffness at the scale of LEGO parts is far too high for the time step. One stud of liftarm weighs well under a gram, and with k = 56.6 N·m/rad its natural frequency is around 10 kHz, against a 1 to 2 ms step. MuJoCo's modeling guide recommends the `discrete` integrator for stiff springs and for flex elasticity, `implicitfast` for most other models, and `solref[0]` of at least twice the time step.

Options, from the cheapest to the most detailed:

1. A torsion spring on long drive axles. Split the axle at the gear: put a second hinge between the gear body and the axle body with `stiffness` = GJ / L and some `damping`. This is the flex effect most likely to show up in an M10 test, because it changes what the encoder reads against what the output does. It adds one degree of freedom per chosen axle.
2. A hinge spring at chosen points in a liftarm or frame. Split the merged group at the point and connect the two halves with one or two hinge joints (one per bending axis) with `stiffness` = EI / l, where l is the length the hinge stands for. Use as few as possible, at the spans that carry gear loads.
3. A soft weld between groups. An `equality/weld` with a larger `solref` time constant removes the infinite stiffness of a rigid connection cheaply, and the solver handles it implicitly. The stiffness that `solref` sets is a reference acceleration scaled by the constraint's effective inertia, not a physical N·m/rad, so it can't be calibrated directly from EI. Use it to stabilize, not to predict deflection.
4. A slide joint along the line of centers for a gear pair the static check flags. Give it stiffness from the combined beam and axle compliance. MuJoCo's rotation coupling produces no radial force, so apply the separating force F_t tan 20° to the slide joint each hub step, with F_t taken from the coupling's constraint force. When the slide passes a skip threshold, turn the coupling off through `mjData.eq_active` (writable at run time since MuJoCo 3.0.0, [changelog](https://mujoco.readthedocs.io/en/3.0.0/changelog.html)), shift the offset in `polycoef` by one tooth, and turn it back on. That is custom code, so a passive-force engine plugin in C++ is the long-term home for it ([Extensions](https://mujoco.readthedocs.io/en/stable/programming/extension.html)).
5. Flex elements. MuJoCo 3 can model a thin rod as a `dim="1"` flex with `<elasticity young="..." poisson="..." damping="...">`, and for 1D flexes `section="box"` with `sectionsize` (half-sizes) sets the bending and torsion section, so a liftarm can be a box-section rod with half-sizes of 3.6 and 4 mm ([XML reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)). `damping` is Rayleigh damping in units of time, and the guide suggests 0.002 to 0.05 under the `discrete` integrator, which flex elasticity requires. Edge `stiffness` and `damping` are explicit and aren't supported by `discrete`. A rod flex has no holes, so connectors would have to attach to flex vertices, which conflicts with the rigid-group design. The older composite cable with the `mujoco.elasticity.cable` plugin (attributes `twist`, `bend` in Pa, `flat`, `vmax`) has the same problem, and a GitHub issue reports that stiffness at the joints between cable sections falls back to a softer value ([issue 1678](https://github.com/google-deepmind/mujoco/issues/1678)). Neither fits Technic structures well, and neither is worth the integration work before the simpler options have been tried.

SimStudio has a "flexible mode" that restores per-part bodies and adds a joint stiffness control, with no stiffness values given ([SimStudio](https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator)). LegoTechnicSimulation treats every unit as rigid ([LegoTechnicSimulation](https://github.com/yoff/LegoTechnicSimulation)).

## Milestones and data fields

### Milestone placement

| Feature | Milestone | Notes |
|---|---|---|
| Backlash dead band per coupling, off by default | M7 | play operator in coupling propagation |
| Clutch gear slips when a downstream limit is reached | M7 | replaces a locked-mechanism error |
| Loop-closure tolerance as a setting, for hole clearance | M4 | zero clearance in LDraw |
| Gear backlash as tendon limits, as an export option | M10 | default stays the `polycoef` equality |
| Clutch gear as a hinge with `frictionloss` | M10 | 0.025 to 0.05 N·m |
| Pin friction as `frictionloss` | M10 | needs measured values |
| Tire friction, `condim`, elliptic cone, `impratio`, noslip | M10 | needed for line following |
| Worm axial float from assembly geometry | M10 | slide joint plus tendon term |
| Axle torsion springs on chosen drive axles | M10 option, M12 default | largest flex effect |
| Static gear-separation check in `describe` | M12, can move to M5 | beam formulas only |
| Liftarm and frame hinge springs, gear separation with skipping | M12 | custom code or a plugin |
| Load-dependent bearing friction | M12 | per-step update from constraint forces |
| Flex or cable elements | not planned | conflicts with rigid groups |
| Measurement campaign: lash, pin torque, clutch torque, axle twist, tire friction | before M10 tuning | SPIKE motor and Pybricks |

M12 is a new milestone after M11 for compliance and failure modes. Its exit test: a gear pair mounted mid-span on unsupported liftarms skips under stall torque in simulation, and the same pair with liftarms on both sides doesn't.

### Gear table fields (`data/gears.yaml`)

| Field | Unit | Value now |
|---|---|---|
| `backlash_mm` | mm of circular backlash this gear contributes to a mesh; the pair value is the sum of both gears | placeholder, unmeasured |
| `pressure_angle_deg` | degrees | 20, assumed |
| `addendum_mm` | mm | 1.0 for module 1 |
| `skip_separation_mm` | center-distance increase at which teeth skip | unmeasured; start at 1.5 |
| `clutch_torque_ncm` | N·cm, as a pair [breakaway, sliding] | [5.0, 2.5] from the marking, meaning unconfirmed |
| `clutch_variant` | dark gray or light gray center | per Sariel |
| `worm_lead_mm` | mm per worm turn | 3.14 for a single-start module 1 worm |
| `tooth_mesh_stiffness` | N/mm | unmeasured, only needed for contact models |

Keep a pair-override table (`data/gear_pairs.yaml`) keyed by the two gear names, with `backlash_mm` measured for that pair, because bevel and spur pairs differ and per-gear contributions may not add.

### Part catalog fields

| Field | Applies to | Value now |
|---|---|---|
| `material` | every part | ABS, POM, PA or SEBS |
| `friction_torque_ncm` | pins, round-hub gears, connectors with round holes | unmeasured |
| `hole_clearance_mm` | round holes and pins | unmeasured |
| `bending_stiffness_nmm2` | beams, liftarms, axles, as [in plane, out of plane] | calculated: liftarm [453,000, 318,000], axle 42,800 |
| `torsional_stiffness_nmm2` | axles (GJ) | calculated: about 10,500 |
| `tire_friction` | tires, as MuJoCo's [sliding, torsional, rolling] | [0.9, 0.005, 0.0001] until calibrated |
| `contact_solref` | tires | default `0.02 1`; tune for tire softness, keeping the first value at least twice the step |

A materials table (`data/materials.yaml`) holds E, Poisson's ratio and density per material, so the stiffness fields can be computed for any beam or axle length and the mass of an axle uses POM's density.

## Contact friction on the field

The field simulation (`physics/field.py`, requirement SIM-6) needs sliding friction for six material pairs. None of them has been measured for LEGO parts on an FLL mat, so `world.FRICTION` stores each one as a range with a default, and the test runner can draw values across the range. November 2026.

| Pair | Range | Default | Basis |
|---|---|---|---|
| Rubber on mat (tires) | 0.6 to 1.0 | 0.85 | soft rubber on dry concrete, UF design lab; same as `Realism.tire_mu` |
| Rubber on plastic (tire against a model) | 0.5 to 0.9 | 0.7 | estimate, no source found |
| Plastic on mat (a part dragged on the mat) | 0.2 to 0.45 | 0.3 | estimate, no source found |
| Plastic on plastic (robot against a model) | 0.2 to 0.5 | 0.35 | POM on POM is 0.37 (Wikipedia); no ABS on ABS value found |
| Plastic on wood (robot sliding along a border wall) | 0.25 to 0.5 | 0.35 | estimate, no source found; FLL walls are painted or bare softwood boards |
| Rubber on wood (tire or guide wheel against a border wall) | 0.5 to 0.9 | 0.7 | estimate, no source found |

All six are unmeasured. MuJoCo takes the larger of two geoms' friction values unless one geom has a higher `priority`. The field world gives tires and casters priority 2 and the mat and the border walls priority 1, so tire on mat uses the tire value, plastic on mat uses the mat value, and plastic on a wall uses the plastic-on-wood value. Tires and casters touching a wall or a model get their values from explicit contact pairs. The robot-only `MujocoWorld` gives tires and casters priority 2 and its floor priority 1 too, so `tire_mu` and `caster_mu` set the friction there. Before November 25, 2026, the floor's 1.0 won in that world, and both settings had no effect.

Measure each pair with a tilt test on a board that you can raise at one end:

1. Cover the board with the surface: a piece of FLL mat for the mat pairs, a layer of Technic plates and panels for the plastic pairs, or a length of the table's wall board for the wood pairs.
2. Make a sled with the other material underneath: a 5 x 7 frame for plastic, or the robot with both drive motors holding position for rubber.
3. Load the sled to about the weight it carries on the robot, raise the board slowly, and read the angle θ with the SPIKE hub's tilt reading at the moment the sled starts to slide.
4. Repeat 10 times and record μ = tan θ for each try. Set the default to the mean and the range to the lowest and highest value.

Do the plastic pairs with both a clean mat and one that has been used for a season, because dust and wear change the result.

## Sensor errors

The simulated hub reads its gyro, color sensors and distance sensors exactly unless `Realism` sets an error (`physics/world.py`), and `spike.hub.SensorModel` applies the errors. `RandomChanges` in `physics/field.py` draws them at each reset from a second generator, `default_rng([seed, 30])`, so the values drawn for the other changes don't move. `field.SENSOR_ERRORS` holds the two settings below. November 2026.

| Effect | Small setting | Large setting | Basis |
|---|---|---|---|
| Gyro bias after calibration | ±0.04 deg/s, about 2.4° per minute | ±0.1 deg/s | LSM6DS3 datasheet: the zero-rate level changes by 0.05 deg/s per °C. A Pybricks user measured an offset that moved from 0.98 to 0.94 deg/s in 5 minutes. |
| Gyro scale error | ±0.5% | ±1%, 3.6° per turn | Pybricks notes that each hub reports a slightly different angle for a full turn and lets you set a correction per hub. |
| Gyro rate noise | 0.05 deg/s | 0.05 deg/s | LSM6DS3 datasheet: rate noise density 7 mdeg/s per √Hz, over the 50 Hz bandwidth of a 100 Hz reading. Over 60 s it moves the yaw by about 0.05°. |
| Reflection noise | 1 point | 1 point | No published figure. The calibration kit measures it. |
| Room-light offset | ±3 points | ±10 points | The same numbers as Different room light in `testing/changes.py`. |
| Distance bias | ±5 mm | ±20 mm | LEGO distance sensor fact sheet: ±20 mm over 50 to 2000 mm. |
| Distance noise | 3 mm | 3 mm | An estimate inside the fact sheet's ±20 mm. |

A bias or offset is drawn uniformly between minus and plus its setting. A scale error gives a scale between 1 minus and 1 plus its setting. Noise settings are standard deviations and aren't drawn.

The gyro error builds up in the yaw. Each 10 ms tick the hub adds the bias, the scale error times the real yaw change of that tick, and the rate noise to a yaw error, and `motion_sensor.tilt_angles()` adds the yaw error to the true yaw. `reset_yaw` takes the error in, the way a real hub's reset does, and the error keeps growing from there. `motion_sensor.angular_velocity()` returns the hub body's real roll, pitch and yaw rates in decidegrees per second, with the scale applied to all three and the bias added to the yaw rate.

Sensor noise comes from a generator keyed on the seed, a stream number and the tick, so two reads in one tick return the same value, as they do on a sensor that updates at 100 Hz, and a replay with the same seed reads the same numbers. A reflection reading adds the offset and the noise to the true reflection, rounds to a whole number and stays between 0 and 100. A distance reading adds the bias and the noise to the true distance and reads -1 outside 50 to 2000 mm. Color and RGBI readings stay exact.

## Calibration kit

`physics/calibrate.py` writes a SPIKE 3 Python program for one robot and fits the simulation to what that program measures on the real robot. The program fills in the ports, the wheel diameter and the wheel spacing from the TDL file and waits for a press of the hub's left button before each test. Run it with `python -m robotbench.physics.calibrate program robot.tdl.yaml -o calibrate.py`, and fit with `python -m robotbench.physics.calibrate fit robot.tdl.yaml results.yaml -o realism.yaml`. The module's docstring lists the tests and the results file format.

| Test | What you do | What it sets |
|---|---|---|
| Tilt board, 10 tries | Put the robot on a board covered with FLL mat, wheel axles pointing up and down the slope, motors holding. Raise one end slowly and press the left button when the robot slides. The hub prints its tilt. | `tire_mu` |
| Drive 1 m at 250 deg/s, 3 tries | Measure each distance with a tape. | `wheel_radius_scale` |
| Top speed for 1 s | Put the robot on a box with its wheels free. The hub prints each motor's speed. | `motor_speed_scale` |
| Spin 360° at 300 deg/s, 3 tries | Mark the heading and measure each turn. The hub prints its own yaw turn. | `tire_torsion`, `gyro_scale` |
| Raise an arm 90°, hold, then drop | Push the arm's tip gently up and down while the motor holds and measure the angle between the two stops. | `backlash_mm` |
| Stand still for 60 s | Don't touch the robot. The hub prints its yaw. | `gyro_bias_dps` |
| 100 reflection readings on white and on black | Put the color sensor over each color. The hub prints the mean and standard deviation. | `light_offset`, `reflection_noise` |
| Drive 1 m at 750 deg/s, 3 tries | Measure each distance. | Nothing; the fit reports it as a check |

The fit sets one value at a time, in the order of the table. Tire grip comes straight from the tilt angle θ. The robot slides when tan θ reaches the mean friction of its contacts weighted by the load on each, so the tire grip is (tan θ − s × caster friction) / (1 − s), where s is the caster's share of the robot's weight in the simulation. The next four values are each solved with the secant method on simulations of the same test, with 2 to 8 simulations each. The gyro and reflection values come straight from the printed readings.

A single simulated spin changes by up to 0.5° between two nearly equal settings, because each tire's contact with the floor switches between one and two points as the robot leans. A simulated spin is therefore the mean of 12 spins with the tire grip spread over 1% either way. The simulation can't coast a motor, because the hub keeps driving a stopped motor along its slowing speed profile, so the fit records the arm drop and doesn't use it.

On the compact driving base, results simulated with tire grip 0.7, wheel radius scale 0.985 and turning friction 0.004 fit back to 0.7000, 0.98505 and 0.004003, with 13 simulated tests in 8.4 s of CPU time. The fast drive then differs from its simulation by less than 0.001 mm.

## Sources

- Air et al., paper on LEGO bricks as a benchmarking tool for 3D printers, DESIGN 2024, University of Strathclyde. https://strathprints.strath.ac.uk/89604/1/play-well-print-well-using-lego-bricks-as-an-intuitive-benchmarking-tool-for-3d-printers.pdf
- BrickNerd, "Beam me up: flexing with LEGO beams". https://bricknerd.com/home/beam-me-up-flexing-with-lego-beams-2-19-25
- BrickNerd, "Every type of plastic used by LEGO: 2026 edition". https://bricknerd.com/home/every-type-of-plastic-used-by-lego-2026-edition-3-12-26
- Eurobricks, "How strong are LEGO axles when braced by 1/2 bushes". https://eurobricks.com/forum/forums/topic/186378-how-strong-are-lego-axles-when-braced-by-12-bushes
- Eurobricks, "Gear problems". https://www.eurobricks.com/forum/forums/topic/174623-gear-problems/
- FLLCasts, "Gears skipping a tooth, a common problem". https://fllcasts.com/tutorials/457-improving-fll-robot-game-gears-skipping-a-tooth-common-problem
- Hackaday, "LEGO wheels and tracks benchmarked for your pleasure", May 4, 2021. https://hackaday.com/2021/05/04/lego-wheels-and-tracks-benchmarked-for-your-pleasure
- Brick Experiment Channel, "33 Lego wheels/tracks on wood (worst to best)". https://www.youtube.com/watch?v=cDpcdVf39kA
- LEGO Education, SPIKE Prime distance sensor 45604 technical fact sheet (±20 mm over 50 to 2000 mm). https://cdn.shopify.com/s/files/1/0539/2056/3365/files/SPIKE_Prime_Tech_fact_sheet_Distance_Sensor_45604.pdf
- LDraw parts library, primitives `p/axle.dat` and `p/beamhole.dat`, CC BY 4.0. https://library.ldraw.org/
- LEGO Group, materials page. https://www.lego.com/en-us/sustainability/product-safety/materials
- LUGNET, "Backlash in Lego gear trains", January 2001. https://news.lugnet.com/technic/?n=3616&t=f
- LUGNET, clutch gear marking thread. https://news.lugnet.com/robotics/?n=12775
- MuJoCo 3.0.0 changelog (`mjData.eq_active`). https://mujoco.readthedocs.io/en/3.0.0/changelog.html
- MuJoCo, Extensions (engine plugins). https://mujoco.readthedocs.io/en/stable/programming/extension.html
- MuJoCo, Modeling guide (solver parameters, backlash recipe, friction, integrators, deformables). https://mujoco.readthedocs.io/en/stable/modeling.html
- MuJoCo, Python bindings (callbacks). https://mujoco.readthedocs.io/en/stable/python.html
- MuJoCo, XML reference (joint, geom, tendon, equality, flexcomp, flex). https://mujoco.readthedocs.io/en/stable/XMLreference.html
- MuJoCo, SDF gear plugin source. https://github.com/google-deepmind/mujoco/blob/main/plugin/sdf/gear.cc
- MuJoCo, GitHub issue 1678 (composite cable stiffness). https://github.com/google-deepmind/mujoco/issues/1678
- PASCO, material properties of polymer used for blue beams. https://pasco.com/support/knowledge-base/49
- Philo (Philippe Hurbain), traction test page (not readable by the fetch tool, HTTP 403). https://philohome.com/traction/traction.htm
- Pybricks, Motor class documentation. https://docs.pybricks.com/en/latest/pupdevices/motor.html
- Pybricks, Prime Hub documentation (IMU and heading correction). https://docs.pybricks.com/en/latest/hubs/primehub.html
- Rambling Brick, "What if they introduced a new Technic pin and nobody noticed?", January 27, 2021. https://ramblingbrick.com/2021/01/27/what-if-they-introduced-a-new-technic-pin-and-nobody-noticed/
- STMicroelectronics, LSM6DS3 datasheet, DocID026899 Rev 10 (zero-rate level change with temperature, rate noise density). https://docs.arduino.cc/resources/datasheets/LSM6DS3-datasheet.pdf
- Pybricks discussion 675, yaw rate offset measured from 0.98 to 0.94 deg/s over 5 minutes. https://github.com/orgs/pybricks/discussions/675
- Sariel (Paweł Kmieć), "Gears tutorial". https://sariel.pl/2009/09/gears-tutorial/
- SimStudio LEGO Technic Physics Simulator. https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator
- University of Florida design lab, friction coefficients between wheel materials and concrete. https://web.mae.ufl.edu/designlab/Class%20Projects/Background%20Information/Friction%20coefficients.htm
- Wikipedia, "Acrylonitrile butadiene styrene". https://en.wikipedia.org/wiki/Acrylonitrile_butadiene_styrene
- Wikipedia, "Polyoxymethylene". https://en.wikipedia.org/wiki/Polyoxymethylene
- yoff, LegoTechnicSimulation. https://github.com/yoff/LegoTechnicSimulation
