"""Calibration kit: fit the simulation to measurements of a real robot.

``program`` writes a SPIKE 3 Python program for one robot, with its ports, wheel diameter
and wheel spacing filled in from the TDL file. Run it on the real robot from the SPIKE
App. Before each test it prints what to set up and waits for a press of the hub's left
button. The tests, in order:

- ``drive_slow``, ``drive_fast``: drive 1 m at 250 and at 750 deg/s, three tries each.
  You measure how far the robot went on each try.
- ``spin``: spin in place for a turn worked out as 360 degrees, at 300 deg/s, three tries.
  You measure how far the robot turned, and the program prints how far the hub's yaw
  turned.
- ``top_speed``: with the robot on a box and its wheels off the table, run both drive
  motors for 1 s at top speed. The program prints the speed over the last 0.5 s.
- ``arm``: raise the arm motor 90 degrees and hold it. You push the arm's tip gently up
  and down, and measure how far the arm moves between its two stops. Then the motor lets
  go and the arm drops.
- ``tilt``: put the robot on a board covered with FLL mat, its wheel axles pointing up and
  down the slope, raise one end slowly, and press the left button the moment the robot
  starts to slide. The program prints the hub's tilt at each press, ten tries.
- ``still``: leave the robot standing for 60 s. The program prints the yaw it read.
- ``reflection_white``, ``reflection_black``: 100 color sensor reflection readings on a
  white and on a black part of the mat. The program prints their mean and standard
  deviation.

A test that the robot can't do is left out. The drive, spin, top speed and tilt tests need
two drive motors, the arm test a third motor, the still test a hub, and the reflection
tests a color sensor.

The program prints a line such as ``top_speed_dps: [912, 905]`` for every value it
measures itself. Lines that start with ``#`` are instructions. Copy the value lines into a
results file and add the values you measure by hand under the names below. Every key is
optional, and the fit skips the steps whose values are missing. A list gives one value per
try, and the fit uses its mean.

.. code-block:: yaml

    drive_slow_mm: [996, 995, 997]   # you: distance of each 1 m drive at 250 deg/s
    drive_fast_mm: [993, 990, 994]   # you: the same at 750 deg/s
    spin_deg: [341, 340, 342]        # you: how far the robot turned, in degrees
    spin_hub_deg: [-344.1, -343.0, -345.2]   # printed: how far the hub's yaw turned
    top_speed_dps: [912, 905]        # printed: left and right motor speed
    arm_hold_deg: 90                 # printed: the arm motor's angle while it holds
    arm_play_deg: 1.4                # you: the arm's movement between its two stops
    arm_drop_deg: 12                 # printed: the arm motor's angle after the drop
    tilt_deg: [35.1, 34.8, 35.6]     # printed: the board's angle when the robot slid
    still_seconds: 60                # printed
    still_yaw_deg: 2.3               # printed: the yaw after standing still
    reflection_white: {mean: 96.2, sd: 0.8}   # printed
    reflection_black: {mean: 9.1, sd: 0.6}    # printed

``simulate`` runs one test in ``MujocoWorld`` and returns the same keys. Distances, the
spin and the arm play come from the simulated robot's motion, the tilt from the contact
forces of the robot standing on the floor, and everything else from what the program
prints. A simulated spin is the mean of 12 spins with the tire grip spread over 1% either
way (``SPIN_GRIPS``), because one spin can change by 0.5 degrees between two nearly equal
settings. The arm play is measured with the arm motor holding, gravity off, and a push of
0.01 N m on the arm each way.

``fit`` sets one ``Realism`` value at a time, in this order, starting from the defaults:

1. ``tire_mu`` from the tilt angle. The robot slides when tan(angle) reaches the mean
   friction of its contacts, weighted by the load on each, so the tire grip is
   (tan(angle) - share x caster_mu) / (1 - share), where share is the caster's part of the
   robot's weight in the simulation.
2. ``wheel_radius_scale`` from the slow drive.
3. ``motor_speed_scale`` from the top speed.
4. ``tire_torsion`` from the spin.
5. ``backlash_mm`` from the arm play.

Steps 2 to 5 solve with the secant method, 2 to 8 simulations each. The gyro bias is the
still yaw divided by the time, the gyro scale is the hub's spin over the measured spin,
the reflection noise is the mean of the two standard deviations, and the room-light offset
is the mean difference between the measured and simulated reflection means. The fast
drive isn't fitted. The fit reports it next to the simulated distance as a check. The arm
drop isn't fitted either, because the simulated hub keeps driving a coasting motor along
its slowing speed profile.

From the command line::

    python -m robotbench.physics.calibrate program robot.tdl.yaml -o calibrate.py
    python -m robotbench.physics.calibrate fit robot.tdl.yaml results.yaml -o realism.yaml
"""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import io
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.physics.world import LDU, Environment, Mat, MujocoWorld, Realism

TESTS = (
    "drive_slow",
    "drive_fast",
    "spin",
    "top_speed",
    "arm",
    "tilt",
    "still",
    "reflection_white",
    "reflection_black",
)
SLOW, FAST, SPIN_SPEED, ARM_SPEED = 250, 750, 300, 200
ARM_DEGREES = 90
WIGGLE_NM = 0.01  # torque of a gentle push on the arm, about 0.1 N at 10 cm
# A simulated spin is the mean of spins with the tire grip spread over these fractions.
# One spin jumps by up to 0.5 degrees between two nearly equal settings, because a tire's
# contact with the floor switches between one and two points as the robot leans.
SPIN_GRIPS = tuple(float(k) for k in np.linspace(-0.01, 0.01, 12))


@dataclass
class Robot:
    """What the calibration needs to know about one robot.

    left, right: (port, part id) of the drive motors, the first two motors in port order
        whose output turns a wheel. None when the robot has fewer than two.
    arm: (port, part id) of the first other motor, or None.
    color: (port, part id) of the first color sensor, or None.
    wheel_diameter_mm: the largest wheel or tire on the drive motors.
    wheel_spacing_mm: the distance between the two drive wheels' centers.
    top_speed: the lower of the two drive motors' top speeds (deg/s).
    hub: whether the robot has a hub, which the still test reads.
    """

    path: Path | None
    name: str
    asm: object
    mech: object
    left: tuple[str, str] | None = None
    right: tuple[str, str] | None = None
    arm: tuple[str, str] | None = None
    color: tuple[str, str] | None = None
    wheel_diameter_mm: float = 56.0
    wheel_spacing_mm: float = 112.0
    top_speed: float = 1050.0
    hub: bool = True

    def tests(self) -> list[str]:
        """The tests this robot can do, in program order."""
        out = []
        for t in TESTS:
            drive = ("drive_slow", "drive_fast", "spin", "top_speed", "tilt")
            if t in drive and self.right is None:
                continue
            if t == "arm" and self.arm is None:
                continue
            if t.startswith("reflection") and self.color is None:
                continue
            if t == "still" and not self.hub:
                continue
            out.append(t)
        return out


def robot(tdl) -> Robot:
    """A ``Robot`` from a TDL file, or the robot itself when it is one already."""
    if isinstance(tdl, Robot):
        return tdl
    from robotbench.tdl.cache import load_analyzed

    path = Path(tdl)
    asm, mech = load_analyzed(path)
    if mech is None:
        raise ValueError(f"{path.name} has no placed parts to calibrate.")
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    motors, sensors = [], []
    for port in sorted(ports):
        inst = asm.instances.get(str(ports[port]))
        if inst is None:
            continue
        if inst.part.kind == "motor":
            motors.append((str(port), inst.id))
        elif inst.part.name == "spike-color-sensor":
            sensors.append((str(port), inst.id))
    wheels: dict[int, list] = {}
    for inst in asm.placed():
        if inst.part.kind in ("wheel", "tire") and (inst.id, "main") in mech.group_of:
            wheels.setdefault(mech.group_of[(inst.id, "main")], []).append(inst)
    drive = [m for m in motors if mech.group_of.get((m[1], "output")) in wheels]
    r = Robot(path, asm.document.name if asm.document else path.stem, asm, mech)
    r.hub = any(i.part.kind == "hub" for i in asm.placed())
    if len(drive) >= 2:
        r.left, r.right = drive[0], drive[1]
        sizes, centers = [], []
        for _port, iid in drive[:2]:
            best = None
            for inst in wheels[mech.group_of[(iid, "output")]]:
                bb = asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
                size = float(np.max(bb[1] - bb[0]))
                if best is None or size > best[0]:
                    c = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
                    best = (size, c)
            sizes.append(best[0])
            centers.append(best[1])
        r.wheel_diameter_mm = round(max(sizes) * LDU * 1000, 1)
        r.wheel_spacing_mm = round(float(np.linalg.norm(centers[0] - centers[1])) * LDU * 1000, 1)
        r.top_speed = min(
            float(asm.instances[iid].part.params.get("max_speed_dps", 1050)) for _p, iid in drive
        )
    others = [m for m in motors if m not in drive[:2]]
    r.arm = others[0] if others else None
    r.color = sensors[0] if sensors else None
    return r


# --- the program -------------------------------------------------------------------------

_HEAD = '''"""Calibration program for {name}, written by robotbench.physics.calibrate.

Run it on the real robot from the SPIKE App. Before each test the program prints what to
set up, shows the test's number, and waits for you to press the left button. Copy the
lines it prints without a "#" into your results file and add your own measurements, as
the docstring of robotbench/physics/calibrate.py describes.
"""

from hub import button, light_matrix, motion_sensor, port
import color_sensor
import motor
import motor_pair
import runloop

WAIT_FOR_BUTTON = {wait}  # the simulation turns this off
TESTS = {tests}
TRIES = {tries}
TILT_TRIES = {tilt_tries}
STILL_SECONDS = {still_seconds}
READINGS = {readings}

LEFT = {left}
RIGHT = {right}
ARM = {arm}
COLOR = {color}
ARM_DEGREES = {arm_degrees}  # use -{arm_degrees} if the arm moves down
WHEEL_DIAMETER_MM = {diameter}
WHEEL_SPACING_MM = {spacing}
TOP_SPEED = {top_speed}

DRIVE_DEGREES = int(1000 / (WHEEL_DIAMETER_MM * 3.14159) * 360 + 0.5)
SPIN_DEGREES = int(360 * WHEEL_SPACING_MM / WHEEL_DIAMETER_MM + 0.5)

finished = False
tracking = False
turned = 0
last_yaw = 0


async def press():
    while not button.pressed(button.LEFT):
        await runloop.sleep_ms(10)
    while button.pressed(button.LEFT):
        await runloop.sleep_ms(10)


async def ready(number, text):
    print("# Test " + str(number) + ": " + text)
    if not WAIT_FOR_BUTTON:
        return
    await light_matrix.write(str(number))
    await press()
    await runloop.sleep_ms(1000)


async def track_yaw():
    global turned, last_yaw
    while not finished:
        if tracking:
            yaw = motion_sensor.tilt_angles()[0]
            turned += (yaw - last_yaw + 1800) % 3600 - 1800
            last_yaw = yaw
        await runloop.sleep_ms(10)


async def drive(number, speed, key):
    for i in range(TRIES):
        await ready(
            number,
            "Drive 1 m at " + str(speed) + " deg/s, try " + str(i + 1) + " of " + str(TRIES)
            + ". Mark where the robot starts, then measure how far it went.",
        )
        motor.reset_relative_position(LEFT, 0)
        motor.reset_relative_position(RIGHT, 0)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, DRIVE_DEGREES, 0, velocity=speed)
        await runloop.sleep_ms(500)
        print(
            "# " + key + " try " + str(i + 1) + ": motors turned "
            + str(motor.relative_position(LEFT)) + " and " + str(motor.relative_position(RIGHT))
        )
    print("# Write " + key + "_mm: [your " + str(TRIES) + " distances in mm]")


async def spin(number):
    global tracking, turned, last_yaw
    hub_turns = []
    for i in range(TRIES):
        await ready(
            number,
            "Spin in place, try " + str(i + 1) + " of " + str(TRIES)
            + ". Mark the robot's heading, then measure how far it turned.",
        )
        await runloop.sleep_ms(200)
        turned = 0
        last_yaw = motion_sensor.tilt_angles()[0]
        tracking = True
        await motor_pair.move_for_degrees(
            motor_pair.PAIR_1, SPIN_DEGREES, 100, velocity={spin_speed}
        )
        await runloop.sleep_ms(500)
        tracking = False
        hub_turns.append(turned / 10)
    print("spin_hub_deg: " + str(hub_turns))
    print("# Write spin_deg: [your " + str(TRIES) + " turns in degrees]")


async def top_speed(number):
    await ready(number, "Top speed. Put the robot on a box so its wheels turn freely.")
    motor.run(LEFT, -TOP_SPEED, acceleration=10000)
    motor.run(RIGHT, TOP_SPEED, acceleration=10000)
    await runloop.sleep_ms(500)
    a = motor.relative_position(LEFT)
    b = motor.relative_position(RIGHT)
    await runloop.sleep_ms(500)
    c = motor.relative_position(LEFT)
    d = motor.relative_position(RIGHT)
    motor.stop(LEFT)
    motor.stop(RIGHT)
    print("top_speed_dps: [" + str(abs(c - a) * 2) + ", " + str(abs(d - b) * 2) + "]")


async def arm(number):
    await ready(number, "Arm. Let the arm hang at its lowest point.")
    motor.reset_relative_position(ARM, 0)
    await motor.run_for_degrees(ARM, ARM_DEGREES, {arm_speed}, stop=motor.HOLD)
    await runloop.sleep_ms(1000)
    print("arm_hold_deg: " + str(motor.relative_position(ARM)))
    await ready(
        number,
        "Push the arm's tip gently up and down and measure how far the arm moves between "
        + "its two stops. Press the left button to let the arm drop.",
    )
    motor.stop(ARM, stop=motor.COAST)
    await runloop.sleep_ms(2000)
    print("arm_drop_deg: " + str(motor.relative_position(ARM)))
    print("# Write arm_play_deg: [the angle between the arm's two stops]")


async def tilt(number):
    motor.stop(LEFT, stop=motor.HOLD)
    motor.stop(RIGHT, stop=motor.HOLD)
    angles = []
    for i in range(TILT_TRIES):
        print(
            "# Test " + str(number) + ": tilt board, try " + str(i + 1) + " of " + str(TILT_TRIES)
            + ". Raise the board slowly and press the left button when the robot slides."
        )
        if WAIT_FOR_BUTTON:
            await light_matrix.write(str(number))
            await press()
        t = motion_sensor.tilt_angles()
        angles.append(max(abs(t[1]), abs(t[2])) / 10)
    print("tilt_deg: " + str(angles))


async def still(number):
    await ready(number, "Stand still. Don't touch the robot for " + str(STILL_SECONDS) + " s.")
    motion_sensor.reset_yaw(0)
    await runloop.sleep_ms(STILL_SECONDS * 1000)
    print("still_seconds: " + str(STILL_SECONDS))
    print("still_yaw_deg: " + str(motion_sensor.tilt_angles()[0] / 10))


async def reflection(number, key, surface):
    await ready(number, "Put the color sensor over " + surface + " on the mat.")
    values = []
    for i in range(READINGS):
        values.append(color_sensor.reflection(COLOR))
        await runloop.sleep_ms(10)
    mean = sum(values) / len(values)
    sd = (sum((v - mean) ** 2 for v in values) / max(1, len(values) - 1)) ** 0.5
    print(key + ": {{mean: " + str(round(mean, 2)) + ", sd: " + str(round(sd, 2)) + "}}")


async def main():
    global finished
    if LEFT is not None and RIGHT is not None:
        motor_pair.pair(motor_pair.PAIR_1, LEFT, RIGHT)
    number = 0
    for name in TESTS:
        number += 1
        if name == "drive_slow":
            await drive(number, {slow}, name)
        elif name == "drive_fast":
            await drive(number, {fast}, name)
        elif name == "spin":
            await spin(number)
        elif name == "top_speed":
            await top_speed(number)
        elif name == "arm":
            await arm(number)
        elif name == "tilt":
            await tilt(number)
        elif name == "still":
            await still(number)
        elif name == "reflection_white":
            await reflection(number, name, "white")
        elif name == "reflection_black":
            await reflection(number, name, "black")
    finished = True
    print("# Done")


runloop.run(main(), track_yaw())
'''


def program(
    tdl,
    tests: list[str] | None = None,
    wait_for_button: bool = True,
    tries: int = 3,
    tilt_tries: int = 10,
    still_seconds: int = 60,
    readings: int = 100,
) -> str:
    """The calibration program for a robot, as SPIKE 3 Python source.

    tests: the tests to run, by name (``TESTS``). The default is every test the robot can do.
    The other arguments set the program's constants, which the simulation shortens.
    """
    r = robot(tdl)
    names = r.tests() if tests is None else [t for t in tests if t in r.tests()]

    def port(p):
        return f"port.{p[0]}" if p else "None"

    return _HEAD.format(
        name=r.name,
        wait=bool(wait_for_button),
        tests=repr(names),
        tries=int(tries),
        tilt_tries=int(tilt_tries),
        still_seconds=int(still_seconds),
        readings=int(readings),
        left=port(r.left),
        right=port(r.right),
        arm=port(r.arm),
        color=port(r.color),
        arm_degrees=ARM_DEGREES,
        diameter=r.wheel_diameter_mm,
        spacing=r.wheel_spacing_mm,
        top_speed=int(r.top_speed),
        slow=SLOW,
        fast=FAST,
        spin_speed=SPIN_SPEED,
        arm_speed=ARM_SPEED,
    )


# --- simulation --------------------------------------------------------------------------


def _yaml():
    from ruamel.yaml import YAML

    return YAML(typ="safe", pure=True)


def _printed(text: str) -> dict:
    """The value lines a program printed, as a dict."""
    out: dict = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#") or ":" not in line:
            continue
        try:
            v = _yaml().load(line)
        except Exception:
            continue
        if isinstance(v, dict):
            out.update(v)
    return out


def _run(r: Robot, world, test: str, env=None, on_tick=None, seconds: float = 120.0, **consts):
    """Run one test of the program on a world and return what it printed."""
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    hub = VirtualHub(r.asm, world, env)
    if on_tick is not None:
        tick = hub.tick

        def traced():
            tick()
            on_tick(hub)

        hub.tick = traced
    src = program(r, [test], wait_for_button=False, tries=1, tilt_tries=1, **consts)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        run_program(src, hub, filename="calibrate.py", seconds=seconds, settle=0.3)
    return _printed(out.getvalue()), hub


def _no_floor(world) -> None:
    f = world.model.geom("floor").id
    world.model.geom_contype[f] = 0
    world.model.geom_conaffinity[f] = 0


def _root_yaw(world) -> float:
    qw, x, y, z = world.data.qpos[3:7]
    return math.degrees(math.atan2(2 * (qw * z + x * y), 1 - 2 * (y * y + z * z)))


def simulate(test: str, realism: Realism, tdl, still_seconds: int = 60) -> dict:
    """Run one calibration test on the robot in ``MujocoWorld`` and return its results
    with the keys of the results file."""
    r = robot(tdl)
    real = dataclasses.replace(realism)
    if test in ("drive_slow", "drive_fast"):
        w = MujocoWorld(r.mech, free=True, realism=real)
        p0 = w.data.qpos[:2].copy()
        _run(r, w, test)
        return {f"{test}_mm": float(np.linalg.norm(w.data.qpos[:2] - p0) * 1000)}
    if test == "spin":
        turns, hub = [], []
        for k in SPIN_GRIPS:
            grip = dataclasses.replace(
                real,
                tire_mu=real.tire_mu * (1 + k),
                tire_mu_each={i: v * (1 + k) for i, v in real.tire_mu_each.items()},
            )
            w = MujocoWorld(r.mech, free=True, realism=grip)
            yaws = [_root_yaw(w)]
            printed, _ = _run(r, w, test, on_tick=lambda _h, w=w, y=yaws: y.append(_root_yaw(w)))
            turns.append(abs(float(np.sum((np.diff(yaws) + 180) % 360 - 180))))
            hub.append(_mean(printed.get("spin_hub_deg", 0.0)))
        return {"spin_deg": float(np.mean(turns)), "spin_hub_deg": float(np.mean(hub))}
    if test == "top_speed":
        w = MujocoWorld(r.mech, free=False, realism=real)
        _no_floor(w)
        printed, _ = _run(r, w, test)
        return {"top_speed_dps": [float(v) for v in printed["top_speed_dps"]]}
    if test == "arm":
        return {"arm_play_deg": _arm_play(r, real)}
    if test == "tilt":
        return _tilt(r, real)
    if test == "still":
        w = MujocoWorld(r.mech, free=True, realism=real)
        printed, _ = _run(r, w, test, still_seconds=still_seconds)
        return {"still_seconds": still_seconds, "still_yaw_deg": float(printed["still_yaw_deg"])}
    if test in ("reflection_white", "reflection_black"):
        color = 1.0 if test.endswith("white") else 0.0
        env = Environment(Mat(np.full((4, 4, 3), color), (20000.0, 20000.0)))
        w = MujocoWorld(r.mech, free=True, environment=env, realism=real)
        printed, _ = _run(r, w, test, env=env)
        return {test: dict(printed[test])}
    raise ValueError(f"'{test}' isn't a calibration test. Use one of {', '.join(TESTS)}.")


def _arm_joint(w: MujocoWorld, motor: str) -> tuple[int, int]:
    """The dof and qpos addresses of the arm that a motor turns: the gear driven last in
    the chain of gear meshes from the motor's output, or the output itself."""
    names = w.names
    jn = names["motors"][motor][0]
    by_joint = {v: g for g, v in names["joints"].items()}
    start = by_joint[jn]
    adj: dict[int, list[int]] = {}
    for _k, _e, _t, ga, gb, *_ in names["meshes"]:
        adj.setdefault(ga, []).append(gb)
        adj.setdefault(gb, []).append(ga)
    order, seen = [start], {start}
    for g in order:
        for n in adj.get(g, []):
            if n not in seen and n in names["joints"]:
                seen.add(n)
                order.append(n)
    j = w.model.joint(names["joints"][order[-1]]).id
    return int(w.model.jnt_dofadr[j]), int(w.model.jnt_qposadr[j])


def _arm_play(r: Robot, real: Realism) -> float:
    """How far (degrees) the arm moves between its two stops while its motor holds, pushed
    gently each way with gravity off, as you do by hand."""
    if r.arm is None:
        raise ValueError(f"{r.name} has no arm motor.")
    w = MujocoWorld(r.mech, free=False, realism=real)
    _no_floor(w)
    w.model.opt.gravity[:] = 0.0
    dof, qa = _arm_joint(w, r.arm[1])
    refs = {m: (0.0, 0.0) for m in w._act}
    ends = []
    for sign in (1.0, -1.0):
        w.data.qfrc_applied[dof] = sign * WIGGLE_NM
        for _ in range(40):
            w.step(0.01, refs)
        ends.append(float(w.data.qpos[qa]))
    w.data.qfrc_applied[dof] = 0.0
    return abs(math.degrees(ends[0] - ends[1]))


def _tilt(r: Robot, real: Realism) -> dict:
    """The board angle at which the robot starts to slide sideways, from the contact forces
    of the robot standing still with its motors holding."""
    import mujoco

    w = MujocoWorld(r.mech, free=True, realism=real)
    refs = {m: (0.0, 0.0) for m in w._act}
    for _ in range(50):
        w.step(0.01, refs)
    m, d = w.model, w.data
    total = grip = ball = 0.0
    f = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        mujoco.mj_contactForce(m, d, i, f)
        n = abs(float(f[0]))
        total += n
        grip += n * float(c.friction[0])
        if mujoco.mjtGeom.mjGEOM_SPHERE in (m.geom_type[c.geom1], m.geom_type[c.geom2]):
            ball += n
    mu = grip / total
    return {"tilt_deg": math.degrees(math.atan(mu)), "caster_share": ball / total}


# --- fitting -----------------------------------------------------------------------------


def _mean(v) -> float:
    if isinstance(v, (list, tuple)):
        return float(np.mean([float(x) for x in v]))
    return float(v)


def _secant(f, target: float, x0: float, x1: float, lo: float, hi: float, tol: float, n=8):
    """Solve f(x) = target by the secant method, keeping x in [lo, hi]. Returns
    (x, f(x), simulations)."""
    pts = [(x0, f(x0))]
    x = min(hi, max(lo, x1))
    best = pts[0]
    for _ in range(n - 1):
        y = f(x)
        pts.append((x, y))
        if abs(y - target) < abs(best[1] - target):
            best = (x, y)
        if abs(y - target) <= tol:
            break
        (xa, ya), (xb, yb) = pts[-2], pts[-1]
        if yb == ya:
            break
        x = min(hi, max(lo, xb + (target - yb) * (xb - xa) / (yb - ya)))
        if any(abs(x - p[0]) < 1e-12 for p in pts):
            break
    return best[0], best[1], len(pts)


@dataclass
class FitResult:
    """The fitted Realism and one line per step, in fit order."""

    realism: Realism
    steps: list[dict] = field(default_factory=list)
    simulations: int = 0

    def report(self) -> dict:
        return {
            "realism": self.realism.to_dict(),
            "steps": self.steps,
            "simulations": self.simulations,
        }


def read_results(measured) -> dict:
    """A results file, YAML text or dict."""
    if isinstance(measured, dict):
        return dict(measured)
    p = Path(measured) if not isinstance(measured, str) or "\n" not in measured else None
    text = p.read_text(encoding="utf-8") if p is not None else str(measured)
    data = _yaml().load(text) or {}
    if not isinstance(data, dict):
        raise ValueError("A results file holds one value per line, such as spin_deg: 341.")
    return data


def fit(tdl, measured, base: Realism | None = None) -> FitResult:
    """Fit the simulation to a results file, one value at a time (see the module docstring)."""
    r = robot(tdl)
    meas = read_results(measured)
    real = dataclasses.replace(base or Realism())
    out = FitResult(real)

    def step(name, value, field_name, sims, **extra):
        out.simulations += sims
        out.steps.append({"step": name, "field": field_name, "value": value, **extra})

    def grip_from_tilt():
        mu = math.tan(math.radians(_mean(meas["tilt_deg"])))
        share = simulate("tilt", real, r)["caster_share"]
        real.tire_mu = (mu - share * real.caster_mu) / (1.0 - share)
        real.tire_mu_each = {}
        return share

    if "tilt_deg" in meas:
        share = grip_from_tilt()
        step("tilt", real.tire_mu, "tire_mu", 1, caster_share=share)

    if "drive_slow_mm" in meas and r.right is not None:
        target = _mean(meas["drive_slow_mm"])
        x0 = real.wheel_radius_scale

        def dist(s):
            return simulate("drive_slow", dataclasses.replace(real, wheel_radius_scale=s), r)[
                "drive_slow_mm"
            ]

        d0 = dist(x0)
        x, y, n = _secant(_first(dist, x0, d0), target, x0, x0 * target / d0, 0.8, 1.2, tol=0.05)
        real.wheel_radius_scale = x
        step("drive_slow", x, "wheel_radius_scale", n, measured_mm=target, simulated_mm=y)

    if "top_speed_dps" in meas and r.right is not None:
        target = _mean(meas["top_speed_dps"])
        x0 = real.motor_speed_scale

        def speed(s):
            v = simulate("top_speed", dataclasses.replace(real, motor_speed_scale=s), r)
            return _mean(v["top_speed_dps"])

        v0 = speed(x0)
        x, y, n = _secant(_first(speed, x0, v0), target, x0, x0 * target / v0, 0.5, 1.5, tol=2.0)
        real.motor_speed_scale = x
        step("top_speed", x, "motor_speed_scale", n, measured_dps=target, simulated_dps=y)

    if "spin_deg" in meas and r.right is not None:
        target = _mean(meas["spin_deg"])
        x0 = real.tire_torsion or 0.002

        def spun(t):
            return simulate("spin", dataclasses.replace(real, tire_torsion=t), r)["spin_deg"]

        a0 = spun(x0)
        guess = x0 * max(1.0, 360.0 - target) / max(1.0, 360.0 - a0)
        x, y, n = _secant(_first(spun, x0, a0), target, x0, guess, 1e-5, 0.05, tol=0.05)
        real.tire_torsion = x
        step("spin", x, "tire_torsion", n, measured_deg=target, simulated_deg=y)

    if "arm_play_deg" in meas and r.arm is not None:
        target = _mean(meas["arm_play_deg"])

        def play(b):
            return simulate(
                "arm", dataclasses.replace(real, backlash_mm=b, mesh_backlash_mm=None), r
            )["arm_play_deg"]

        p0 = play(0.0)
        x1 = real.backlash_mm or 0.1
        x, y, n = _secant(_first(play, 0.0, p0), target, 0.0, x1, 0.0, 2.0, tol=0.01)
        real.backlash_mm, real.mesh_backlash_mm = x, None
        step("arm", x, "backlash_mm", n, measured_deg=target, simulated_deg=y)

    if "still_yaw_deg" in meas:
        seconds = _mean(meas.get("still_seconds", 60))
        real.gyro_bias_dps = _mean(meas["still_yaw_deg"]) / seconds
        step("still", real.gyro_bias_dps, "gyro_bias_dps", 0)

    if "spin_hub_deg" in meas and "spin_deg" in meas:
        real.gyro_scale = abs(_mean(meas["spin_hub_deg"])) / _mean(meas["spin_deg"])
        step("spin", real.gyro_scale, "gyro_scale", 0)

    seen = [k for k in ("reflection_white", "reflection_black") if k in meas]
    if seen and r.color is not None:
        exact = dataclasses.replace(real, light_offset=0.0, reflection_noise=0.0)
        diffs, sds = [], []
        for k in seen:
            sim = simulate(k, exact, r)[k]
            diffs.append(float(meas[k]["mean"]) - float(sim["mean"]))
            sds.append(float(meas[k].get("sd", 0.0)))
        real.light_offset = float(np.mean(diffs))
        real.reflection_noise = float(np.mean(sds))
        step("reflection", real.light_offset, "light_offset", len(seen))
        step("reflection", real.reflection_noise, "reflection_noise", 0)

    if "tilt_deg" in meas and len(out.steps) > 1:
        # The caster's share of the weight moves with the wheel size, so the grip is
        # worked out again with the values fitted after it.
        share = grip_from_tilt()
        out.steps[0].update(value=real.tire_mu, caster_share=share)
        out.simulations += 1

    if "drive_fast_mm" in meas and r.right is not None:
        sim = simulate("drive_fast", real, r)["drive_fast_mm"]
        target = _mean(meas["drive_fast_mm"])
        out.simulations += 1
        out.steps.append(
            {
                "step": "drive_fast",
                "field": None,
                "measured_mm": target,
                "simulated_mm": sim,
                "difference_mm": sim - target,
            }
        )
    out.realism = real
    return out


def _first(f, x0: float, y0: float):
    """f with its value at x0 already known, so the secant method doesn't run it again."""

    def g(x):
        return y0 if x == x0 else f(x)

    return g


# --- command line ------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m robotbench.physics.calibrate",
        description="Write a robot's calibration program, or fit the simulation to its results.",
    )
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("program", help="write the SPIKE 3 calibration program")
    p.add_argument("robot", help="the robot's TDL file")
    p.add_argument("-o", "--output", help="the program file; the default prints it")
    f = sub.add_parser("fit", help="fit Realism to a results file")
    f.add_argument("robot", help="the robot's TDL file")
    f.add_argument("results", help="the results YAML file")
    f.add_argument("-o", "--output", help="a YAML file for the fitted Realism and the report")
    args = ap.parse_args(argv)
    if args.command == "program":
        text = program(args.robot)
    else:
        buf = io.StringIO()
        dumper = _yaml()
        dumper.default_flow_style = False
        dumper.dump(fit(args.robot, args.results).report(), buf)
        text = buf.getvalue()
    if args.output:
        Path(args.output).write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
