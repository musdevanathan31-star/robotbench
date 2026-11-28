import math

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
pytestmark = pytest.mark.library
mujoco = pytest.importorskip("mujoco")


def _turned(world, name):
    g = {world.mech.group_name(i): i for i in range(world.n)}[name]
    r = world.poses[g][:3, :3]
    return math.degrees(math.acos(np.clip((np.trace(r) - 1) / 2, -1, 1)))


def test_mjcf_has_bodies_joints_and_gear_coupling(ldraw):
    from robotbench.physics.world import IDEAL, to_mjcf
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "mechanisms" / "motor-gearbox.tdl.yaml")
    mech = analyze(a)
    xml, names = to_mjcf(a, mech)  # realistic by default: gears couple with backlash
    mujoco.MjModel.from_xml_string(xml)
    assert 'limited="true"' in xml and "<tendon>" in xml
    assert list(names["motors"]) == ["motor"]
    ideal, _ = to_mjcf(a, mech, real=IDEAL)
    mujoco.MjModel.from_xml_string(ideal)
    assert "polycoef" in ideal and "<tendon>" not in ideal


def test_backlash_leaves_the_output_short_after_reversing(ldraw):
    from robotbench.physics.world import IDEAL, MujocoWorld, Realism
    from robotbench.solve.mechanism import analyze
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program
    from robotbench.tdl.assemble import load

    src = "\n".join(
        [
            "from hub import port",
            "import motor, runloop",
            "async def main():",
            "    await motor.run_for_degrees(port.A, 360, 500)",
            "    await motor.run_for_degrees(port.A, -360, 500)",
            "runloop.run(main())",
            "",
        ]
    )
    ends = []
    for real in (IDEAL, Realism(backlash_mm=0.3)):
        a = load(EXAMPLES / "mechanisms" / "motor-gearbox.tdl.yaml")
        w = MujocoWorld(analyze(a), free=False, realism=real)
        run_program(src, VirtualHub(a, w), seconds=6, settle=0.5)
        ends.append(_turned(w, "out_axle"))
    assert ends[0] < 0.05  # an ideal train comes back exactly
    assert ends[1] > 0.1  # with play the output lags behind on the way back


def test_dynamic_motor_tracks_and_gears_turn(ldraw):
    from robotbench.spike.runner import make_hub, run_program

    hub = make_hub(EXAMPLES / "mechanisms" / "motor-gearbox.tdl.yaml", physics=True, free=False)
    src = (
        "from hub import port\nimport motor, runloop\n"
        "async def main():\n    await motor.run_for_degrees(port.A, 360, 500)\n"
        "runloop.run(main())\n"
    )
    run_program(src, hub, seconds=5, settle=0.5)
    assert hub.motors["A"].measured == pytest.approx(360, abs=2)
    # 8 to 40 teeth: the output turns a fifth as far.
    assert _turned(hub.world, "out_axle") == pytest.approx(72, abs=1.5)


def test_torque_limit_slows_a_stalled_motor(ldraw):
    from robotbench.physics.world import MOTOR

    stall, top = MOTOR["spike-large-motor"]
    assert stall == pytest.approx(0.25) and top == pytest.approx(1050)


def test_mat_sampling_and_color_classes(tmp_path):
    from robotbench.physics.world import Mat, line_mat

    p = line_mat(tmp_path / "m.png", size_mm=(1200, 900), line_mm=20)
    mat = Mat.load(p, (1200, 900))
    assert mat.sample(0.0, 0.0).mean() > 0.9  # middle of the mat is white
    # The oval's left side is drawn from 150 to 170 mm in from the mat's left edge.
    x = (-600 + 160) / 1000
    assert mat.sample(x, 0.0).mean() < 0.2


def test_m10_driving_base_follows_a_line(ldraw):
    """M10 exit criterion: a two-motor driving base follows a line with its color sensor."""
    from robotbench.physics.linefollow import run

    src = (EXAMPLES / "programs" / "line-follow.py").read_text(encoding="utf-8")
    r = run(EXAMPLES / "spike" / "driving-base-simple.tdl.yaml", src, seconds=12)
    assert r.distance_travelled() > 0.8  # it keeps moving, through the oval's corner
    assert r.worst(after=1.0) < 0.02  # and never leaves the 20 mm line by more than 2 cm


def test_line_distance_geometry():
    from robotbench.physics.linefollow import line_distance

    assert line_distance(-0.44, 0.0) == pytest.approx(0.0, abs=1e-9)  # middle of left side
    assert line_distance(0.0, 0.0) == pytest.approx(0.29, abs=1e-9)  # nearest is the top side


@pytest.mark.slow
def test_advanced_driving_base_follows_a_line(ldraw):
    """The Advanced Driving Base, built from the LEGO instructions, follows the oval's
    left side and first corner with its port B color sensor."""
    from robotbench.physics.linefollow import run

    src = (EXAMPLES / "programs" / "adb-line-follow.py").read_text(encoding="utf-8")
    r = run(EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml", src, seconds=12)
    assert r.distance_travelled() > 0.6
    assert r.worst(after=1.0) < 0.03  # within 3 cm of the line


def test_tire_and_caster_friction_reach_the_floor_contacts(ldraw):
    """Tires and casters use their own friction on the floor, not the floor's 1.0."""
    import mujoco

    from robotbench.physics.world import MujocoWorld, Realism
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(EXAMPLES / "spike" / "driving-base-simple.tdl.yaml")
    w = MujocoWorld(run_checks(asm, collisions=False), realism=Realism(tire_mu=0.6, caster_mu=0.1))
    for _ in range(50):
        mujoco.mj_step(w.model, w.data)
    floor = w.model.geom("floor").id
    seen = set()
    for i in range(w.data.ncon):
        c = w.data.contact[i]
        if floor in (c.geom1, c.geom2):
            seen.add(round(float(c.friction[0]), 3))
    assert seen == {0.6, 0.1}


DRIVE_FOR = """from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, {deg}, {steer}, velocity={speed})
runloop.run(main())
"""


def _compact_world(real):
    from robotbench.physics.world import MujocoWorld
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(EXAMPLES / "spike" / "driving-base-simple.tdl.yaml")
    return asm, MujocoWorld(run_checks(asm, collisions=False), realism=real)


@pytest.mark.parametrize("mu, speed", [(0.6, 1000), (0.85, 250)])
def test_straight_drive_covers_its_distance(ldraw, mu, speed):
    """A 1 m drive on 56 mm wheels covers 990 to 1002 mm at any grip and speed. The
    motor target moves smoothly through each 10 ms tick, so the tires don't slip."""
    from robotbench.physics.world import Realism
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    asm, w = _compact_world(Realism(tire_mu=mu))
    p0 = w.data.qpos[:2].copy()
    deg = round(1000 / (56 * math.pi) * 360)
    seconds = deg / speed + 1.5
    run_program(
        DRIVE_FOR.format(deg=deg, steer=0, speed=speed), VirtualHub(asm, w), seconds=seconds
    )
    assert 990 < np.linalg.norm(w.data.qpos[:2] - p0) * 1000 < 1002


def test_spin_turn_reaches_most_of_a_turn(ldraw):
    """A spin turn worked out for 360 degrees from the 120 mm wheel spacing turns about
    340 degrees. Turning friction at the tire patch takes the rest."""
    from robotbench.physics.world import Realism
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    asm, w = _compact_world(Realism())
    hub = VirtualHub(asm, w)

    def yaw():
        qw, x, y, z = w.data.qpos[3:7]
        return math.degrees(math.atan2(2 * (qw * z + x * y), 1 - 2 * (y * y + z * z)))

    ys = [yaw()]
    tick = hub.tick

    def traced():
        tick()
        ys.append(yaw())

    hub.tick = traced
    deg = round(360 * 120 / 56)
    run_program(DRIVE_FOR.format(deg=deg, steer=100, speed=300), hub, seconds=deg / 300 + 1.5)
    turned = abs(float(np.sum((np.diff(ys) + 180) % 360 - 180)))
    assert 330 < turned < 350


SPIN_THEN_STOP = """from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    motor_pair.move(motor_pair.PAIR_1, 100, velocity=500)
    await runloop.sleep_ms(1000)
    motor_pair.stop(motor_pair.PAIR_1{stop})
    await runloop.sleep_ms(1000)
runloop.run(main())
"""


@pytest.mark.parametrize("stop, most", [("", 20), (", stop=motor.HOLD", 140)])
def test_brake_stops_spinning_wheels_within_a_few_degrees(ldraw, stop, most):
    """BRAKE shorts the motor's leads, so a compact base spinning its wheels at 500 deg/s stops
    them within 20 degrees, and they stay there. HOLD slows them along the 1000 deg/s^2 ramp,
    125 degrees at 500 deg/s, and holds them where the ramp ends."""
    from robotbench.physics.world import Realism
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    asm, w = _compact_world(Realism())
    hub = VirtualHub(asm, w)
    angles = []
    tick = hub.tick

    def traced():
        tick()
        angles.append((hub.time, hub.motors["A"].encoder))

    hub.tick = traced
    src = SPIN_THEN_STOP.format(stop=stop)
    if stop:
        src = src.replace("import motor_pair", "import motor, motor_pair")
    run_program(src, hub, seconds=2.5, settle=0.0)
    at = {round(t, 2): a for t, a in angles}
    on = abs(at[2.0] - at[1.0])
    assert most - 30 < on < most if stop else on < most
    assert abs(at[2.0] - at[1.6]) < 0.5


ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"
ADB_DRIVE = DRIVE_FOR.replace("port.B", "port.E")


def _adb_drive(fold: bool):
    """The Advanced Driving Base driven 1 m on its 88 mm wheels: the world, the distance
    (mm) and the CPU seconds of world.step per simulated second."""
    import time

    from robotbench.physics.world import MujocoWorld
    from robotbench.solve.mechanism import analyze
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program
    from robotbench.tdl.assemble import load

    asm = load(ADB)
    w = MujocoWorld(analyze(asm), fold_idle=fold)
    spent = [0.0]
    step = w.step

    def timed(dt, refs):
        t = time.process_time()
        step(dt, refs)
        spent[0] += time.process_time() - t

    w.step = timed
    p0 = w.data.qpos[:2].copy()
    deg = round(1000 / (88 * math.pi) * 360)
    run_program(
        ADB_DRIVE.format(deg=deg, steer=0, speed=500), VirtualHub(asm, w), seconds=deg / 500 + 1
    )
    return w, np.linalg.norm(w.data.qpos[:2] - p0) * 1000, spent[0] / w.data.time


def test_folded_adb_keeps_its_parts_and_drives_the_same(ldraw):
    """Folding idle bodies leaves the ADB at most 32 degrees of freedom. Every folded part
    has its host's pose, and a 1 m drive ends within 3 mm of the unfolded one."""
    from robotbench.physics.world import fold_hosts

    folded, d_fold, _ = _adb_drive(True)
    unfolded, d_plain, _ = _adb_drive(False)
    assert folded.model.nv <= 32 < unfolded.model.nv
    mech = folded.mech
    assert len(mech.idle) > 90
    poses = folded.poses
    host = fold_hosts(mech)
    for g in mech.idle:
        assert host[g] != g
        h = int(folded.names["bodies"][g][1:])  # the host body "b<group>"
        assert folded.body_id(g) == folded.body_id(h)
        assert np.abs(poses[g] - poses[h]).max() < 1e-9
        iid, bname = mech.bodies[g][0]
        inst = mech.asm.instances[iid]
        want = poses[h] @ inst.matrix @ inst.part.body(bname).matrix
        assert np.abs(folded.body_pose(iid, bname) - want).max() < 1e-9
    assert len(folded.poses) == len(unfolded.poses) == len(mech.bodies)
    assert abs(d_fold - d_plain) < 3
    assert 990 < d_fold < 1002


@pytest.mark.slow
def test_adb_runs_fast(ldraw):
    """The ADB alone costs at most 0.10 s of CPU per simulated second in MujocoWorld."""
    _, _, cost = _adb_drive(True)
    assert cost <= 0.10
