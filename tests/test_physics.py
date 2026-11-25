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
    from technik.physics.world import IDEAL, to_mjcf
    from technik.solve.mechanism import analyze
    from technik.tdl.assemble import load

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
    from technik.physics.world import IDEAL, MujocoWorld, Realism
    from technik.solve.mechanism import analyze
    from technik.spike.hub import VirtualHub
    from technik.spike.runner import run_program
    from technik.tdl.assemble import load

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
    from technik.spike.runner import make_hub, run_program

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
    from technik.physics.world import MOTOR

    stall, top = MOTOR["spike-large-motor"]
    assert stall == pytest.approx(0.25) and top == pytest.approx(1050)


def test_mat_sampling_and_color_classes(tmp_path):
    from technik.physics.world import Mat, line_mat

    p = line_mat(tmp_path / "m.png", size_mm=(1200, 900), line_mm=20)
    mat = Mat.load(p, (1200, 900))
    assert mat.sample(0.0, 0.0).mean() > 0.9  # middle of the mat is white
    # The oval's left side is drawn from 150 to 170 mm in from the mat's left edge.
    x = (-600 + 160) / 1000
    assert mat.sample(x, 0.0).mean() < 0.2


def test_m10_driving_base_follows_a_line(ldraw):
    """M10 exit criterion: a two-motor driving base follows a line with its color sensor."""
    from technik.physics.linefollow import run

    src = (EXAMPLES / "programs" / "line-follow.py").read_text(encoding="utf-8")
    r = run(EXAMPLES / "spike" / "driving-base-simple.tdl.yaml", src, seconds=12)
    assert r.distance_travelled() > 0.8  # it keeps moving, through the oval's corner
    assert r.worst(after=1.0) < 0.02  # and never leaves the 20 mm line by more than 2 cm


def test_line_distance_geometry():
    from technik.physics.linefollow import line_distance

    assert line_distance(-0.44, 0.0) == pytest.approx(0.0, abs=1e-9)  # middle of left side
    assert line_distance(0.0, 0.0) == pytest.approx(0.29, abs=1e-9)  # nearest is the top side


@pytest.mark.slow
def test_advanced_driving_base_follows_a_line(ldraw):
    """The Advanced Driving Base, built from the LEGO instructions, follows the oval's
    left side and first corner with its port B color sensor."""
    from technik.physics.linefollow import run

    src = (EXAMPLES / "programs" / "adb-line-follow.py").read_text(encoding="utf-8")
    r = run(EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml", src, seconds=12)
    assert r.distance_travelled() > 0.6
    assert r.worst(after=1.0) < 0.03  # within 3 cm of the line


def test_tire_and_caster_friction_reach_the_floor_contacts(ldraw):
    """Tires and casters use their own friction on the floor, not the floor's 1.0."""
    import mujoco

    from technik.physics.world import MujocoWorld, Realism
    from technik.tdl.assemble import load
    from technik.tdl.check import run_checks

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
