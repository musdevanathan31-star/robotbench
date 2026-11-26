"""Rack and pinion: mesh detection, kinematics and the MuJoCo coupling."""

import math

import numpy as np
import pytest

from .conftest import DATA

pytestmark = pytest.mark.library
EXAMPLES = DATA.parent.parent / "examples"
MODEL = DATA / "models" / "rack-and-pinion.tdl.yaml"
TRAVEL = math.pi * 15.0 / 2  # LDU for 90 degrees of a 12-tooth gear


def _load():
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(MODEL)
    return a, analyze(a)


def _rack_point(asm):
    inst = asm.instances["rack"]
    return (inst.matrix @ inst.part.gear.frame())[:3, 3]


def test_rack_teeth_face_and_pitch_line(ldraw):
    from robotbench.parts.catalog import default_catalog

    g = default_catalog().get("rack-13").gear
    assert g.gear_type == "rack" and g.radius == 0
    assert np.allclose(g.axis, [1, 0, 0]) and np.allclose(g.ref, [0, -1, 0])
    assert np.allclose(g.center, [0, -5, 0])


def test_pinion_meshes_with_the_rack(ldraw):
    from robotbench.tdl.check import describe, run_checks

    a, _ = _load()
    mech = run_checks(a)
    assert [d.code for d in a.diagnostics] == []
    assert [(m.a, m.b, m.kind) for m in mech.meshes] == [("rack", "pinion", "rack")]
    assert mech.dof == 1
    assert "pinion (12) -> rack, rack and pinion, 37.7 mm of travel per turn" in describe(a, mech)


def test_pinion_off_the_pitch_line_reports_e203(ldraw):
    from robotbench.tdl.assemble import loads
    from robotbench.tdl.check import run_checks

    # A 20-tooth gear in the same place sits too close to the rack.
    text = MODEL.read_text(encoding="utf-8").replace("gear-12-double-bevel", "gear-20-double-bevel")
    a = loads(text)
    run_checks(a, collisions=False)
    e203 = [d.message for d in a.diagnostics if d.code == "E203"]
    assert e203 == [
        "gear-20-double-bevel 'pinion' and rack-7 'rack' don't mesh: the gear's center is "
        "0.75 studs from the rack's pitch line, and its 20 teeth need 1.25."
    ]


def test_game_module_rack_has_no_overlap(ldraw):
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    a = load(EXAMPLES / "spike" / "competition" / "game-module" / "game-module.tdl.yaml")
    mech = run_checks(a)
    assert "E301" not in [d.code for d in a.diagnostics]
    assert any(m.kind == "rack" for m in mech.meshes)


def test_kinematics_moves_the_rack_by_the_pitch_radius(ldraw):
    from robotbench.solve.kinematics import simulate

    a, mech = _load()
    frames = simulate(mech, {"pinion_axle": 90.0}, seconds=1.0, fps=30)
    g = mech.group("rack")
    p0 = _rack_point(a)
    t = frames.poses[-1, g]
    moved = t[:3, :3] @ p0 + t[:3, 3] - p0
    assert float(np.linalg.norm(moved)) == pytest.approx(TRAVEL, abs=0.5)
    # Along the rack, not across it.
    travel = (a.instances["rack"].matrix @ a.instances["rack"].part.gear.frame())[:3, 2]
    assert abs(float(moved @ travel)) == pytest.approx(TRAVEL, abs=0.5)


def test_mujoco_couples_the_slide_to_the_hinge(ldraw):
    mujoco = pytest.importorskip("mujoco")
    from robotbench.physics.world import IDEAL, LDU, to_mjcf

    a, mech = _load()
    xml, names = to_mjcf(a, mech, real=IDEAL, floor=False)
    assert len(names["meshes"]) == 1
    _, _, _, ga, gb, _, _ = names["meshes"][0]
    joints = {g: f"j{g}" for g in (ga, gb)}
    model = mujoco.MjModel.from_xml_string(xml)
    kinds = {g: model.jnt_type[model.joint(j).id] for g, j in joints.items()}
    pin = next(g for g, k in kinds.items() if k == mujoco.mjtJoint.mjJNT_HINGE)
    rack = next(g for g, k in kinds.items() if k == mujoco.mjtJoint.mjJNT_SLIDE)
    # Turn the pinion with a stiff position servo and read the rack's slide.
    servo = f'<actuator><position joint="{joints[pin]}" kp="2" kv="0.05"/></actuator>\n</mujoco>'
    model = mujoco.MjModel.from_xml_string(xml.replace("</mujoco>", servo))
    model.opt.gravity[:] = 0
    data = mujoco.MjData(model)
    data.ctrl[0] = math.pi / 2
    for _ in range(3000):
        mujoco.mj_step(model, data)
    q_pin = data.qpos[model.jnt_qposadr[model.joint(joints[pin]).id]]
    q_rack = data.qpos[model.jnt_qposadr[model.joint(joints[rack]).id]]
    assert q_pin == pytest.approx(math.pi / 2, abs=0.01)
    assert abs(q_rack) / LDU == pytest.approx(TRAVEL, abs=0.5)
