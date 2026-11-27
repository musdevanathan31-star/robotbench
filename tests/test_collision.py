"""Several collision shapes per body, hand-named shapes, and arm-to-chassis contact pairs
(physics.collision, step 8 of docs/enhancements-plan.md)."""

import math

import numpy as np
import pytest

from .conftest import DATA

FIELD_2 = DATA / "environments" / "test-field-2"
ADB_BASKET = DATA / "robots" / "adb-basket.tdl.yaml"


def _inside(point: np.ndarray, hull: np.ndarray) -> bool:
    from scipy.spatial import ConvexHull

    eq = ConvexHull(hull).equations
    return bool(np.all(point @ eq[:, :3].T + eq[:, 3] <= 0))


# --- without MuJoCo ----------------------------------------------------------------------


def test_merge_pieces_keeps_a_straight_row_whole_and_an_l_in_two():
    from robotbench.physics.collision import merge_pieces

    cube = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float)
    row = [cube + [k, 0, 0] for k in range(5)]
    assert len(merge_pieces(row, touch=0.01)) == 1
    ell = [cube + [k, 0, 0] for k in range(4)] + [cube + [0, k, 0] for k in range(1, 4)]
    assert len(merge_pieces(ell, touch=0.01)) == 2
    # Past the volume ratio, a cap merges the pair that adds the least empty space.
    apart = [cube + [3 * k, 0, 0] for k in range(5)]
    assert len(merge_pieces(apart, touch=0.01)) == 5
    assert len(merge_pieces(apart, cap=2, touch=0.01)) == 2


def test_read_collision_shapes():
    from robotbench.physics.collision import Shape, read_collision, shape_for

    shapes = read_collision(
        {
            "parts": {
                "floor": "split",
                "clip": "none",
                "arm/*": "hull",
                "bar": {"capsule": ["hole[1]", "hole[9]"], "radius_mm": 4},
                "knob": {"sphere": "hole[1]", "radius_mm": 6},
            }
        }
    )
    assert shapes["floor"] == Shape("split")
    assert shape_for(shapes, "arm/boom").kind == "hull"
    assert shape_for(shapes, "knob").radius_mm == 6
    assert shape_for(shapes, "wheel") is None
    with pytest.raises(ValueError):
        read_collision({"parts": {"a": "solid"}})
    with pytest.raises(ValueError):
        read_collision({"parts": {"a": {"capsule": "hole[1]"}}})


# --- catalog parts --------------------------------------------------------------------------


def test_sidecar_next_to_an_imported_file(ldraw, tmp_path):
    """A .collision.yaml next to an imported file names that file's parts, under the name
    the main file imports it as."""
    from robotbench.physics.collision import Shape, assembly_shapes
    from robotbench.tdl.assemble import load

    (tmp_path / "arm.tdl.yaml").write_text(
        "tdl: 0.1\nname: Arm\nparts:\n  b: {part: beam-9}\nanchor: b\n", encoding="utf-8"
    )
    (tmp_path / "arm.collision.yaml").write_text(
        "parts:\n  b: {capsule: [hole[1], hole[9]], radius_mm: 4}\n", encoding="utf-8"
    )
    main = tmp_path / "robot.tdl.yaml"
    main.write_text(
        "tdl: 0.1\nname: Robot\nparts:\n  base: {part: beam-9}\nimports:\n  arm: arm.tdl.yaml\n"
        "anchor: base\nconnect:\n  - {use: arm, as: att1, pose: {pos: [0, -20, 0]}}\n",
        encoding="utf-8",
    )
    shapes = assembly_shapes(load(main))
    assert shapes == {"att1/b": Shape("capsule", ["hole[1]", "hole[9]"], 4.0)}


@pytest.mark.library
def test_frames_and_bent_beams_split_along_their_holes(ldraw):
    """A 5x7 frame gives its 4 sides, an L-beam its 2 legs and a 15-long beam 1 hull, and
    the middle of the frame's opening lies outside every hull."""
    from robotbench.parts.catalog import default_catalog
    from robotbench.physics.collision import part_pieces

    cat = default_catalog()
    frame = part_pieces(cat.get("frame-5x7"), "main", cat)
    assert len(frame) == 4
    assert len(part_pieces(cat.get("beam-L-3x5"), "main", cat)) == 2
    assert len(part_pieces(cat.get("beam-15"), "main", cat)) == 1
    middle = np.zeros(3)  # the frame's opening, in its own frame (LDU)
    assert not any(_inside(middle, h) for h in frame)
    # Each side is one solid hull: a point inside a corner hole's beam is covered.
    assert any(_inside(np.array([40.0, 0, 60.0]), h) for h in frame)


@pytest.mark.library
def test_hollow_bodies_split_and_full_bodies_keep_one_hull(ldraw):
    """The test basket's arm body fills less than 30% of its hull and gets several hulls,
    at most 16. The chassis fills more and keeps one."""
    from robotbench.physics.collision import MAX_PIECES, body_shapes
    from robotbench.physics.world import WHEEL_KINDS
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    asm = load(ADB_BASKET)
    mech = analyze(asm)
    arm = body_shapes(asm, mech, mech.group_of[("basket/floor", "main")], WHEEL_KINDS)
    assert arm.fill < 0.30
    assert 2 <= len(arm.hulls) <= MAX_PIECES
    chassis = body_shapes(asm, mech, mech.group_of[("hub", "main")], WHEEL_KINDS)
    assert chassis.fill >= 0.30 and len(chassis.hulls) == 1


@pytest.mark.library
def test_sidecar_names_shapes(ldraw, tmp_path):
    """A <model>.collision.yaml file next to a TDL file names shapes by part id: a capsule
    placed by two holes replaces the part's hull."""
    from robotbench.physics.collision import Shape, assembly_shapes, body_shapes
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    tdl = tmp_path / "bar.tdl.yaml"
    tdl.write_text(
        "tdl: 0.1\nname: Bar\nparts:\n  b: {part: beam-9}\n  c: {part: beam-9}\n"
        "anchor: b\nconnect:\n  - {stack: [b.hole[1], c.hole[1]], with: pin-friction}\n"
        "  - {stack: [b.hole[9], c.hole[9]], with: pin-friction}\n",
        encoding="utf-8",
    )
    (tmp_path / "bar.collision.yaml").write_text(
        "parts:\n  b: {capsule: [hole[1], hole[9]], radius_mm: 4}\n", encoding="utf-8"
    )
    asm = load(tdl)
    shapes = assembly_shapes(asm)
    assert shapes == {"b": Shape("capsule", ["hole[1]", "hole[9]"], 4.0)}
    mech = analyze(asm)
    s = body_shapes(asm, mech, mech.group_of[("b", "main")], (), shapes)
    assert [p.kind for p in s.primitives] == ["capsule"]
    cap = s.primitives[0]
    assert cap.size[0] == pytest.approx(0.004)
    assert 2 * cap.size[1] == pytest.approx(8 * 0.008)  # hole 1 to hole 9 is 8 studs


@pytest.mark.library
def test_a_body_whose_parts_are_all_none_has_no_shape(ldraw, tmp_path):
    """Naming every part of a body "none" leaves it with no hull. The world used to keep
    the one hull around all its parts instead."""
    from robotbench.physics.collision import body_shapes, read_collision
    from robotbench.physics.world import BuildOptions, mechanism_xml
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    tdl = tmp_path / "bar.tdl.yaml"
    tdl.write_text(
        "tdl: 0.1\nname: Bar\nparts:\n  b: {part: beam-9}\n  c: {part: beam-9}\n"
        "anchor: b\nconnect:\n  - {stack: [b.hole[1], c.hole[1]], with: pin-friction}\n"
        "  - {stack: [b.hole[9], c.hole[9]], with: pin-friction}\n",
        encoding="utf-8",
    )
    asm = load(tdl)
    mech = analyze(asm)
    g = mech.group_of[("b", "main")]
    shapes = read_collision({"parts": {"b": "none", "c": "none"}})
    s = body_shapes(asm, mech, g, (), shapes)
    assert s.none and not s.hulls and not s.primitives
    named = mechanism_xml(asm, mech, None, BuildOptions(hulls=True, shapes=shapes))
    assert g not in {gi for gi, _ in named.names["hull_geoms"]}
    plain = mechanism_xml(asm, mech, None, BuildOptions(hulls=True))
    assert g in {gi for gi, _ in plain.names["hull_geoms"]}


# --- the basket on the Advanced Driving Base ------------------------------------------------


@pytest.fixture(scope="module")
def basket(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(ADB_BASKET, FIELD_2, start=(1300, 450, 0))


def _arm(world) -> int:
    return world._owners[0].bodies[world.mech.group_of[("basket/floor", "main")]]


def _robot_overlap(world) -> float:
    """The deepest overlap (m) between two robot geoms now."""
    d = world.data
    worst = 0.0
    for k in range(d.ncon):
        c = d.contact[k]
        if world._is_robot[c.geom1] and world._is_robot[c.geom2]:
            worst = max(worst, -float(c.dist))
    return worst


@pytest.mark.slow
@pytest.mark.library
def test_arm_stops_on_the_chassis(basket):
    """The basket arm driven down into the chassis stops there with its motor at the
    stall limit and less than 1 mm of overlap. Without the arm's contact pairs it would
    swing through the chassis."""
    w = basket
    assert w._owners[0].names["arm_pairs"]
    m = w.model
    arm_pairs = [
        i for i in range(m.npair) if w._is_robot[m.pair_geom1[i]] and w._is_robot[m.pair_geom2[i]]
    ]
    act = w._act["front/motor"]
    stall, _ = w._motor_limits("front/motor")

    def lower() -> tuple[float, float]:
        w.reset(0, start=(1300, 450, 0))
        arm = _arm(w)
        r0 = w.data.xmat[arm].reshape(3, 3).copy()
        worst = 0.0
        for _ in range(150):
            a, _v = w.motor_angle("front/motor")
            w.step(0.01, {"front/motor": (a - 3.0, -300.0)})
            worst = max(worst, _robot_overlap(w))
        r = w.data.xmat[arm].reshape(3, 3)
        cos = (np.trace(r0.T @ r) - 1) / 2
        return math.degrees(math.acos(max(-1.0, min(1.0, cos)))), worst

    turned, worst = lower()
    assert 20 < turned < 60  # it moved, then stopped on the chassis
    assert abs(w.data.ctrl[act]) == pytest.approx(stall)
    assert abs(w.motor_angle("front/motor")[1]) < 1.0
    assert worst < 0.001
    # With the pairs switched off, the arm passes the chassis and goes on until the
    # basket meets the mat.
    gap = m.pair_gap[arm_pairs].copy()
    m.pair_gap[arm_pairs] = 1.0  # a contact needs a 1 m overlap
    try:
        free, _ = lower()
    finally:
        m.pair_gap[arm_pairs] = gap
    # With finer robot hulls (ROBOT_MAX_PIECES) the free arm's basket meets the mat at about
    # 46 degrees, past the 39 degree stop on the chassis.
    assert free > turned + 5
    w.reset(0)


@pytest.mark.slow
@pytest.mark.library
def test_cube_carried_in_the_basket_drops_in_the_target(basket):
    """Carry check: a loose cube carried in the basket and tipped over the target area
    ends inside it."""
    import mujoco

    from robotbench.physics.world import LDU, TO_MJ
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    w = basket
    w.reset(0, start=(1300, 450, 0))
    arm = _arm(w)
    cube = next(o for o in w.field_models() if o.name == "cube")
    # Set the cube on the basket floor, one stud in from its back wall.
    floor = w.asm.instances["basket/floor"].matrix
    on_floor = (TO_MJ @ (floor[:3, :3] @ np.array([-40.0, -10.0, 0.0]) + floor[:3, 3])) * LDU
    p = w.data.xmat[arm].reshape(3, 3) @ on_floor + w.data.xpos[arm]
    q = w.model.jnt_qposadr[w.model.joint(f"{cube.prefix}root").id]
    w.data.qpos[q : q + 3] = p + [0, 0, 0.015 - cube.center[2]]
    mujoco.mj_forward(w.model, w.data)
    program = """
from hub import port
import motor_pair, motor, runloop
async def main():
    await runloop.sleep_ms(500)
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 200, 0, velocity=300)
    await motor.run_for_degrees(port.D, -120, 300)
    await runloop.sleep_ms(1500)
runloop.run(main())
"""
    hub = VirtualHub(w.asm, w, w.env)
    heights = []
    tick = hub.tick

    def traced():
        tick()
        heights.append(float(w.data.xpos[cube.root][2]))

    hub.tick = traced
    run_program(program, hub, seconds=6, settle=0)
    assert max(heights[:100]) > 0.08  # carried in the basket, well above the mat
    assert w.state()["areas"]["cube"]["target"] == "inside"
    assert w.peak_overlap < 0.001
    w.reset(0)
