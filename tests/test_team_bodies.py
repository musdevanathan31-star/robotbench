"""Team equipment and team pieces in studio runs: an attachment with ``mount: []`` is a free
body the robot pushes (M03's push frame), and a start position's ``pieces`` put a team piece
on the field resting on its attachment (M13's keystone species)."""

from __future__ import annotations

import asyncio

import numpy as np
import pytest

from .conftest import needs_attachments

M03 = "M03 push frame"
M13 = "M13 short arm"
FRAME = "m03-flip-the-rock"
PIECE = "piece:keystone-species"


def test_attachment_key_keeps_pushed_attachments_and_pieces():
    from robotbench.studio.live import TeamPiece, attachment_key

    key = attachment_key(
        [
            {"file": "attachments/frame.tdl.yaml", "mount": []},
            {"file": "attachments/arm.tdl.yaml"},
            {"file": "attachments/hook.tdl.yaml", "mount": ["{mount: ATT.a, on: b.c}"]},
        ],
        [{"slot": "keystone-species", "file": "pieces/keystone-species.tdl.yaml"}],
    )
    assert key == (
        ("attachments/frame.tdl.yaml", None),
        ("attachments/arm.tdl.yaml", ()),
        ("attachments/hook.tdl.yaml", ("{mount: ATT.a, on: b.c}",)),
        ("pieces/keystone-species.tdl.yaml", TeamPiece("keystone-species")),
    )


def test_pushed_attachment_with_its_own_mount_stays_on_the_robot(tmp_path):
    from robotbench.studio.live import TeamPiece, split_attachments

    (tmp_path / "frame.tdl.yaml").write_text("tdl: 0.1\nparts: {}\n", encoding="utf-8")
    (tmp_path / "hook.tdl.yaml").write_text(
        "tdl: 0.1\nparts: {}\nmount:\n  - {mount: ATT.a, on: b.c}\n", encoding="utf-8"
    )
    mounted, free = split_attachments(
        (
            ("frame.tdl.yaml", None),
            ("hook.tdl.yaml", None),
            ("piece.tdl.yaml", TeamPiece("keystone-species", "reach")),
        ),
        tmp_path,
    )
    assert mounted == (("hook.tdl.yaml", ()),)
    assert [(n, k) for n, k, _f, _p in free] == [
        ("frame", "equipment"),
        ("piece:keystone-species", "team-piece"),
    ]
    assert free[1][3].on == "reach"


@pytest.fixture(scope="module")
def project(tmp_path_factory):
    from robotbench.studio import missionrun as mr

    return mr.new_bioglow_project(tmp_path_factory.mktemp("team-bodies"))


@needs_attachments
def test_bioglow_positions_carry_the_frame_and_the_keystone_species(project):
    from robotbench.studio import live
    from robotbench.studio import missionrun as mr

    m03 = mr.find_position(project, M03)
    assert m03["attachments"] == [{"file": f"attachments/{FRAME}.tdl.yaml", "mount": []}]
    m13 = mr.find_position(project, M13)
    assert m13["pieces"] == [
        {"slot": "keystone-species", "file": "pieces/keystone-species.tdl.yaml"}
    ]
    assert (project / "pieces" / "keystone-species.tdl.yaml").exists()
    names = [e.name for e in live.position_extras(project, mr.positions(project))]
    assert names == [FRAME, PIECE]


def _robot(tab, root, name):
    from robotbench.studio import live
    from robotbench.studio import missionrun as mr

    pos = mr.find_position(root, name)
    key = live.attachment_key(pos.get("attachments"), pos.get("pieces"))
    return pos, asyncio.run(tab.run_robot(key))


@needs_attachments
@pytest.mark.library
def test_frame_isnt_part_of_the_robot_and_the_piece_rests_on_the_arm(project, ldraw):
    from robotbench.studio import missionrun as mr

    tab, _owner = mr._make_tab(project)
    _pos, m03 = _robot(tab, project, M03)
    assert not any(i["id"].startswith("att") for i in m03.instances)
    assert [(e.name, e.kind, e.on) for e in m03.extras] == [(FRAME, "equipment", "")]
    _pos, m13 = _robot(tab, project, M13)
    assert [(e.name, e.kind) for e in m13.extras] == [(PIECE, "team-piece")]
    # The piece sits on the tip of the 7 beam, which moves with the arm.
    on = m13.extras[0].on
    reach = m13.mech.group_of[("att1/arm/reach", "main")]
    assert m13.mech.group_of[(on, "main")] == reach


def _start(sim, rob, pos, tab):
    from robotbench.studio import field, live

    ref = field.reference(rob.asm, rob.mech)
    start = field.start_from_mat(float(pos["x"]), float(pos["y"]), float(pos["heading"]), ref)
    settings = live.Settings(physics=True, mat="field", seed=1)
    sim.use_robot(rob)
    return live.RunWorld(rob, settings, start, tab.field_mat(), field=sim, seed=1)


def _settle(world, seconds):
    """Step the field with every motor holding its angle, as the hub does before a program
    moves it."""
    w = world.hub_world
    ports = (world.robot.asm.document.electronics or {}).get("ports") or {}
    refs = {}
    for part in ports.values():
        try:
            refs[str(part)] = (w.motor_angle(str(part))[0], 0.0)
        except KeyError:  # a sensor
            continue
    for _ in range(int(seconds / 0.01)):
        w.step(0.01, refs)


@pytest.mark.slow
@pytest.mark.library
def test_runs_put_the_piece_on_the_arm_and_the_frame_on_the_mat(project, ldraw):
    pytest.importorskip("mujoco")
    from robotbench.studio import missionrun as mr

    tab, _owner = mr._make_tab(project)
    pos13, m13 = _robot(tab, project, M13)
    sim = tab.field_sim(m13)
    assert {e.name for e in sim.extras} == {FRAME, PIECE}

    world = _start(sim, m13, pos13, tab)
    bodies = world.field_state().bodies
    assert bodies[PIECE].kind == "team-piece"
    w = sim.world
    robot0 = np.array(w.pose_of("robot")[:2])
    piece = next(o for o in w.field_models() if o.name == PIECE)
    com0 = w.data.xipos[piece.root] * 1000
    # On the arm's tip: about 120 mm ahead of the robot's middle and well off the mat.
    assert com0[2] > 70
    assert np.hypot(*(com0[:2] - robot0)) > 80
    _settle(world, 1.0)
    com1 = w.data.xipos[piece.root] * 1000
    assert np.linalg.norm(com1 - com0) < 3, "the piece rests on the beam"

    pos03, m03 = _robot(tab, project, M03)
    assert tab.field_sim(m03) is sim  # the field already has the frame
    world = _start(sim, m03, pos03, tab)
    bodies = world.field_state().bodies
    assert bodies[FRAME].kind == "equipment"
    _settle(world, 0.5)
    rx, ry, _h = w.pose_of("robot")
    fx, fy, _fh = w.pose_of(FRAME)
    frame = next(o for o in w.field_models() if o.name == FRAME)
    # The robot faces north, and the frame stands on the mat in front of it.
    assert abs(fx - rx) < 30 and fy > ry
    assert w.data.xipos[frame.root][2] * 1000 < 30
    # M13's piece waits west of the mat's left wall.
    assert world.field_state().bodies[PIECE].position[0] < sim.environment.walls_mm[0]
