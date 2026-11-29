"""The robot at its start position: where the physics puts it, where the page draws it after
Reset, and the check that keeps it out of the walls and the mission models
(``studio.placement``)."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from .conftest import DATA, HAS_ATTACHMENTS, NO_ATTACHMENTS

if not HAS_ATTACHMENTS:
    pytest.skip(NO_ATTACHMENTS, allow_module_level=True)

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
TEAM_DOCKS = {"mine": "m13", "farm": "m14", "city": "m15"}
M01 = "M01 push bar"


def _m01_start() -> tuple[float, float, float]:
    """missions.yaml's M01 push bar start: the point between the wheels, heading 0 = east."""
    from ruamel.yaml import YAML

    text = (EXAMPLES / "fll" / "bioglow" / "handouts" / "missions.yaml").read_text(encoding="utf-8")
    s = YAML(typ="safe").load(text)["m01"]["runs"][0]["start"]
    return (float(s["x"]), float(s["y"]), float(s["heading"]))


M01_MAT = _m01_start()


# --- the check itself, with made-up shapes -----------------------------------------------


def _square(x, y, half):
    return np.array([[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]])


def _robot(parts):
    """A RobotShape from (polygon, z0, z1, owner) in the robot's own frame."""
    from robotbench.studio import placement

    r = placement.RobotShape.__new__(placement.RobotShape)
    r.polys = [np.asarray(p, float) for p, *_ in parts]
    r.z = np.array([[z0, z1] for _, z0, z1, _ in parts], float)
    r.owner = [o for *_, o in parts]
    return r


def _field(models=()):
    from robotbench.studio import placement

    shapes = [placement.Shape(_square(x, y, h), 0.0, 80.0, mid) for mid, x, y, h in models]
    return placement.Field((0.0, 0.0, 2000.0, 1143.0, 64.0), shapes, {"m01": "M01 Drone Survey"})


ROBOT = [
    (_square(0, 0, 90), 0.0, 100.0, "robot"),
    (np.array([[90, -90], [200, -90], [200, -40], [90, -40]], float), 10.0, 40.0, "attachment"),
]
NAMES = {"robot": "The robot", "attachment": "The push bar"}


def test_a_clear_start_has_no_messages():
    from robotbench.studio import placement
    from robotbench.studio.live import Start

    assert placement.problems(_robot(ROBOT), _field(), Start(500, 500, 0)) == []


def test_a_robot_in_the_south_wall_says_which_wall_and_how_far():
    from robotbench.studio import placement
    from robotbench.studio.live import Start

    found = placement.problems(_robot(ROBOT), _field(), Start(300, 78, 0))
    assert [p.text(NAMES) for p in found] == [
        "The robot is in the bottom wall. Move it up 2 cm."
    ]


def test_an_attachment_in_a_mission_model_names_both():
    from robotbench.studio import placement
    from robotbench.studio.live import Start

    fld = _field([("m01", 600, 400, 30)])
    found = placement.problems(_robot(ROBOT), fld, Start(400, 450, 0))
    assert [p.text(NAMES) for p in found] == [
        "The push bar is inside the M01 Drone Survey model. Move it 3 cm away."
    ]
    # A part higher than the model passes over it.
    high = _robot([(ROBOT[1][0], 90.0, 120.0, "attachment")])
    assert placement.problems(high, fld, Start(400, 450, 0)) == []


def test_a_drag_stops_at_the_wall():
    from robotbench.studio import placement
    from robotbench.studio.live import Start

    rob, fld = _robot(ROBOT), _field()
    stop = placement.clear_along(rob, fld, Start(300, 300, 0), Start(300, 0, 0))
    assert stop.y == pytest.approx(90, abs=0.6)  # touching, within TOL_MM
    assert placement.problems(rob, fld, stop) == []


def test_push_against_the_wall_squares_the_robot_and_touches_the_nearest_wall():
    from robotbench.studio import placement
    from robotbench.studio.field import Reference
    from robotbench.studio.live import Start

    rob, fld = _robot(ROBOT), _field()
    s, wall = placement.push_to_wall(rob, fld, Start(400, 140, 7), Reference())
    assert wall == "south"
    assert s.heading == 0
    assert s.y == pytest.approx(90 + placement.CLEAR_MM, abs=0.01)
    assert placement.problems(rob, fld, s) == []


# --- BIOGLOW M01 push bar: physics start, page start after Reset, placement check ------


@pytest.fixture(scope="module")
def m01(ldraw, tmp_path_factory):
    """The BIOGLOW project's robot with the M01 push bar, and its start."""
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live
    from robotbench.studio import project as projects

    root = tmp_path_factory.mktemp("bioglow")
    proj = projects.new_project(root, "BIOGLOW", "bioglow")
    pos = next(p for p in projects.read_positions(proj.root) if p["name"] == M01)
    assert (pos["x"], pos["y"], pos["heading"]) == M01_MAT
    cat = default_catalog()
    rob = live.load_robot(
        proj.robot, cat, None, live.attachment_key(pos["attachments"]), proj.root
    )
    ref = field.reference(rob.asm, rob.mech)
    return {"proj": proj, "robot": rob, "catalog": cat, "ref": ref, "start": field.start_from_mat(*M01_MAT, ref)}


def _wheel_mid_gltf(rob, mats) -> np.ndarray:
    """The point between the drive wheels in glTF meters, from instance matrices."""
    from robotbench.testing.world import drive_motors

    pts = []
    for mid in drive_motors(rob.asm, rob.mech)[:2]:
        g = rob.mech.group_of.get((mid, "output"))
        inst = next(
            i for i in rob.instances if i["group"] == g and i["part"] and "wheel" in i["id"]
        )
        pts.append(mats[inst["id"]][:3, 3])
    return (pts[0] + pts[1]) / 2


@pytest.mark.library
def test_floor_height_is_the_lowest_point_in_meters(m01):
    # About 44 mm under the model origin for the Advanced Driving Base. It was -110 when
    # LDU corners went through a glTF matrix, which put the robot 110 m up after Reset.
    assert -0.08 < m01["robot"].floor_y < -0.02


@pytest.mark.library
def test_after_reset_the_page_draws_the_robot_at_the_start(m01):
    """Reset draws run_started's instances with the start move of program.js startMatrix:
    turn by heading about glTF y, then move (x/1000, -floor_y, -y/1000)."""
    from robotbench.studio import live

    rob, start = m01["robot"], m01["start"]
    run = live.LiveRun(rob, live.Program("p.py", "python", ""), live.Settings(), start)
    msg = run.started_message()
    a = math.radians(msg["start"]["heading"])
    s = np.eye(4)
    s[:3, :3] = [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]
    s[:3, 3] = [msg["start"]["x"] / 1000, -msg["floor_y"], -msg["start"]["y"] / 1000]
    mats = {i["id"]: s @ np.array(i["m"], float).reshape(4, 4).T for i in msg["instances"]}
    assert len(mats) == len(rob.instances) and all(np.isfinite(m).all() for m in mats.values())
    mid = _wheel_mid_gltf(rob, mats)
    assert mid[0] * 1000 == pytest.approx(M01_MAT[0], abs=5)
    assert -mid[2] * 1000 == pytest.approx(M01_MAT[1], abs=5)
    # Standing on the mat: the lowest point of the robot is at y = 0.
    from robotbench.studio import placement

    shape = placement.RobotShape(rob, m01["catalog"])
    assert shape.z[:, 0].min() == pytest.approx(0.0, abs=1e-6)
    low = min(m[1, 3] for m in mats.values())
    assert -0.1 < low < 0.1  # every part near the mat, not 110 m up


@pytest.mark.library
def test_m01_start_is_clear_of_walls_and_models(m01):
    from robotbench.environment.load import load
    from robotbench.studio import field, placement

    info = field.read_field(BIOGLOW, TEAM_DOCKS)
    data = field.load_instances(info, subprocess_ok=False, catalog=m01["catalog"])
    labels = {m.id: m.name for m in load(BIOGLOW).env.models}
    fld = placement.field_shapes(info, data["instances"], m01["catalog"], labels)
    rob = placement.RobotShape(m01["robot"], m01["catalog"])
    assert placement.problems(rob, fld, m01["start"]) == []
    # At y 60 the push bar, 140 mm right of the wheels, is 8 cm into the south wall.
    bad = field.start_from_mat(190, 60, 0, m01["ref"])
    texts = [p.text({"robot": "The robot", "attachment": "The push bar"}) for p in placement.problems(rob, fld, bad)]
    assert texts and texts[0].endswith("is in the bottom wall. Move it up 8 cm.")
    # Pushed against the wall, the push bar is 0.5 mm from it.
    s, wall = placement.push_to_wall(rob, fld, m01["start"], m01["ref"])
    assert wall == "south" and placement.problems(rob, fld, s) == []
    assert field.mat_from_start(s, m01["ref"])["y"] == pytest.approx(139.5, abs=1)
    # Driven onto the M10 spider habitat, the robot is inside it.
    on_m10 = field.start_from_mat(1110, 787, 0, m01["ref"])
    labels_hit = {p.label for p in placement.problems(rob, fld, on_m10)}
    assert any(lb.startswith("M10") for lb in labels_hit), labels_hit


@pytest.mark.slow
@pytest.mark.library
def test_physics_puts_m01_at_its_start(m01):
    """FieldWorld at t = 0: the point between the wheels at (190, 140) mm on the mat within
    5 mm, facing east within 2 degrees, standing on the mat."""
    pytest.importorskip("mujoco")
    from robotbench.studio import field, live
    from robotbench.testing.world import drive_motors

    rob, start = m01["robot"], m01["start"]
    sim = live.FieldSim(rob, field.physics_environment(BIOGLOW, TEAM_DOCKS))
    rw = live.RunWorld(
        rob, live.Settings.from_dict({"physics": True, "mat": "field"}), start, field=sim
    )
    w = rw.hub_world
    x, y, h = w.pose_of("robot")
    # pose_of gives the footprint middle; the wheels are ref.point from the model origin,
    # and the model origin is robot_center() back from the footprint middle.
    c = w.robot_center() * 1000
    a = math.radians(h)
    rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    origin = np.array([x, y]) - rot @ c[:2]
    wheels = origin + rot @ np.array(m01["ref"].point)
    assert wheels[0] == pytest.approx(M01_MAT[0], abs=5)
    assert wheels[1] == pytest.approx(M01_MAT[1], abs=5)
    assert abs(((h - M01_MAT[2] + 180) % 360) - 180) < 2
    # The drive wheels are on the mat, and nothing pushes the robot while it waits.
    assert drive_motors(rob.asm, rob.mech)
    t0 = time.perf_counter()
    import mujoco

    for _ in range(int(0.3 / w.model.opt.timestep)):
        mujoco.mj_step(w.model, w.data)
    x2, y2, h2 = w.pose_of("robot")
    assert math.dist((x, y), (x2, y2)) < 2 and abs(h2 - h) < 0.5
    assert time.perf_counter() - t0 < 120


@pytest.mark.slow
@pytest.mark.library
def test_program_tab_blocks_a_start_inside_the_wall(tmp_path, ldraw, monkeypatch):
    from starlette.testclient import TestClient

    from robotbench.studio import project
    from robotbench.studio.app import Studio, create_app

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")
    proj = project.new_project(tmp_path, "BIOGLOW", "bioglow")
    st = Studio()
    app = create_app(st, proj.root)
    tok = next(iter(st.roots))

    def until(ws, test, timeout=300):
        end = time.time() + timeout
        while time.time() < end:
            m = ws.receive_json()
            if test(m):
                return m
        raise AssertionError("no such message")

    def pose(m):
        return m.get("type") == "start_pose"

    def put(ws, y):
        ws.send_json(
            {"type": "start_set", "mat": "field", "mat_pose": {"x": 190, "y": y, "heading": 0}}
        )
        # position_pick sends start_pose twice, so skip any left over from it.
        return until(ws, lambda m: pose(m) and abs(m["mat_pose"]["y"] - y) < 0.5)

    with TestClient(app) as client, client.websocket_connect(f"/ws?p={tok}&tab=t1") as ws:
        until(ws, lambda m: m.get("type") == "project")
        ws.send_json({"type": "position_pick", "name": M01})
        m = until(ws, lambda m: pose(m) and m.get("position") == M01)
        assert m["blocked"] == []
        m = put(ws, 60)
        assert m["blocked"] and "in the bottom wall" in m["blocked"][0]
        ws.send_json(
            {
                "type": "run_start",
                "name": "m01.py",
                "kind": "python",
                "text": "",
                "settings": {"physics": True, "mat": "field", "seconds": 1, "speed": 0},
            }
        )
        refused = until(ws, lambda m: m.get("type") == "run_refused")
        assert "bottom wall" in refused["message"]
        # A drag toward the wall stops where the robot touches it.
        assert put(ws, 200)["blocked"] == []
        ws.send_json({"type": "start_move", "to": {"x": 190, "y": 0, "heading": 0}})
        m = until(ws, lambda m: pose(m) and m.get("drag"))
        assert m["blocked"] == [] and 137.5 < m["mat_pose"]["y"] < 141.5
        ws.send_json({"type": "start_push_wall"})
        m = until(ws, pose)
        assert m["blocked"] == [] and m["mat_pose"]["heading"] == 0
