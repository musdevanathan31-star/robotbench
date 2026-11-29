"""The studio's FLL field: the BIOGLOW scene, start positions in mat millimeters, the BIOGLOW
starting project and the recent-projects cleanup."""

import json
import math
import re

import numpy as np
import pytest

from .conftest import DATA, needs_attachments

EXAMPLES = DATA.parent.parent / "examples"
FIELD = EXAMPLES / "environments" / "bioglow-2026"
# The older BIOGLOW field folder. It keeps field.tdl.yaml, which make_field.py builds from
# FIELD. Its own environment.yaml and models/ are being removed, so the old-format test
# skips once they're gone.
LEGACY = EXAMPLES / "fll" / "bioglow" / "field"
MISSIONS = EXAMPLES / "fll" / "bioglow" / "handouts" / "missions.yaml"


@pytest.fixture(autouse=True)
def recent_list(tmp_path, monkeypatch):
    """Keep the recent-projects list out of the user's cache."""
    from robotbench.studio import project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")


# --- reading the environment ------------------------------------------------------------


@needs_attachments
def test_read_field_bioglow():
    from robotbench.studio import field

    info = field.read_field(FIELD)
    assert info.inside_mm == (2362.0, 1143.0)
    assert info.mat_size_mm == (2000.0, 1143.0)
    assert info.mat_offset_mm == (181.0, 0.0)
    assert info.walls_mm == (-181.0, 0.0, 2181.0, 1143.0)
    assert info.wall_height_mm == 64 and info.wall_thickness_mm == 38
    assert info.surface_mm == (2438.0, 1219.0)
    assert info.mat_image is not None and info.mat_image.exists()
    ids = [m[0] for m in info.models]
    assert len(ids) == 15 and len(set(ids)) == 15  # M06 and M07 share one model
    # M13 sits on the mine dock as set up in dock_setup.
    m13 = next(m for m in info.models if m[0] == "m13")
    assert m13[2] == pytest.approx([1888.5, 1036.2, 45.0])


def test_area_outlines():
    from robotbench.studio import field

    areas = {a["name"]: a for a in field.area_outlines(field.read_field(FIELD))}
    left = areas["launch-left"]["lines"][0]
    assert left[0] == [0.0, 0.0]
    radii = [math.hypot(x, y) for x, y in left[1:]]
    from ruamel.yaml import YAML

    env = YAML(typ="safe").load((FIELD / "environment.yaml").read_text(encoding="utf-8"))
    radius = env["areas"]["launch-left"]["arc"]["radius"]
    assert max(radii) == pytest.approx(radius, abs=0.2)
    assert all(x >= -1e-9 and y >= -1e-9 for x, y in left)  # the quarter on the mat
    right = areas["launch-right"]["lines"][0]
    assert all(x <= 2000 + 1e-9 for x, _ in right)
    assert len(areas["home-left"]["lines"]) == 1
    assert set(areas) == {"launch-left", "launch-right", "home-left", "home-right"}


def test_read_field_docks():
    """The project's dock choice moves the dock models; docks it leaves out keep the
    environment's default."""
    from robotbench.studio import field, project

    farm, city = [1000.2, 628.2], [1280.1, 90.8]
    default = {m[0]: m[2] for m in field.read_field(FIELD).models}
    chosen = {m[0]: m[2] for m in field.read_field(FIELD, project.BIOGLOW_DOCKS).models}
    # The environment's defaults: mine M13, city M14, farm M15.
    assert default["m14"][:2] == pytest.approx(city, abs=0.1)
    assert default["m15"][:2] != pytest.approx(city, abs=1)
    # The handouts have mine M13, farm M14 and city M15.
    assert chosen["m13"] == pytest.approx(default["m13"])
    assert chosen["m14"][:2] == pytest.approx(farm, abs=0.1)
    assert chosen["m15"][:2] != pytest.approx(default["m15"][:2], abs=1)


@pytest.mark.skipif(
    not (LEGACY / "environment.yaml").exists(), reason="the old BIOGLOW field format is gone"
)
def test_read_field_legacy():
    from robotbench.studio import field

    info = field.read_field(LEGACY)
    assert info.inside_mm == (2362.0, 1143.0) and info.mat_offset_mm == (181.0, 0.0)
    assert info.mat_image is not None and info.mat_image.exists()
    # The models come from the folder FieldWorld reads, one per physical model with
    # FieldWorld's names, so a live run can move them. M06 and M07 are one model.
    assert info.physics is not None and info.physics.name == "bioglow-2026"
    ids = [m[0] for m in info.models]
    assert len(ids) == 15 and "m06" in ids and "m07" not in ids and "tree" in ids


def test_project_docks():
    """project.yaml's docks, or the team's BIOGLOW choice for a project without them."""
    from robotbench.studio import field

    team = {"mine": "m13", "farm": "m14", "city": "m15"}
    assert field.project_docks({}, FIELD) == team
    assert field.project_docks({"docks": {"city": "m14"}}, FIELD) == {"city": "m14"}
    assert field.physics_folder(FIELD) == FIELD


@needs_attachments
def test_mat_placement_in_mujoco():
    """The mat's south-west corner is the MuJoCo origin, so mat mm are world mm."""
    from PIL import Image

    from robotbench.studio import field

    info = field.read_field(FIELD)
    mat = field.physics_mat(info)
    img = np.asarray(Image.open(info.mat_image).convert("RGB"), float) / 255.0
    h, w = img.shape[:2]
    for x_mm, y_mm in [(1000, 571.5), (300, 200), (1800, 1000)]:
        px = int(x_mm / 2000 * w)
        py = int((1143 - y_mm) / 1143 * h)
        got = mat.sample(x_mm / 1000, y_mm / 1000)
        r = max(1, int(5 / 2000 * w))
        want = img[py - r : py + r + 1, px - r : px + r + 1].reshape(-1, 3).mean(0)
        assert got == pytest.approx(want, abs=0.03)
    # Off the mat to the west is the bare table, which reads white.
    assert mat.sample(-0.05, 0.5) == pytest.approx(np.ones(3))


# --- start positions --------------------------------------------------------------------


def test_start_from_mat_round_trip():
    from robotbench.studio import field

    ref = field.Reference((-32.0, 0.0), 0.0)
    s = field.start_from_mat(190, 140, 0, ref)
    assert (s.x, s.y, s.heading) == (222.0, 140.0, 0.0)
    s = field.start_from_mat(330, 140, 180, ref)
    assert s.x == pytest.approx(298) and s.y == pytest.approx(140)
    ref = field.Reference((-32.0, 5.0), 90.0)
    for pose in [(190, 140, 0), (1670, 110, 90), (330, 140, 180), (270, 170, 60)]:
        back = field.mat_from_start(field.start_from_mat(*pose, ref), ref)
        assert [back["x"], back["y"], back["heading"] % 360] == pytest.approx(list(pose), abs=0.1)


@pytest.mark.slow
def test_adb_reference(ldraw):
    """The Advanced Driving Base drives toward +x as placed, with its wheels 32 mm behind
    its origin. The first drive motor in port order is the left one."""
    from robotbench.studio import field
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml")
    ref = field.reference(asm, run_checks(asm, collisions=False))
    assert ref.forward == pytest.approx(0.0, abs=0.01)
    assert ref.point == pytest.approx((-32.0, 0.0), abs=0.01)


# --- the field scene ----------------------------------------------------------------------


@pytest.fixture(scope="module")
def bioglow_scene(tmp_path_factory, ldraw):
    from robotbench.studio import field

    folder = tmp_path_factory.mktemp("fields")
    old = field.cache_file
    field.cache_file = lambda info: folder / f"{field.cache_key(info)}.json"
    try:
        cold = field.scene(FIELD)
        warm = field.scene(FIELD)
    finally:
        field.cache_file = old
    return cold, warm


def _ldraw(m16: list[float]) -> np.ndarray:
    from robotbench.export.gltf import C4, C4_INV

    return C4_INV @ np.array(m16, float).reshape(4, 4).T @ C4


def _rot(rx: float, ry: float, rz: float) -> np.ndarray:
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    x = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    y = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    z = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]])
    return z @ y @ x


@pytest.mark.slow
def test_field_scene_instances(bioglow_scene):
    cold, warm = bioglow_scene
    assert not cold["cached"] and warm["cached"]
    assert warm["instances"] == cold["instances"]
    assert len(cold["models"]) == 15
    assert all(m["parts"] > 0 for m in cold["models"])
    parts = sum(m["parts"] for m in cold["models"])
    # The report counts hidden parts, such as the slide guide under the M06 sled, and the
    # scene doesn't draw them.
    from robotbench.studio import field
    from robotbench.tdl.assemble import load

    hidden = sum(
        sum(i.hidden for i in load(path).placed()) for _, path, _ in field.read_field(FIELD).models
    )
    assert len(cold["instances"]) >= parts - hidden > 2000
    assert {i["model"] for i in cold["instances"]} == {m["id"] for m in cold["models"]}
    assert all(re.match(r"^[a-z0-9_.~()+-]+-\d+$", i["mesh"]) for i in cold["instances"])
    assert cold["table"]["mat_offset_mm"] == [181.0, 0.0]
    assert cold["mat"] == {"size_mm": [2000.0, 1143.0], "image": True}
    # Every part sits on or above the mat: LDraw y at most a little below 0.
    ys = [_ldraw(i["m"])[1, 3] for i in cold["instances"]]
    assert max(ys) < 40  # LDU below the mat surface, for parts whose origin is in a stud
    json.dumps(cold)


@pytest.mark.slow
def test_field_scene_matches_field_tdl(bioglow_scene):
    """Each model's anchor part lands where field.tdl.yaml (make_field.py) puts it."""
    from ruamel.yaml import YAML

    from robotbench.studio import field
    from robotbench.tdl.assemble import load

    cold, _ = bioglow_scene
    by_id = {i["id"]: i for i in cold["instances"]}
    # make_field.py builds field.tdl.yaml from FIELD with the environment's default docks,
    # the same docks the scene uses here. "as" is the plain model id; "use" has a field-
    # prefix.
    text = (LEGACY / "field.tdl.yaml").read_text(encoding="utf-8")
    connect = YAML(typ="safe").load(text)["connect"]
    files = {mid: path for mid, path, _ in field.read_field(FIELD).models}
    checked = 0
    for c in connect:
        mid = c["as"]
        if mid not in ("m01", "m03", "m12", "m13", "m15"):
            continue
        asm = load(files[mid])
        anchor = asm.anchor or next(i.id for i in asm.instances.values() if i.matrix is not None)
        body = asm.instances[anchor].part.body("main").matrix
        m = _ldraw(by_id[f"{mid}/{anchor}"]["m"]) @ np.linalg.inv(body)
        assert m[:3, 3] / 20 == pytest.approx(c["pose"]["pos"], abs=1e-3)
        assert m[:3, :3] == pytest.approx(_rot(*c["pose"]["rot"]), abs=1e-3)
        checked += 1
    assert checked == 5


# --- the BIOGLOW starting project ---------------------------------------------------------


@needs_attachments
def test_bioglow_project(tmp_path):
    from ruamel.yaml import YAML

    from robotbench.studio import project

    p = project.new_project(tmp_path, "BIOGLOW 2026-27", "bioglow")
    assert p.environment() == FIELD.resolve()
    atts = sorted(f.name for f in (p.root / "attachments").iterdir())
    assert atts == sorted(f.name for f in (EXAMPLES / "fll" / "bioglow").glob("*.tdl.yaml"))
    progs = sorted(f.name for f in (p.root / "programs").iterdir())
    src = EXAMPLES / "fll" / "bioglow" / "handouts" / "programs"
    from robotbench.studio.tests_tab import DRIVING_EXAMPLES

    driving = [plain for _, plain in DRIVING_EXAMPLES]
    assert progs == sorted([f.name for f in src.glob("*.llsp3")] + driving)
    missions = YAML(typ="safe").load(MISSIONS.read_text(encoding="utf-8"))
    runs = sum(len(m.get("runs") or []) for m in missions.values())
    rows = project.read_positions(p.root)
    assert len(rows) == runs
    first = rows[0]
    assert first["name"] == "M01 push bar"
    m01 = missions["m01"]["runs"][0]["start"]
    want = ("launch-left", m01["x"], m01["y"], m01["heading"])
    assert (first["area"], first["x"], first["y"], first["heading"]) == want
    assert first["attachments"][0]["file"] == "attachments/m01-drone-survey.tdl.yaml"
    assert len(first["attachments"][0]["mount"]) == 2
    assert first["program"] == "m01.llsp3"
    m11 = [r for r in rows if r["name"].startswith("M11")]
    assert [r["program"] for r in m11] == ["m11_run1.llsp3", "m11_run2.llsp3"]
    assert {r["area"] for r in rows} == {"launch-left", "launch-right"}
    for r in rows:
        for a in r["attachments"]:
            assert (p.root / a["file"]).exists()
    opened = project.open_project(p.root)
    assert opened.settings["last"]["start_position"] == "M01 push bar"
    assert opened.docks() == {"mine": "m13", "farm": "m14", "city": "m15"}
    # The robot is the Advanced Driving Base with its imports in the project's library.
    assert (p.root / "library" / "advanced-driving-base").is_dir()


# --- recent projects ------------------------------------------------------------------------


def test_prune_recent(tmp_path, monkeypatch):
    from robotbench.studio import project

    keep = project.new_project(tmp_path, "Keep", "empty")
    scratch_parent = tmp_path / "scratchpad"
    scratch_parent.mkdir()
    scratch = project.new_project(scratch_parent, "Check", "empty")
    gone = project.new_project(tmp_path, "Gone", "empty")
    import shutil

    shutil.rmtree(gone.root)
    # tmp_path is itself in the system temp folder, so treat only "scratchpad" as scratch.
    monkeypatch.setattr(project, "_scratch", lambda p: "scratchpad" in p.parts)
    removed = project.prune_recent()
    assert set(removed) == {str(scratch.root), str(gone.root)}
    assert [r["path"] for r in project.recent()] == [str(keep.root)]
    assert project.prune_recent() == []


def test_scratch_folders(tmp_path):
    import tempfile
    from pathlib import Path

    from robotbench.studio.project import _scratch

    assert _scratch(Path(tempfile.gettempdir()) / "x" / "Live timing")
    assert _scratch(Path("D:/temp/tmpabc/UI2"))
    assert _scratch(Path("C:/Users/a/AppData/Local/Temp/claude/s/scratchpad/Check"))
    assert not _scratch(Path("C:/Users/a/Documents/robotbench/projects/BIOGLOW 2026-27"))


# --- the server ---------------------------------------------------------------------------

READ_COLOR = """from hub import port
import color_sensor
import runloop


async def main():
    print('reflection', color_sensor.reflection(port.B))
    await runloop.sleep_ms(100)

runloop.run(main())
"""


def _until(ws, kind, timeout=120):
    import time

    end = time.time() + timeout
    while time.time() < end:
        m = ws.receive_json()
        if m.get("type") == kind:
            return m
    raise AssertionError(f"no {kind} message")


@pytest.mark.slow
def test_field_messages_and_mat_run(tmp_path, ldraw):
    """field_get sends the field, position_pick moves the start to a named position in mat
    mm, and a run on the field mat reads the mat image under the color sensor."""
    from starlette.testclient import TestClient

    from robotbench.studio.app import Studio, create_app
    from robotbench.studio.project import new_project

    proj = new_project(tmp_path, "BIOGLOW", "bioglow")
    st = Studio()
    app = create_app(st, proj.root)
    tok = next(iter(st.roots))
    with TestClient(app) as client:
        assert client.get(f"/mat/field.png?p={tok}").status_code == 200
        with client.websocket_connect(f"/ws?p={tok}&tab=t1") as ws:
            _until(ws, "project")
            ws.send_json({"type": "field_get"})
            _until(ws, "field_loading")
            msg = _until(ws, "field", timeout=300)
            assert len(msg["models"]) == 15 and msg["instances"]
            ws.send_json({"type": "position_pick", "name": "M06 rear bumper"})
            pose = _until(ws, "start_pose")
            while pose.get("position") != "M06 rear bumper":
                pose = _until(ws, "start_pose")
            assert pose["mat"] == "field"
            got = [pose["mat_pose"][k] for k in ("x", "y", "heading")]
            assert got == pytest.approx([1750, 232, 270], abs=0.2)
            ws.send_json({"type": "position_pick", "name": "M01 push bar"})
            pose = _until(ws, "start_pose")
            while pose.get("position") != "M01 push bar":
                pose = _until(ws, "start_pose")
            ws.send_json(
                {
                    "type": "run_start",
                    "name": "color.py",
                    "kind": "python",
                    "text": READ_COLOR,
                    "settings": {"physics": True, "seconds": 1, "mat": "field", "speed": 0},
                    "start": pose["start"],
                }
            )
            out = []
            while True:
                m = ws.receive_json()
                if m.get("type") == "run_frames":
                    out += [line for f in m["frames"] for line in f.get("out") or []]
                if m.get("type") in ("run_done", "run_refused"):
                    break
            assert m["type"] == "run_done" and m["reason"] in ("finished", "time-limit"), m
            line = next(t for _, t, kind in out if kind == "print")
            # A plain floor reads 100. The printed grid on white under the sensor in the red
            # launch area reads lower.
            assert 0 < int(line.split()[-1]) < 100
