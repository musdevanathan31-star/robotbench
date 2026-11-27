"""The studio app shell: project folders, mesh keys, the parse and loop caches, and the
server's HTTP and WebSocket routes."""

import statistics
import time

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"


@pytest.fixture(autouse=True)
def recent_list(tmp_path, monkeypatch):
    """Keep the recent-projects list out of the user's cache."""
    from robotbench.studio import project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")


# --- project folders -------------------------------------------------------------------


def test_new_project_makes_the_folders(tmp_path):
    from robotbench.studio.project import FOLDERS, new_project, open_project

    p = new_project(tmp_path, "Team 4 runs", "empty")
    assert p.root.name == "Team 4 runs"
    for f in FOLDERS:
        assert (p.root / f).is_dir()
    assert (p.root / "project.yaml").exists()
    assert (p.root / "positions.yaml").exists()
    assert "name: Team 4 runs" in p.robot.read_text()
    again = open_project(p.root)
    assert again.name == "Team 4 runs"
    assert again.model_files() == ["robot.tdl.yaml"]


def test_new_project_never_reuses_a_folder(tmp_path):
    from robotbench.studio.project import new_project

    a = new_project(tmp_path, "Team 4", "empty")
    b = new_project(tmp_path, "Team 4", "empty")
    c = new_project(tmp_path, "Team 4", "empty")
    assert [a.root.name, b.root.name, c.root.name] == ["Team 4", "Team 4 2", "Team 4 3"]


def test_starter_robot_copies_its_imports(tmp_path):
    from robotbench.studio.project import new_project

    p = new_project(tmp_path, "ADB", "advanced-driving-base")
    text = p.robot.read_text()
    assert "front: library/advanced-driving-base/front.tdl.yaml" in text
    for name in ("front", "left", "right", "rear"):
        assert (p.root / "library" / "advanced-driving-base" / f"{name}.tdl.yaml").exists()


def test_open_project_refuses_other_folders(tmp_path):
    from robotbench.studio.project import ProjectError, new_project, open_project

    with pytest.raises(ProjectError, match="isn't a project"):
        open_project(tmp_path)
    p = new_project(tmp_path, "T", "empty")
    with pytest.raises(ProjectError, match="outside the project"):
        p.path("../escape.tdl.yaml")


def test_recent_projects(tmp_path):
    from robotbench.studio import project

    p = project.new_project(tmp_path, "One", "empty")
    rows = project.recent()
    assert rows[0]["path"] == str(p.root) and rows[0]["found"]
    project.forget(str(p.root))
    assert project.recent() == []


# --- mesh keys and caches --------------------------------------------------------------


def test_mesh_keys_round_trip():
    from robotbench.studio.meshes import mesh_key, parse_key

    assert mesh_key("3713.dat", 71) == "3713-71"
    assert mesh_key("s\\3069bs01.dat", 0) == "s~3069bs01-0"
    assert parse_key("s~3069bs01-0") == ("s/3069bs01.dat", 0)
    assert parse_key("3713-71") == ("3713.dat", 71)
    assert parse_key("..~..~secret-1") is None
    assert parse_key("no color") is None


def test_parse_cache_sees_changed_imports(tmp_path):
    from robotbench.tdl.parse import parse_text

    sub = tmp_path / "sub.tdl.yaml"
    sub.write_text("tdl: 0.1\nparts:\n  a: {part: beam_5}\n")
    main = "tdl: 0.1\nimports: {s: sub.tdl.yaml}\nparts: {}\n"
    src = str(tmp_path / "main.tdl.yaml")
    d1, _ = parse_text(main, src)
    d2, _ = parse_text(main, src)
    assert list(d1.subassemblies["s"].parts) == list(d2.subassemblies["s"].parts) == ["a"]
    assert d1.subassemblies["s"].parts is not d2.subassemblies["s"].parts
    sub.write_text("tdl: 0.1\nparts:\n  b: {part: beam_7}\n")
    d3, _ = parse_text(main, src)
    assert list(d3.subassemblies["s"].parts) == ["b"]


@pytest.mark.library
def test_loop_cache_places_the_same(ldraw):
    import robotbench.solve.loops as loops
    from robotbench.tdl.assemble import load

    loops._SOLVED.clear()
    a = load(ADB)
    assert loops._SOLVED, "the Advanced Driving Base closes loops"
    b = load(ADB)
    for k, inst in a.instances.items():
        assert np.allclose(inst.matrix, b.instances[k].matrix, atol=1e-9)


# --- server ----------------------------------------------------------------------------


@pytest.fixture(scope="module")
def studio(ldraw, tmp_path_factory):
    from robotbench.studio.app import Studio

    return Studio(), tmp_path_factory.mktemp("meshes")


@pytest.fixture
def clients():
    """Test clients run as context managers, so every WebSocket of one client shares one
    event loop, the way uvicorn runs them."""
    from starlette.testclient import TestClient

    opened = []

    def make(app):
        c = TestClient(app)
        c.__enter__()
        opened.append(c)
        return c

    yield make
    for c in opened:
        c.__exit__(None, None, None)


def _until(ws, kinds):
    seen = []
    while True:
        m = ws.receive_json()
        seen.append(m["type"])
        assert m["type"] != "error", m
        if m["type"] in kinds:
            return m, seen


@pytest.mark.library
@pytest.mark.slow
def test_server_session(studio, clients, tmp_path):
    """Load, mesh requests, the one-tab lock, edits and the exit-criteria timings."""
    from robotbench.studio.app import create_app
    from robotbench.studio.meshes import MeshStore
    from robotbench.studio.project import new_project

    st, mesh_dir = studio
    st._meshes = MeshStore(st.catalog, mesh_dir)
    proj = new_project(tmp_path, "Timing", "advanced-driving-base")
    app = create_app(st)
    tok = st.add_root(proj.root)
    client = clients(app)
    assert client.get("/").status_code == 200
    assert client.get("/web/studio.js").status_code == 200
    assert client.get("/api/start").json()["library"] is True

    # Warm the catalog the way `robotbench studio PROJECT` does before the browser connects.
    st.prewarm(proj.root).join()

    t0 = time.perf_counter()
    with client.websocket_connect(f"/ws?p={tok}&tab=one") as ws:
        scene, seen = _until(ws, {"scene"})
        assert seen[:2] == ["project", "file"]
        assert scene["errors"] == 0
        assert len(scene["instances"]) >= 230
        keys = {i["mesh"] for i in scene["instances"]}
        for k in keys:
            r = client.get(f"/mesh/{k}.glb")
            assert r.status_code == 200 and r.content[:4] == b"glTF"
        load_s = time.perf_counter() - t0
        assert client.get("/mesh/nonexistent99-1.glb").status_code == 404

        # A second tab is told the project is open elsewhere.
        with client.websocket_connect(f"/ws?p={tok}&tab=two") as ws2:
            assert ws2.receive_json()["type"] == "locked"

        # Edits that move a pin come back as transforms only.
        text = proj.robot.read_text()
        times = []
        for n, x in enumerate((12, 13, 12, 13)):
            new = text.replace("into: front_frame.hole[13]", f"into: front_frame.hole[{x}]")
            t = time.perf_counter()
            ws.send_json({"type": "edit", "file": "robot.tdl.yaml", "text": new, "id": n + 1})
            saved, _ = _until(ws, {"saved"})
            assert saved["id"] == n + 1
            msg, _ = _until(ws, {"transforms", "scene", "diagnostics"})
            times.append(time.perf_counter() - t)
            assert msg["type"] == "transforms", msg.get("diagnostics")
            assert msg["errors"] == 0
            if n < 3:
                assert "front_frame_pin_1" in msg["m"]
        assert proj.robot.read_text() == text

        # A broken edit keeps the last good model and reports the line.
        ws.send_json({"type": "edit", "file": "robot.tdl.yaml", "text": "parts: [", "id": 9})
        msg, _ = _until(ws, {"diagnostics", "scene", "transforms"})
        assert msg["type"] == "diagnostics" and msg["kept_last"]
        assert msg["errors"] >= 1
        ws.send_json({"type": "edit", "file": "robot.tdl.yaml", "text": text, "id": 10})
        _until(ws, {"transforms", "scene"})

    edit_s = statistics.median(times[1:])
    print(f"\nload {load_s:.2f} s, edits {[round(t, 3) for t in times]}")
    assert load_s < 5.0
    assert edit_s < 1.0


@pytest.mark.library
def test_take_over(studio, clients, tmp_path):
    from robotbench.studio.app import create_app
    from robotbench.studio.project import new_project

    st, _ = studio
    proj = new_project(tmp_path, "Lock", "empty")
    client = clients(create_app(st))
    tok = st.add_root(proj.root)
    with client.websocket_connect(f"/ws?p={tok}&tab=one") as ws1:
        _until(ws1, {"scene"})
        assert (proj.root / ".studio-lock.json").exists()
        with client.websocket_connect(f"/ws?p={tok}&tab=two") as ws2:
            assert ws2.receive_json()["type"] == "locked"
            ws2.send_json({"type": "take_over"})
            _until(ws1, {"release"})
            ws1.send_json({"type": "released"})
            _until(ws1, {"released"})
            m, _ = _until(ws2, {"scene"})
            # The old tab can't save any more.
            ws1.send_json({"type": "edit", "file": "robot.tdl.yaml", "text": "x", "id": 1})
            _until(ws1, {"save_failed"})
    assert not (proj.root / ".studio-lock.json").exists()


# --- server mode ----------------------------------------------------------------------------


def test_start_names_the_command_line_project(tmp_path, monkeypatch):
    """`robotbench studio <folder>`: /api/start names that project, so the page at / opens
    it. Started with no project, it names none and the start screen stays."""
    from starlette.testclient import TestClient

    from robotbench.studio import project
    from robotbench.studio.app import Studio, create_app
    from robotbench.studio.project import new_project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")
    proj = new_project(tmp_path, "Team 4", "empty")
    st = Studio()
    with TestClient(create_app(st)) as client:
        assert client.get("/api/start").json()["start"] is None
    st.start_token = st.add_root(proj.root)
    with TestClient(create_app(st)) as client:
        assert client.get("/api/start").json()["start"] == st.start_token


def test_server_mode_needs_the_key(tmp_path):
    """--host 0.0.0.0: every request needs the access key, the link with the key sets a
    cookie, projects come only from the projects folder, and no request names a folder."""
    from starlette.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect

    from robotbench.studio.app import KEY_COOKIE, create_app, server_studio
    from robotbench.studio.project import new_project

    folder = tmp_path / "projects"
    folder.mkdir()
    proj = new_project(folder, "Team 4", "empty")
    st = server_studio(folder, key="k3y")
    app = create_app(st)
    with TestClient(app) as anon:
        assert anon.get("/").status_code == 403
        assert anon.get("/api/start").status_code == 403
        assert anon.get("/?key=wrong").status_code == 403
        with pytest.raises(WebSocketDisconnect), anon.websocket_connect("/ws?p=x&tab=t") as ws:
            ws.receive_json()
    with TestClient(app) as client:
        r = client.get("/?key=k3y", follow_redirects=False)
        assert r.status_code == 303 and r.headers["location"] == "/"
        assert client.cookies.get(KEY_COOKIE) == "k3y"
        page = client.get("/")
        assert page.status_code == 200 and 'data-server="1"' in page.text
        info = client.get("/api/start").json()
        assert info["server"] is True
        assert info.get("start") is None  # server mode keeps the project list
        assert [(r["name"], r["path"]) for r in info["recent"]] == [(proj.root.name, "")]
        assert "error" in client.post("/api/open", json={"path": str(tmp_path)}).json()
        body = {"name": "Team 5", "parent": str(tmp_path), "robot": "empty"}
        made = client.post("/api/new", json=body).json()
        assert (folder / "Team 5" / "project.yaml").exists() and "token" in made
