"""The studio builder: text edits, actions, fits, undo, ports, and the M18 exit check."""

from pathlib import Path

import numpy as np
import pytest

from .conftest import DATA, needs_attachments

EXAMPLES = DATA.parent.parent / "examples"
SIMPLE = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
EMPTY = "tdl: 0.1\nname: Test\n\nparts: {}\n"


# --- text edits (no library needed) ----------------------------------------------------


def test_add_part_and_statement_keep_comments():
    from robotbench.studio import tdltext

    text = "tdl: 0.1\n# a comment\nparts: {}\n"
    text = tdltext.add_part(text, "frame", "frame-11x15", "light-bluish-gray")
    text = tdltext.add_part(text, "hub", "spike-hub")
    text = tdltext.add_statement(text, {"join": ["frame.hole[30]", "hub.bottom[1]"], "side": "-"})
    assert text == (
        "tdl: 0.1\n# a comment\nparts:\n"
        "  frame: {part: frame-11x15, color: light-bluish-gray}\n"
        "  hub: {part: spike-hub}\n"
        "\nconnect:\n"
        '  - {join: [frame.hole[30], hub.bottom[1]], side: "-"}\n'
    )


def test_statement_lines_replace_and_remove():
    from robotbench.studio import tdltext
    from robotbench.tdl.parse import parse_text

    text = SIMPLE.read_text()
    doc = parse_text(text)[0]
    st = doc.statements[1]
    out = tdltext.replace_statement(text, st.line, {"join": ["frame.hole[35]", "motor_left.left[7]"]})
    doc2 = parse_text(out)[0]
    assert doc2.statements[1].data == {"join": ["frame.hole[35]", "motor_left.left[7]"]}
    assert len(doc2.statements) == len(doc.statements)
    out = tdltext.remove_item(out, st.line)
    assert len(parse_text(out)[0].statements) == len(doc.statements) - 1
    assert "# Motors under the long sides" in out


def test_electronics_block():
    from robotbench.studio import tdltext
    from robotbench.tdl.parse import parse_text

    text = SIMPLE.read_text()
    out = tdltext.set_electronics(text, {"ports": {"A": "motor_left", "D": "sensor"}})
    assert parse_text(out)[0].electronics == {"ports": {"A": "motor_left", "D": "sensor"}}
    out = tdltext.set_electronics(EMPTY, {"ports": {"A": "m"}})
    assert out.endswith("electronics:\n  ports:\n    A: m\n")


def test_mount_block_and_place_pose():
    from robotbench.studio import tdltext
    from robotbench.tdl.parse import parse_text

    text = ("tdl: 0.1\nname: Hook\n\nparts:\n  hook: {part: beam-9}\n\n"
            "connect:\n  - {insert: a.b, into: c.d}\n")
    hook = "{insert: ATT/hook.hole[1], into: left/rear_beam.hole[6]}"
    out = tdltext.set_mount(text, [hook])
    assert tdltext.mount_statements(out) == [hook]
    # The parser accepts the block and ignores it for placement.
    doc, diags = parse_text(out)
    assert not [d for d in diags if d.severity == "error"] and len(doc.statements) == 1
    two = ["{insert: x, into: y}", {"join": ["r.hole[1]", "ATT/hook.hole[2]"]}]
    out2 = tdltext.set_mount(out, two)
    assert tdltext.mount_statements(out2) == [
        "{insert: x, into: y}", "{join: [r.hole[1], ATT/hook.hole[2]]}"]
    assert out2.count("mount:") == 1
    assert tdltext.set_mount(out2, []).strip() == text.strip()
    pose = {"pos": [5, -4, -11], "rot": [0, 90, 0]}
    placed = tdltext.set_place(text, "hook", pose)
    assert parse_text(placed)[0].statements[0].data == {"place": "hook", "pose": pose}
    again = tdltext.set_place(placed, "hook", {"pos": [1, 2, 3], "rot": [0, 0, 0]})
    assert again.count("place: hook") == 1 and "pos: [1, 2, 3]" in again


def test_matrix_pose_inverts_the_place_rotation():
    from robotbench.studio.builder import matrix_pose
    from robotbench.tdl.assemble import _euler

    for rot in ([0, 90, 0], [0, -90, -180], [30, 45, 60], [90, 0, 90], [0, 90, 45]):
        m = np.eye(4)
        m[:3, :3] = _euler(np.array(rot, float))
        m[:3, 3] = [100, -80, -220]
        pose = matrix_pose(m)
        assert pose["pos"] == [5, -4, -11]
        assert np.allclose(_euler(np.array(pose["rot"])), m[:3, :3], atol=1e-6), (rot, pose)


def test_short_labels_use_the_words_students_use():
    from robotbench.studio.buildinfo import short_label

    assert short_label("beam-9") == "Beam 9"
    assert short_label("frame-5x7") == "Frame 5x7"
    assert short_label("spike-hub") == "SPIKE hub"
    assert short_label("spike-large-motor") == "Large motor"
    assert short_label("pin-3-friction") == "Long pin"
    assert short_label("beam-L-3x5") == "L-beam 3x5"
    assert short_label("beam-thin-5") == "Thin beam 5"


def test_typing_groups_undo_steps():
    from robotbench.studio.builder import Builder

    b = Builder("a", place=lambda t: None, catalog=None)
    b.typed("ab", now=0.0)
    b.typed("abc", now=1.0)
    b.typed("abcd", now=4.0)
    assert b.history == ["a", "abc", "abcd"]
    assert b.undo().text == "abc"
    assert b.undo().text == "a"
    assert b.redo().text == "abc"


# --- actions (need the LDraw library) ----------------------------------------------------


@pytest.fixture(scope="module")
def cat():
    from robotbench.parts.catalog import default_catalog

    c = default_catalog()
    try:
        c.library  # noqa: B018
    except FileNotFoundError:
        pytest.skip("LDraw library not in the cache; run `robotbench ldraw fetch`")
    return c


@pytest.fixture
def place(cat, tmp_path):
    from robotbench.studio.meshes import MeshStore
    from robotbench.studio.scene import place_text

    meshes = MeshStore(cat, tmp_path / "meshes")
    return lambda text: place_text(text, SIMPLE, cat, meshes)


def _matrices(asm) -> dict:
    return {i.id: i.matrix for i in asm.placed()}


def _expect(out, ref, b):
    line = next(x for x in b.text.splitlines() if "frame.hole[31]" in x)
    assert ref in line, line
    return out


def build_compact_base(b):
    """The builder actions a student takes to build the compact driving base."""
    steps = [
        lambda: b.add_first("frame-11x15", pid="frame", color="light-bluish-gray"),
        # Motors under the long sides, the first pin placing each, the second closing it.
        lambda: b.connect("spike-large-motor", "left[3]", "frame.hole[23]", pid="motor_left"),
        b.flip,
        lambda: b.pin(["frame.hole[35]"]),
        lambda: b.connect("spike-large-motor", "right[3]", "frame.hole[22]", pid="motor_right"),
        b.flip,
        lambda: b.pin(["frame.hole[34]"]),
        # Wheels on short axles in the motor outputs.
        lambda: b.connect("axle-3", "axle", "motor_left.output", pid="axle_left",
                          color="dark-bluish-gray", at=0.5),
        lambda: b.connect("wheel-56", "center", "axle_left.axle", pid="wheel_left", at=2),
        lambda: b.connect("axle-3", "axle", "motor_right.output", pid="axle_right",
                          color="dark-bluish-gray", at=0.5),
        lambda: b.connect("wheel-56", "center", "axle_right.axle", pid="wheel_right", at=2),
        # Hub on top, four pins.
        lambda: b.connect("spike-hub", "bottom[1]", "frame.hole[30]", pid="hub"),
        # One pin leaves the hub at angle 0, so the second pin names both holes and the
        # solver turns the hub. After that the holes line up. The hub's holes above the frame
        # and the motor's below are the same distance away, so a pin goes up into the hub
        # first. Flip sends it down into the motor, and a second Flip back up.
        lambda: b.pin(["frame.hole[18]", "hub.bottom[4]"]),
        lambda: b.pin(["frame.hole[31]"]),
        lambda: _expect(b.flip(), "motor_left.left[5]", b),
        lambda: _expect(b.flip(), "hub.bottom[9]", b),
        lambda: b.pin(["frame.hole[19]"]),
        # Color sensor under the front edge on a spacer beam, on two long pins.
        lambda: b.connect("beam-5", "hole[2]", "frame.hole[5]", pid="sensor_spacer", color="black"),
        lambda: b.set_with("pin-3-friction"),
        b.flip,
        lambda: b.connect("spike-color-sensor", "back[1]", "sensor_spacer.hole[2]", pid="sensor"),
        # The spacer and sensor hang at angle 0 on one pin, so their second holes don't line
        # up with frame hole 7 yet. Clicking the three holes in order closes the pin.
        lambda: b.pin(["frame.hole[7]", "sensor_spacer.hole[4]", "sensor.back[2]"],
                      with_="pin-3-friction"),
        # Ball caster behind the frame on two upright beams.
        lambda: b.connect("beam-5", "hole[1]", "frame.hole[41]", pid="caster_post_right",
                          color="black"),
        b.flip,
        b.rotate,
        lambda: b.connect("beam-H-3x5-ball-socket", "hole[5]", "caster_post_right.hole[3]",
                          pid="caster", color="medium-azure"),
        b.flip,
        b.rotate,
        lambda: b.pin(["caster_post_right.hole[4]"]),
        lambda: b.connect("beam-5", "hole[3]", "caster.hole[1]", pid="caster_post_left",
                          color="black"),
        lambda: b.pin(["caster.hole[2]", "caster_post_left.hole[4]"]),
        lambda: b.pin(["frame.hole[45]", "caster_post_left.hole[1]"]),
        lambda: b.connect("ball-19", "ball", "caster.socket", pid="caster_ball", color="white"),
        # Ports.
        lambda: b.set_port("A", "motor_left"),
        lambda: b.set_port("B", "motor_right"),
        lambda: b.set_port("C", "sensor"),
    ]
    for k, step in enumerate(steps):
        out = step()
        assert out.ok, f"step {k}: {out.message}"
    return b


def test_compact_base_built_in_the_builder_places_like_the_example(cat, place):
    """M18 exit check: the builder's actions, from an empty model, give the same placement
    as examples/spike/driving-base-simple.tdl.yaml."""
    from robotbench.studio.builder import Builder
    from robotbench.tdl.parse import parse_text

    # The replay is the student's actions with the plain first fit of each part, so the
    # builder doesn't skip fits that go through other parts here.
    b = build_compact_base(Builder(EMPTY, place, cat, avoid_overlaps=False))
    got = place(b.text).assembly
    want = place(SIMPLE.read_text()).assembly
    assert not [d for d in got.diagnostics if d.severity == "error"], b.text
    g, w = _matrices(got), _matrices(want)
    assert sorted(g) == sorted(w), b.text
    for k in w:
        assert np.allclose(g[k], w[k], atol=1e-3), (k, b.text)
    assert parse_text(b.text)[0].electronics == {"ports": {"A": "motor_left", "B": "motor_right",
                                                           "C": "sensor"}}
    # Every action is one undo step, and option changes are not.
    while b.can_undo():
        b.undo()
    assert b.text == EMPTY


def test_connect_reports_a_bad_connector(cat, place):
    from robotbench.studio.builder import Builder

    b = Builder(EMPTY, place, cat)
    assert b.add_first("beam-5", pid="beam").ok
    out = b.connect("pin-friction", "a", "beam.nothing[9]")
    assert not out.ok and "isn't on the model" in out.message
    out = b.connect("axle-3", "axle", "beam.hole[1]", at=1)
    assert out.ok
    out = b.connect("pin-friction", "a", "beam.hole[1]")
    assert not out.ok
    assert b.text.count("pin_friction") == 0


def test_fits_and_cycles(cat, place):
    from robotbench.studio.builder import Builder

    b = Builder(EMPTY, place, cat)
    b.add_first("beam-5", pid="a")
    assert b.connect("beam-5", "hole[1]", "a.hole[5]", pid="b").ok
    f = b.fits()
    assert f["of"] == 8 and f["n"] == 1
    assert set(f["axes"]) == {"angle", "side"}
    steps = len(b.history)
    assert b.rotate().ok and "angle: 90" in b.text
    assert b.rotate().ok and "angle: 180" in b.text
    assert b.flip().ok and 'side: "-"' in b.text
    assert b.fit(1).ok and b.fits()["n"] != 1
    assert len(b.history) == steps


def test_delete_part_asks_about_parts_it_holds(cat, place):
    from robotbench.studio.builder import Builder

    b = Builder(EMPTY, place, cat)
    b.add_first("beam-5", pid="a")
    b.connect("beam-5", "hole[1]", "a.hole[5]", pid="b")
    b.connect("beam-5", "hole[1]", "b.hole[5]", pid="c")
    out = b.delete_part("b")
    assert not out.ok and out.confirm == {"part": "b", "also": ["c"]}
    out = b.delete_part("b", confirm=True)
    assert out.ok
    assert "b:" not in b.text and "c:" not in b.text and "connect:" in b.text
    assert list(b.document().parts) == ["a"]


def test_ports_move_and_replace(cat, place):
    from robotbench.studio.builder import Builder

    b = Builder(SIMPLE.read_text(), place, cat)
    assert b.set_port("D", "motor_left").ok
    ports = b.document().electronics["ports"]
    assert ports == {"B": "motor_right", "C": "sensor", "D": "motor_left"}
    out = b.set_port("B", "sensor")
    assert out.ok and "isn't plugged in now" in out.message
    assert b.document().electronics["ports"] == {"B": "sensor", "D": "motor_left"}
    assert not b.set_port("G", "sensor").ok
    assert not b.set_port("A", "frame").ok


def test_a_new_part_starts_on_a_fit_that_goes_through_nothing(cat, place):
    from robotbench.studio import buildinfo
    from robotbench.studio.builder import Builder

    # A beam on an inner hole of a frame lying flat goes through the frame on the plain fit.
    plain = Builder(EMPTY, place, cat, avoid_overlaps=False)
    plain.add_first("frame-5x7", pid="frame")
    assert plain.connect("beam-9", "hole[1]", "frame.hole[7]", pid="beam").ok
    assert buildinfo.overlapping(plain.placed().assembly, {"beam"})
    b = Builder(EMPTY, place, cat)
    b.add_first("frame-5x7", pid="frame")
    assert b.connect("beam-9", "hole[1]", "frame.hole[7]", pid="beam").ok
    asm = b.placed().assembly
    assert not buildinfo.overlapping(asm, {"beam"})
    assert b.fits()["n"] > 1
    rows = buildinfo.checks(plain.placed().assembly)
    assert any(r["message"] == "Beam 9 goes through Frame 5x7." for r in rows), rows


ADB = EXAMPLES / "spike" / "advanced-driving-base"


def _session(cat, tmp_path):
    """A project with the Advanced Driving Base as its robot, and a session stand-in that
    BuildTools can use."""
    import shutil
    from types import SimpleNamespace

    from robotbench.studio import project
    from robotbench.studio.meshes import MeshStore

    root = tmp_path / "proj"
    for f in ("attachments", "programs"):
        (root / f).mkdir(parents=True)
    for p in ADB.glob("*.tdl.yaml"):
        shutil.copy2(p, root / p.name)
    (root / "project.yaml").write_text("project: '0.1'\nname: Test\n", encoding="utf-8")
    proj = project.Project(root.resolve(), "Test", {"last": {"start_position": "B"}})
    return SimpleNamespace(
        project=proj, catalog=cat, meshes=MeshStore(cat, tmp_path / "meshes"),
        read=lambda rel: proj.path(rel).read_text(encoding="utf-8"), file="robot.tdl.yaml",
    )


def test_put_an_attachment_on_the_robot(cat, tmp_path):
    from robotbench.studio import buildinfo, live, tdltext
    from robotbench.studio.buildsession import BuildTools
    from robotbench.studio.scene import place_text

    s = _session(cat, tmp_path)
    rel = "attachments/hook.tdl.yaml"
    assert s.project.robot.exists()
    s.project.path(rel).write_text(EMPTY.replace("Test", "Hook"), encoding="utf-8")
    tools = BuildTools(s)
    b = tools.builder(rel)
    robot = place_text(s.read("robot.tdl.yaml"), s.project.robot, cat, s.meshes).assembly
    holes = {c["ref"] for c in buildinfo.free_connectors(robot, True)}
    # The robot's holes include those of its imported files: the brace beam on the right side.
    assert {"left/rear_beam.hole[6]", "left/rear_beam.hole[7]"} <= holes

    mounted, tmp = tools.mounted_placer(rel)
    out = b.put_on_robot("hole[1]", "left/rear_beam.hole[6]", part="beam-5", mounted=mounted)
    assert out.ok, out.message
    first = tdltext.mount_statements(out.text)
    assert first == ["{join: [left/rear_beam.hole[6], ATT/beam_5.hole[1]]}"]
    assert "press Put on robot again" in out.message
    out = b.put_on_robot("beam_5.hole[2]", "left/rear_beam.hole[7]", mounted=mounted)
    assert out.ok, out.message
    assert len(tdltext.mount_statements(out.text)) == 2 and "old hookup" not in out.message
    # One that doesn't fit with the hookups there replaces them.
    far = b.put_on_robot("beam_5.hole[3]", "right/brace_beam.hole[6]", mounted=mounted)
    assert far.ok and "old hookup" in far.message and len(tdltext.mount_statements(far.text)) == 1
    out = b.undo()
    first = first[0]
    tmp.unlink(missing_ok=True)
    s.project.path(rel).write_text(out.text, encoding="utf-8")

    # A start position that names no mount uses the file's, and the attachment sits where
    # its file's place pose puts it.
    text = live.fit_text(s.project.robot, ((rel, ()),), s.project.root)
    assert first.replace("ATT", "att1") in text
    both = place_text(text, s.project.robot, cat, s.meshes).assembly
    alone = place_text(out.text, s.project.path(rel), cat, s.meshes).assembly
    assert not [d for d in both.diagnostics if d.severity == "error"]
    m_both, m_alone = both.instances["att1/beam_5"].matrix, alone.instances["beam_5"].matrix
    assert np.allclose(m_both, m_alone, atol=1e-3)
    # The file's mount from Put on robot wins over one saved with the start position or a
    # test, so every run uses the attachment the way the student last put it on.
    own = live.fit_text(s.project.robot, ((rel, ("{insert: x, into: y}",)),), s.project.root)
    assert first.replace("ATT", "att1") in own and "{insert: x, into: y}" not in own

    out = b.take_off_robot()
    assert out.ok and not tdltext.mount_statements(out.text)
    assert not b.take_off_robot().ok


@needs_attachments
def test_a_new_attachment_part_starts_above_the_wheels(cat, tmp_path):
    """On the M01 drone survey attachment, Beam 9 on the white block's middle hole used to
    start hanging 4 cm below the wheels, so the robot sat on it. The first fit above the
    robot's lowest point wins, and with none above, the old first fit stays."""
    import shutil

    from robotbench.studio import live
    from robotbench.studio.builder import HANG_MM, Builder
    from robotbench.studio.buildsession import BuildTools

    s = _session(cat, tmp_path)
    rel = "attachments/m01-drone-survey.tdl.yaml"
    shutil.copy2(EXAMPLES / "fll" / "bioglow" / "m01-drone-survey.tdl.yaml", s.project.path(rel))
    tools = BuildTools(s)
    floor = tools.robot_floor()
    assert floor is not None

    def hang_mm(b):
        return (floor - live.lowest_point(b.placed().assembly, cat, {"beam"})) * 1000.0

    place = tools.builder(rel).place
    old = Builder(s.read(rel), place, cat)
    assert old.connect("beam-9", "hole[1]", "latch.hole[2]", pid="beam").ok
    assert hang_mm(old) > 30

    b = tools.builder(rel)
    out = b.connect("beam-9", "hole[1]", "latch.hole[2]", pid="beam")
    assert out.ok, out.message
    assert hang_mm(b) < HANG_MM
    assert b.fits()["n"] > 1

    # Every fit hangs below a floor 10 cm up, so the old choice stays.
    high = Builder(s.read(rel), place, cat, floor=lambda: floor + 0.1)
    assert high.connect("beam-9", "hole[1]", "latch.hole[2]", pid="beam").ok
    assert high.text == old.text


def test_try_on_field_picks_a_start_position(cat, tmp_path):
    from robotbench.studio import project
    from robotbench.studio.buildsession import BuildTools

    s = _session(cat, tmp_path)
    root = s.project.root
    project.write_positions(root, [
        {"name": "A", "area": "launch-left", "x": 0, "y": 0, "heading": 0, "program": "a.py",
         "attachments": [{"file": "attachments/one.tdl.yaml"}]},
        {"name": "B", "area": "launch-left", "x": 0, "y": 0, "heading": 0,
         "attachments": [{"file": "attachments/two.tdl.yaml",
                          "mount": ["{insert: ATT.p, into: q}"]}]},
        {"name": "C", "area": "launch-left", "x": 0, "y": 0, "heading": 0,
         "attachments": [{"file": "attachments/one.tdl.yaml"}]},
    ])
    tools = BuildTools(s)
    # The robot: the Program tab's position (here the one saved in project.yaml).
    assert tools.field_plan("robot.tdl.yaml")["position"] == "B"
    # An attachment: the first position that uses it, or the Program tab's when it does.
    plan = tools.field_plan("attachments/one.tdl.yaml")
    assert plan["position"] == "A" and plan["program"] == "a.py"
    # More > Use it at a start position lists every position.
    chosen = tools.field_plan("attachments/one.tdl.yaml", choose=True)
    assert chosen["position"] is None
    assert [c["has"] for c in chosen["choices"]] == [True, False, True]
    s.program_tab = type("T", (), {"position": "C"})()
    assert tools.field_plan("attachments/one.tdl.yaml")["position"] == "C"
    # No position uses it: the student picks one, and it replaces that position's attachments.
    plan = tools.field_plan("attachments/three.tdl.yaml")
    assert plan["position"] is None and [c["name"] for c in plan["choices"]] == ["A", "B", "C"]
    assert plan["choices"][1]["uses"] == ["two"]
    assert tools.use_at_position("attachments/three.tdl.yaml", "B") is None
    rows = {p["name"]: p for p in project.read_positions(root)}
    assert rows["B"]["attachments"] == [{"file": "attachments/three.tdl.yaml"}]
    assert tools.field_plan("attachments/three.tdl.yaml")["position"] == "B"
    assert tools.use_at_position("attachments/three.tdl.yaml", "Z")


def test_device_names_say_where_and_what(cat, place):
    from robotbench.studio import buildinfo

    names = buildinfo.device_names(place(SIMPLE.read_text()).assembly)
    # The compact base drives along -Z, with the color sensor at the front.
    assert names == {"motor_left": "left wheel motor", "motor_right": "right wheel motor",
                     "sensor": "front color sensor"}, names


# --- server messages -------------------------------------------------------------------------


def _until(ws, kinds):
    while True:
        m = ws.receive_json()
        assert m["type"] != "error", m
        if m["type"] in kinds:
            return m


def _collect(ws, kinds):
    """Messages until one of each kind has come, in any order. The last of each kind."""
    got = {}
    while not kinds <= set(got):
        m = ws.receive_json()
        assert m["type"] != "error", m
        got[m["type"]] = m
    return got


@pytest.fixture
def server(cat, tmp_path, monkeypatch):
    from starlette.testclient import TestClient

    from robotbench.studio import project
    from robotbench.studio.app import Studio, create_app
    from robotbench.studio.meshes import MeshStore

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")
    st = Studio(cat, MeshStore(cat, tmp_path / "meshes"))
    proj = project.new_project(tmp_path, "Build", "empty")
    tok = st.add_root(proj.root)
    with TestClient(create_app(st)) as client:
        yield client, tok, proj


def test_build_messages(server):
    client, tok, proj = server
    with client.websocket_connect(f"/ws?p={tok}&tab=one") as ws:
        _until(ws, {"file"})
        info = _until(ws, {"build_info"})
        assert info["empty"] is True
        ws.send_json({"type": "build", "op": "palette"})
        pal = _until(ws, {"palette"})
        names = [g["name"] for g in pal["groups"]]
        assert names[0] == "Beams" and "Hub, motors and sensors" in names
        ws.send_json({"type": "build", "op": "part", "part": "beam-5"})
        part = _until(ws, {"part_info"})
        assert len(part["connectors"]) == 5 and part["bodies"][0]["mesh"].startswith("32316")

        ws.send_json({"type": "build", "op": "act", "action": "add_first",
                      "args": {"part": "frame-11x15", "pid": "frame"}})
        assert _until(ws, {"text"})["text"].count("frame-11x15") == 1
        res = _until(ws, {"act_result"})
        assert res["ok"] and res["history"] == {"undo": True, "redo": False}
        info = _until(ws, {"build_info"})
        refs = {c["ref"] for c in info["connectors"]}
        assert "frame.hole[23]" in refs

        ws.send_json({"type": "build", "op": "act", "action": "connect",
                      "args": {"part": "spike-large-motor", "conn": "left[3]",
                               "target": "frame.hole[23]", "pid": "motor"}})
        res = _until(ws, {"act_result"})
        assert res["ok"], res
        got = _collect(ws, {"fits", "build_info", "build_checks"})
        assert got["fits"]["of"] >= 2
        info = got["build_info"]
        assert [d["id"] for d in info["devices"]] == ["motor"]
        checks = got["build_checks"]
        while checks["seq"] != info["seq"]:
            checks = _until(ws, {"build_checks"})
        assert [c["code"] for c in checks["checks"]] == ["W503"]
        assert checks["checks"][0]["parts"] == ["motor"]
        ws.send_json({"type": "build", "op": "describe"})
        desc = _until(ws, {"build_describe"})["describe"]
        assert desc["summary"].startswith("1 arm motor"), desc
        assert desc["details"][0].endswith("parts.")
        assert any("not plugged in" in line for line in desc["details"]), desc
        assert info["devices"][0]["label"].endswith("motor")

        ws.send_json({"type": "build", "op": "act", "action": "set_port",
                      "args": {"letter": "A", "device": "motor"}})
        assert _until(ws, {"act_result"})["ok"]
        assert "A: motor" in proj.robot.read_text()

        ws.send_json({"type": "build", "op": "try", "motor": "motor", "cmd": "+90",
                      "speed": 900})
        assert _until(ws, {"try_state"})["running"] == "motor"
        pose = _until(ws, {"pose"})
        assert "motor.output" in pose["m"]
        done = _until(ws, {"try_state"})
        while done["running"] is not None:
            done = _until(ws, {"try_state"})
        assert abs(done["angles"]["motor"] - 90) < 1e-6

        ws.send_json({"type": "build", "op": "act", "action": "undo", "args": {}})
        assert "A: motor" not in _until(ws, {"text"})["text"]
        assert _until(ws, {"act_result"})["history"]["redo"] is True
        ws.send_json({"type": "build", "op": "act", "action": "bogus", "args": {}})
        assert not _until(ws, {"act_result"})["ok"]


def test_new_attachment_file(server):
    client, tok, proj = server
    with client.websocket_connect(f"/ws?p={tok}&tab=one") as ws:
        _until(ws, {"file"})
        ws.send_json({"type": "build", "op": "new_file", "name": "M12 hook"})
        msg = _until(ws, {"project"})
        assert "attachments/m12-hook.tdl.yaml" in msg["files"]
        f = _until(ws, {"file"})
        assert f["file"] == "attachments/m12-hook.tdl.yaml"
        assert (proj.root / "attachments" / "m12-hook.tdl.yaml").exists()


def test_free_connectors_list_the_free_half_of_a_long_pin(cat, place):
    from robotbench.studio import buildinfo

    text = EMPTY.replace("parts: {}", "parts:\n  a: {part: beam-5}\n  b: {part: beam-5}") + (
        "connect:\n  - {join: [a.hole[1], b.hole[1]], with: pin-3-friction}\n"
    )
    asm = place(text).assembly
    free = buildinfo.free_connectors(asm)
    ext = [c for c in free if c.get("extend")]
    assert len(ext) == 1 and ext[0]["ref"] == "b.hole[1]"
    assert "a.hole[1]" not in {c["ref"] for c in free}
    rows = buildinfo.checks(asm)
    assert rows == buildinfo.checks(asm)


@needs_attachments
def test_library_import_and_attachment(server):
    client, tok, proj = server
    with client.websocket_connect(f"/ws?p={tok}&tab=one") as ws:
        _until(ws, {"file"})
        ws.send_json({"type": "build", "op": "library", "kind": "import"})
        lib = _until(ws, {"library"})
        keys = [i["key"] for i in lib["items"]]
        assert "starter:compact-driving-base" in keys and "starter:empty" not in keys

        ws.send_json({"type": "build", "op": "import", "key": "starter:compact-driving-base"})
        res = _until(ws, {"act_result"})
        assert res["ok"], res
        text = proj.robot.read_text()
        assert "compact_driving_base: library/compact_driving_base/" in text
        assert "{use: compact_driving_base, as: compact_driving_base}" in text
        assert "anchor: compact_driving_base/" in text
        assert (proj.root / "library" / "compact_driving_base" / "driving-base-simple.tdl.yaml").exists()
        ws.send_json({"type": "build", "op": "import", "key": "starter:compact-driving-base"})
        assert not _until(ws, {"act_result"})["ok"]

        ws.send_json({"type": "build", "op": "library", "kind": "attachment"})
        keys = [i["key"] for i in _until(ws, {"library"})["items"]]
        assert "bioglow:m02-exploding-seeds.tdl.yaml" in keys
        ws.send_json({"type": "build", "op": "add_attachment",
                      "key": "bioglow:m02-exploding-seeds.tdl.yaml"})
        assert "attachments/m02-exploding-seeds.tdl.yaml" in _until(ws, {"project"})["files"]
        assert _until(ws, {"file"})["file"] == "attachments/m02-exploding-seeds.tdl.yaml"
        assert (proj.root / "attachments" / "lift-arm.tdl.yaml").exists()
        ws.send_json({"type": "build", "op": "add_attachment", "key": "bioglow:../x.tdl.yaml"})
        assert not _until(ws, {"act_result"})["ok"]
