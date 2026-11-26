"""The studio builder: text edits, actions, fits, undo, ports, and the M18 exit check."""

from pathlib import Path

import numpy as np
import pytest

from .conftest import DATA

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

    b = build_compact_base(Builder(EMPTY, place, cat))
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
    assert not out.ok and "no connector" in out.message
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
    assert out.ok and "motor_right" in out.message
    assert b.document().electronics["ports"] == {"B": "sensor", "D": "motor_left"}
    assert not b.set_port("G", "sensor").ok
    assert not b.set_port("A", "frame").ok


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
        assert any(line.startswith("BOM:") for line in desc["details"])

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
