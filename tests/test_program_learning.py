"""Learning from a run in the Program tab: grouped events, "What went wrong", the last 10
runs kept, "What changed" between two runs, and the field window's view role."""

import json
import math
import time

import numpy as np
import pytest

from .test_liveruns import SPIN, _until


@pytest.fixture(autouse=True)
def recent_list(tmp_path, monkeypatch):
    from robotbench.studio import project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")


# --- grouped events ------------------------------------------------------------------------


def _ev(t, kind, label, line):
    return {"t": t, "kind": kind, "label": label, "line": line}


def test_events_group_and_sort():
    from robotbench.studio.live import group_events

    log = [
        _ev(1.6, "contact", "M01 Drone Survey", "Hit M01 Drone Survey at 1.6 s"),
        _ev(1.3, "contact", "M01 Drone Survey", "Hit M01 Drone Survey at 1.3 s"),
        _ev(1.1, "release", "M01 Drone Survey", "M01 Drone Survey came loose at 1.1 s"),
        _ev(6.4, "contact", "M01 Drone Survey", "Hit M01 Drone Survey at 6.4 s"),
        _ev(1.5, "contact", "M01 Drone Survey", "Hit M01 Drone Survey at 1.5 s"),
        _ev(3.7, "contact", "M01 survey stand", "Hit M01 survey stand at 3.7 s"),
        _ev(2.4, "wheel-lift", "", "A wheel came off the mat at 2.4 s"),
        _ev(2.9, "wheel-lift", "", "A wheel came off the mat at 2.9 s"),
    ]
    for t in (2.0, 2.2, 3.0, 4.0, 5.0, 5.5, 6.0, 6.1, 6.2, 6.3):
        log.append(_ev(t, "contact", "M01 Drone Survey", f"Hit M01 Drone Survey at {t:.1f} s"))
    lines = [line for _t, line in group_events(log)]
    assert lines == [
        "M01 Drone Survey came loose at 1.1 s",
        "Hit M01 Drone Survey 14 times, 1.3 to 6.4 s",
        "A wheel came off the mat 2 times, 2.4 to 2.9 s",
        "Hit M01 survey stand at 3.7 s",
    ]
    times = [t for t, _line in group_events(log)]
    assert times == sorted(times)


# --- What went wrong -----------------------------------------------------------------------

K = 88 * math.pi / 360  # mm a wheel's middle moves per motor degree, 88 mm wheels


def _geo():
    from robotbench.studio.preview import DriveGeometry

    return DriveGeometry(
        left="lm", right="rm", k_left=K, k_right=K, lateral_left=72.0, lateral_right=-72.0,
        point=(0.0, 0.0), forward=0.0, radius_mm=44.0, track_mm=144.0,
        hull=np.zeros((3, 2)), edges=np.zeros((2, 2)), sensors={}, floor_z=0.0,
    )


def _g(x_mm, y_mm, heading_deg=0.0):
    """A frame's first matrix for the robot at (x, y) on the mat, facing heading."""
    a = math.radians(heading_deg)
    m = np.eye(4)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    m[0, 3], m[2, 3] = x_mm / 1000.0, -y_mm / 1000.0
    return m.T.ravel().tolist()


def _frames(n, x_at, left_at, right_at, blocks=None, arm=None):
    out = []
    for i in range(n + 1):
        t = round(i / 30, 4)
        ports = {
            "A": {"kind": "motor", "angle": left_at(i / n)},
            "B": {"kind": "motor", "angle": right_at(i / n)},
        }
        if arm is not None:
            ports["C"] = {"kind": "motor", **arm(t)}
        f = {"t": t, "g": [_g(x_at(i / n), 0.0)], "ports": ports}
        if blocks:
            f["blocks"] = blocks
        out.append(f)
    return out


def test_went_wrong_finds_a_slipping_wheel():
    from robotbench.studio.preview import went_wrong

    dist = 100.0
    frames = _frames(60, lambda s: s * dist, lambda s: s * 200.0, lambda s: s * dist / K,
                     blocks=["b1"])
    out = went_wrong(frames, [], _geo(), ("A", "B"), {}, {"b1": "move forward for 10 cm"})
    assert [c["kind"] for c in out] == ["slip"]
    assert out[0]["text"] == (
        "The left wheel slipped, during the block 'move forward for 10 cm'. "
        "It turned 200° but the robot moved as if it turned 130°."
    )
    # A wheel that rolls as far as its motor turns didn't slip.
    good = _frames(60, lambda s: s * dist, lambda s: s * dist / K, lambda s: s * dist / K)
    assert went_wrong(good, [], _geo(), ("A", "B")) == []


def test_went_wrong_names_the_block_where_the_robot_got_stuck():
    from robotbench.studio.preview import went_wrong

    frames = _frames(90, lambda s: 0.0, lambda s: 0.0, lambda s: 0.0)
    for f in frames:
        f["blocks"] = ["hat"] if f["t"] < 1.0 else ["b7"]
    texts = {"hat": "when program starts", "b7": "move forward for 42 cm"}
    events = [_ev(1.5, "stuck", "M03 Flip the Rock", "Stuck against M03 Flip the Rock from 1.5 s")]
    out = went_wrong(frames, events, None, None, {}, texts)
    assert out[0]["kind"] == "stuck"
    assert out[0]["text"] == (
        "The robot got stuck on M03 Flip the Rock at 1.5 s, during the block 'move forward for 42 cm'."
    )
    assert out[0]["short"] == "stuck on M03 at 1.5 s"
    assert out[0]["t"] == 1.5


def test_went_wrong_finds_an_arm_short_of_its_goal():
    from robotbench.studio.preview import went_wrong

    def arm(t):
        # The program sends the arm from 0 to 90 degrees; the profile gets there at 1.0 s,
        # and the arm stops at 84 under the load.
        ref = min(90.0, t * 90.0)
        return {"angle": min(84.0, ref), "ref": ref, "goal": 90.0}

    frames = _frames(60, lambda s: 0.0, lambda s: 0.0, lambda s: 0.0, blocks=["a1"], arm=arm)
    out = went_wrong(frames, [], None, ("A", "B"), {"C": "back arm motor"},
                     {"a1": "C run clockwise for 90 degrees"})
    assert [c["kind"] for c in out] == ["arm"]
    assert out[0]["text"] == (
        "The back arm stopped 6° short of where the program sent it, "
        "during the block 'C run clockwise for 90 degrees'."
    )
    assert out[0]["t"] == 1.0


def test_went_wrong_compares_the_end_with_the_drive_path():
    from robotbench.studio.preview import went_wrong

    dist = 380.0
    frames = _frames(60, lambda s: s * dist, lambda s: s * dist / K, lambda s: s * dist / K)
    events = [
        _ev(0.0, "contact", "the wall", "Started touching the wall"),
        _ev(0.8, "contact", "M01 Drone Survey", "Hit M01 Drone Survey at 0.8 s"),
    ]
    out = went_wrong(frames, events, _geo(), ("A", "B"), preview_end=(500.0, 0.0))
    assert [c["kind"] for c in out] == ["end"]
    assert out[0]["text"] == (
        "The robot ended 12 cm from where the drive path said it would, because it bumped M01."
    )
    assert out[0]["t"] == 0.8


def test_went_wrong_puts_a_tip_first_and_shows_two_causes():
    from robotbench.studio.preview import went_wrong

    frames = _frames(150, lambda s: 0.0, lambda s: 0.0, lambda s: 0.0)
    events = [
        _ev(1.5, "stuck", "the wall", "Stuck against the wall from 1.5 s"),
        _ev(4.2, "tip", "", "Tipped over at 4.2 s"),
    ]
    out = went_wrong(frames, events)
    assert [c["kind"] for c in out] == ["tip", "stuck"]
    assert out[0]["text"] == "The robot tipped over at 4.2 s."


WALLS = (-500.0, 0.0, 2400.0, 1140.0)  # inside of the border walls, mat mm


def _wall(t0, t1, part="att1.beam_3", wall="wall"):
    """A FieldWorld wall contact as the run logs it (``live.event_parts``). FieldWorld
    names every border wall "wall"."""
    from robotbench.studio.live import event_line, event_parts

    e = {"kind": "contact", "time_s": t0, "end_s": t1, "model": wall, "robot_part": part,
         "bodies": [f"robot.{part}", wall]}
    return {**event_parts(e, {}), "line": event_line(e, {})}


def test_a_push_bar_sliding_along_the_wall_is_no_hit_and_no_cause():
    from robotbench.studio.live import group_events, sort_walls
    from robotbench.studio.preview import went_wrong

    # The robot drives 500 mm east in 6 s along the bottom wall, and the push bar on its
    # right edge touches the wall the whole way. The contact comes and goes, so the run logs
    # 27 short contacts of 0.1 s.
    n = 180
    frames = _frames(n, lambda s: s * 500.0, lambda s: s * 500.0 / K, lambda s: s * 500.0 / K)
    log = [_wall(0.4 + 0.2 * k, 0.5 + 0.2 * k) for k in range(27)]
    log[-1] = _wall(5.6, 5.8)
    log = sort_walls(log, frames, "The push bar", WALLS)
    lines = [line for _t, line in group_events(log)]
    assert lines == ["The push bar slid along the bottom wall from 0.4 to 5.8 s."]
    assert not any(line.startswith("Hit") for line in lines)
    assert went_wrong(frames, log, _geo(), ("A", "B"), preview_end=(500.0, 0.0, 0.0)) == []


def test_a_wall_counts_when_the_robot_stops_or_turns_away():
    from robotbench.studio.live import sort_walls
    from robotbench.studio.preview import went_wrong

    # The robot drives south into the bottom wall: a hit.
    into = _frames(60, lambda s: 0.0, lambda s: s * 100.0, lambda s: s * 100.0)
    for f in into:
        f["g"] = [_g(0.0, max(0.0, 100.0 - f["t"] * 200.0))]
    log = sort_walls([_wall(0.45, 0.6, part="frame_1")], into, "The push bar", WALLS)
    assert [e["line"] for e in log] == ["Hit the bottom wall at 0.5 s"]
    # The robot stops against the wall with its wheels turning: a touch, and the stuck
    # event is the cause.
    still = _frames(60, lambda s: 0.0, lambda s: s * 300.0, lambda s: s * 300.0)
    log = sort_walls([_wall(0.5, 2.0, part="frame_1")], still, "The push bar", WALLS)
    assert [e["line"] for e in log] == ["The robot touched the bottom wall from 0.5 to 2.0 s."]
    stuck = log + [_ev(1.0, "stuck", "the wall", "Stuck against the wall from 1.0 s")]
    assert went_wrong(still, stuck)[0]["kind"] == "stuck"
    # The wall turns the robot 30 degrees away from the drive path's end.
    frames = _frames(60, lambda s: s * 100.0, lambda s: s * 100.0 / K, lambda s: s * 100.0 / K)
    frames[-1]["g"] = [_g(100.0, 0.0, 30.0)]
    out = went_wrong(frames, log, _geo(), ("A", "B"), preview_end=(300.0, 0.0, 0.0))
    assert out[0]["text"] == (
        "The robot ended 20 cm from where the drive path said it would, "
        "because the bottom wall turned it 30°."
    )


# --- the last runs, kept -------------------------------------------------------------------


def _run_folder(parent, name, saved_at, program="m03.llsp3", position="M03 push frame", total=20,
                start=None, source=None, instances=None, random=False):
    d = parent / name
    d.mkdir(parents=True)
    meta = {"position": position, "attachments": ["M03 push frame"],
            "measure": start or {"area": "launch-left", "line": "red line", "wall_cm": 5,
                                 "line_cm": 10, "turn": 0},
            "random_changes": ["Dusty wheels"] if random else []}
    (d / "result.json").write_text(json.dumps({
        "program": program, "score": {"total": total, "list": []}, "meta": meta,
        "saved_at": saved_at,
    }), encoding="utf-8")
    started = {"type": "run_started", "meta": meta, "settings": {"physics": True, "seconds": 30},
               "source": source or {"name": program, "kind": "python", "text": "print(1)\n"},
               "instances": instances or [], "floor_y": 0.0}
    trace = {"trace": 1, "started": started, "frames": [{"t": 0.0, "g": [_g(0, 0)]}],
             "done": {"type": "run_done", "score": {"total": total}}}
    (d / "trace.json").write_text(json.dumps(trace), encoding="utf-8")
    return d


def test_the_run_list_keeps_ten(tmp_path):
    from robotbench.studio.program_tab import prune_runs

    base = time.time() - 3600
    for k in range(13):
        _run_folder(tmp_path, f"2026-11-26-19{k:02d}00-{k}-m03", base + k * 60)
    gone = prune_runs(tmp_path, 10)
    left = sorted(d.name for d in tmp_path.iterdir())
    assert len(gone) == 3 and len(left) == 10
    assert left[0].endswith("-3-m03")  # the three oldest went


def test_runs_have_plain_names(tmp_path):
    from robotbench.studio.program_tab import run_name

    at = time.mktime((2026, 11, 26, 19, 4, 0, 0, 0, -1))
    d = _run_folder(tmp_path, "2026-11-26-190400-1-m03", at)
    assert run_name(d, now=at) == "M03 push frame, 7:04 PM, score 20"
    assert run_name(d, now=at + 86400) == "M03 push frame, Nov 26, 7:04 PM, score 20"
    assert "\\" not in run_name(d) and "/" not in run_name(d)


# --- What changed --------------------------------------------------------------------------


def _blocks(cm):
    return {"blocks": {"languageVersion": 0, "blocks": [{
        "type": "flipperevents_whenProgramStarts", "id": "hat1", "x": 40, "y": 40,
        "next": {"block": {
            "type": "flippermove_move", "id": "move1",
            "fields": {"DIRECTION": "forward", "UNIT": "cm"},
            "inputs": {"VALUE": {"shadow": {"type": "math_number", "fields": {"NUM": cm}}}},
        }},
    }]}}


def _pair(tmp_path, **changes):
    from robotbench.studio import live
    from robotbench.studio.program_tab import _result

    def load(d, key):
        return {"key": key, "folder": d, "trace": live.read_trace(d), "result": _result(d),
                "name": key}

    old = _run_folder(tmp_path, "old", 1000.0, source={"name": "m03.llsp3", "kind": "blocks",
                                                       "workspace": _blocks(42)},
                      instances=[{"id": "frame"}, {"id": "att1.beam_1"}])
    new = _run_folder(tmp_path, "new", 2000.0, **changes)
    return load(old, "old"), load(new, "new")


def test_what_changed_names_a_program_edit(tmp_path):
    from robotbench.studio.program_tab import what_changed

    old, new = _pair(tmp_path, source={"name": "m03.llsp3", "kind": "blocks",
                                       "workspace": _blocks(45)},
                     instances=[{"id": "frame"}, {"id": "att1.beam_1"}])
    assert what_changed(old, new) == ["Program: move forward for 42 cm became 45 cm"]


def test_what_changed_names_a_start_move(tmp_path):
    from robotbench.studio.program_tab import what_changed

    old, new = _pair(tmp_path, source={"name": "m03.llsp3", "kind": "blocks",
                                       "workspace": _blocks(42)},
                     instances=[{"id": "frame"}, {"id": "att1.beam_1"}],
                     start={"area": "launch-left", "line": "red line", "wall_cm": 6,
                            "line_cm": 10, "turn": 2})
    assert what_changed(old, new) == [
        "Start: 1 cm farther from the bottom wall, turned 2° more left"
    ]


def test_what_changed_names_attachment_parts_random_changes_and_score(tmp_path):
    from robotbench.studio.program_tab import what_changed

    old, new = _pair(tmp_path, source={"name": "m03.llsp3", "kind": "blocks",
                                       "workspace": _blocks(42)},
                     instances=[{"id": "frame"}, {"id": "att1.beam_1"}, {"id": "att1.beam_2"},
                                {"id": "att1.pin_1"}],
                     random=True, total=40)
    old["trace"]["done"]["score"]["total"] = 20
    assert what_changed(old, new) == [
        "Attachment: 2 parts added",
        "Random changes: Dusty wheels added",
        "Score: 20 became 40",
    ]


# --- the field window ----------------------------------------------------------------------


def test_field_window_page_words():
    from .test_ui_words import WEB, banned_in, html_strings

    page = (WEB / "field-window.html").read_text(encoding="utf-8")
    assert banned_in(html_strings(page)) == []
    assert "/web/fieldwin.js" in page and "/web/field.js" in page


def test_field_window_needs_the_server_key(tmp_path):
    from starlette.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect

    from robotbench.studio.app import create_app, server_studio

    st = server_studio(tmp_path, key="k123")
    with TestClient(create_app(st)) as client:
        assert client.get("/field-window?p=x", follow_redirects=False).status_code == 403
        r = client.get("/field-window?p=x&key=k123", follow_redirects=False)
        assert r.status_code == 303 and "key" not in r.headers["location"]
        assert client.get("/field-window?p=x").status_code == 200  # the cookie carries the key
    with TestClient(create_app(st)) as stranger:
        with pytest.raises(WebSocketDisconnect), stranger.websocket_connect("/ws-view?p=x") as ws:
            ws.receive_json()


@pytest.mark.slow
def test_field_window_views_without_the_lock(tmp_path, ldraw):
    from starlette.testclient import TestClient

    from robotbench.studio.app import Studio, create_app
    from robotbench.studio.project import new_project

    proj = new_project(tmp_path, "Window", "compact-driving-base")
    st = Studio()
    app = create_app(st, proj.root)
    tok = next(iter(st.roots))
    with TestClient(app) as client:
        assert "field-window" in client.get(f"/field-window?p={tok}").text
        with client.websocket_connect(f"/ws?p={tok}&tab=owner") as ws:
            _until(ws, "project")
            with client.websocket_connect(f"/ws-view?p={tok}&tab=w1") as view:
                view.send_json({"type": "view_hello"})
                assert _until(view, "view_ready")["name"] == "Window"
                assert _until(ws, "view_windows")["count"] == 1
                sess = st.sessions[tok]
                assert sess.owner is not None and sess.owner.tab == "owner"
                ws.send_json({"type": "run_start", "name": "spin.py", "kind": "python",
                              "text": SPIN, "settings": {"physics": False, "seconds": 2, "speed": 0}})
                assert _until(view, "run_started", 120)["program"] == "spin.py"
                frames = 0
                while True:
                    m = view.receive_json()
                    if m["type"] == "run_frames":
                        frames += len(m["frames"])
                    if m["type"] == "run_done":
                        break
                assert frames > 30
                # The owner still holds the project: its edits save.
                ws.send_json({"type": "view_clock", "run": m["run"], "t": 1.0, "playing": False})
                assert _until(view, "view_clock")["t"] == 1.0
                assert sess.owner.tab == "owner"
            assert _until(ws, "view_windows")["count"] == 0
