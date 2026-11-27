"""The drive path preview (``studio.preview``) and the Move robot keys (``start_nudge``).

The M01 push bar program drives 67 cm east, backs up 3 cm, spins left twice and drives
67 cm back. The hand calculation uses the BIOGLOW robot's 88 mm wheels and the 144 mm
between their middles: one motor degree rolls a wheel pi * 88 / 360 = 0.768 mm, and a spin
of 147 motor degrees on each wheel (one forward, one back) turns the robot
2 * 147 * 0.768 / 144 radians, 89.8 degrees.
"""

from __future__ import annotations

import math
import statistics
import time

import pytest

M01 = "M01 push bar"
WHEEL_MM = 88.0
TRACK_MM = 144.0


def _hand_end() -> tuple[float, float, float]:
    """The end of the M01 program by hand: (x, y, heading) of the point between the wheels."""
    per_deg = math.pi * WHEEL_MM / 360.0
    out = int(67 / 27.6 * 360) * per_deg  # the block program rounds the degrees down
    back = int(3 / 27.6 * 360) * per_deg
    turn = 2 * (2 * 147 * per_deg / TRACK_MM)  # radians, two spins
    x, y = 190.0 + out - back, 140.0
    # Each spin turns about the point between the wheels, so only the heading changes.
    x += out * math.cos(turn)
    y += out * math.sin(turn)
    return x, y, math.degrees(turn)


@pytest.fixture(scope="module")
def m01(ldraw, tmp_path_factory):
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live, preview, programs
    from robotbench.studio import project as projects

    root = tmp_path_factory.mktemp("bioglow-preview")
    proj = projects.new_project(root, "BIOGLOW", "bioglow")
    pos = next(p for p in projects.read_positions(proj.root) if p["name"] == M01)
    cat = default_catalog()
    rob = live.load_robot(proj.robot, cat, None, live.attachment_key(pos["attachments"]), proj.root)
    ref = field.reference(rob.asm, rob.mech)
    data = programs.read_program(proj.root, "m01.llsp3")
    return {
        "robot": rob,
        "geo": preview.geometry(rob, cat),
        "start": field.start_from_mat(190.0, 140.0, 0.0, ref),
        "program": live.Program("m01.llsp3", "blocks", "", data["workspace"]),
    }


@pytest.mark.library
def test_the_wheel_numbers_come_from_the_robot(m01):
    geo = m01["geo"]
    assert geo.radius_mm == pytest.approx(WHEEL_MM / 2, abs=0.5)
    assert geo.track_mm == pytest.approx(TRACK_MM, abs=1)
    # The movement pair's left motor turns backward to drive forward, as on a SPIKE base.
    assert geo.k_left == pytest.approx(-geo.k_right)


@pytest.mark.library
def test_m01_preview_drives_east_then_turns_left_twice(m01):
    from robotbench.studio import preview

    out = preview.path(m01["robot"], m01["geo"], m01["program"], m01["start"])
    assert out["reason"] == "finished"
    pts = out["points"]
    assert pts[0] == pytest.approx([190.0, 140.0], abs=0.5)
    # Straight east about 67 cm, staying on the same line.
    far = max(pts, key=lambda p: p[0])
    assert far[0] - 190.0 == pytest.approx(670, abs=10)
    first_leg = [p for p, t in zip(pts, out["t"], strict=True) if t < 3.0]
    assert max(abs(p[1] - 140.0) for p in first_leg) < 1.0
    # Two left turns face it west, and it drives back toward the launch area.
    x, y, heading = _hand_end()
    assert out["end_heading"] == pytest.approx(heading, abs=2)
    assert pts[-1][0] == pytest.approx(x, abs=30)
    assert pts[-1][1] == pytest.approx(y, abs=30)
    assert out["seconds"] == pytest.approx(8.7, abs=0.5)
    # The band and the outline at the end come with it.
    assert len(out["left"]) == len(out["right"]) == len(pts)
    assert len(out["end"]) >= 3


@pytest.mark.library
def test_an_8_second_program_previews_in_under_200_ms(m01):
    from robotbench.studio import preview

    times = []
    for _ in range(5):
        t0 = time.perf_counter()
        out = preview.path(m01["robot"], m01["geo"], m01["program"], m01["start"])
        times.append((time.perf_counter() - t0) * 1000)
    assert out["seconds"] > 8
    assert statistics.median(times) < 200, times


@pytest.mark.library
def test_a_program_that_never_ends_previews_30_seconds(m01):
    from robotbench.studio import live, preview

    text = (
        "from hub import port\nimport motor_pair\nimport runloop\n\n"
        "async def main():\n"
        "    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)\n"
        "    while True:\n"
        "        motor_pair.move(motor_pair.PAIR_1, 0, velocity=100)\n"
        "        await runloop.sleep_ms(10)\n\n"
        "runloop.run(main())\n"
    )
    prog = live.Program("loop.py", "python", text)
    out = preview.path(m01["robot"], m01["geo"], prog, m01["start"])
    assert out["seconds"] == pytest.approx(30, abs=0.5)
    assert out["ms"] < 1500


@pytest.mark.library
def test_arm_moves_take_time_but_dont_move_the_robot(m01):
    from robotbench.studio import live, preview

    rob = m01["robot"]
    ports = (rob.asm.document.electronics or {}).get("ports") or {}
    drive = {m01["geo"].left, m01["geo"].right}
    arm = next(
        (p for p, iid in ports.items()
         if str(iid) not in drive and rob.asm.instances[str(iid)].part.kind == "motor"),
        None,
    )
    if arm is None:
        pytest.skip("this robot has no arm motor")
    text = (
        f"from hub import port\nimport motor\nimport runloop\n\n"
        f"async def main():\n"
        f"    await motor.run_for_degrees(port.{arm}, 360, 360)\n\n"
        f"runloop.run(main())\n"
    )
    out = preview.path(rob, m01["geo"], live.Program("arm.py", "python", text), m01["start"])
    assert out["seconds"] > 0.9
    assert out["points"][-1] == pytest.approx([190.0, 140.0], abs=0.5)


@pytest.mark.slow
@pytest.mark.library
def test_keys_move_and_turn_the_robot_through_the_server(tmp_path, ldraw, monkeypatch):
    """start_nudge moves the point between the wheels along the mat and turns the robot,
    refuses a move into the bottom wall with the reason, and path_preview answers."""
    from starlette.testclient import TestClient

    from robotbench.studio import programs, project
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

    def nudged(m):
        return m.get("type") == "start_pose" and m.get("nudge")

    with TestClient(app) as client, client.websocket_connect(f"/ws?p={tok}&tab=t1") as ws:
        until(ws, lambda m: m.get("type") == "project")
        ws.send_json({"type": "position_pick", "name": M01})
        m = until(ws, lambda m: m.get("type") == "start_pose" and m.get("position") == M01)
        x0, y0 = m["mat_pose"]["x"], m["mat_pose"]["y"]
        # Up arrow: 1 cm away from the bottom wall. Shift and right arrow: 5 cm east.
        ws.send_json({"type": "start_nudge", "dx": 0, "dy": 10, "turn": 0})
        m = until(ws, nudged)
        assert m["refused"] is None and m["position"] is None
        assert (m["mat_pose"]["x"], m["mat_pose"]["y"]) == pytest.approx((x0, y0 + 10), abs=0.2)
        ws.send_json({"type": "start_nudge", "dx": 50, "dy": 0, "turn": 0})
        m = until(ws, nudged)
        assert (m["mat_pose"]["x"], m["mat_pose"]["y"]) == pytest.approx((x0 + 50, y0 + 10), abs=0.2)
        # Q turns it 1 degree to the left and Shift+E 15 degrees to the right.
        ws.send_json({"type": "start_nudge", "dx": 0, "dy": 0, "turn": 1})
        m = until(ws, nudged)
        assert m["mat_pose"]["heading"] == pytest.approx(1, abs=0.2)
        assert m["measure"]["turn"] == 1
        ws.send_json({"type": "start_nudge", "dx": 0, "dy": 0, "turn": -15})
        m = until(ws, nudged)
        assert m["measure"]["turn"] == -14
        ws.send_json({"type": "start_nudge", "dx": 0, "dy": 0, "turn": 14})
        m = until(ws, nudged)
        before = m["mat_pose"]
        # 50 cm down would put it in the bottom wall, so it stays and the bar says why.
        ws.send_json({"type": "start_nudge", "dx": 0, "dy": -500, "turn": 0})
        m = until(ws, nudged)
        # The robot or its attachment, whichever reaches the wall first. The M01 push bar
        # sits on the wall side.
        assert m["refused"] in (
            "The robot would go into the bottom wall, so it didn't move.",
            "The attachment would go into the bottom wall, so it didn't move.",
        )
        assert m["mat_pose"] == before
        assert m["blocked"] == []
        # The preview from where the robot is now.
        data = programs.read_program(proj.root, "m01.llsp3")
        ws.send_json(
            {"type": "path_preview", "id": 7, "name": "m01.llsp3", "kind": "blocks",
             "workspace": data["workspace"]}
        )
        p = until(ws, lambda m: m.get("type") == "path_preview")
        assert p["id"] == 7 and "none" not in p
        assert p["points"][0] == pytest.approx([before["x"], before["y"]], abs=0.5)
        assert p["ms"] < 1000
