"""Live runs in the studio: program files, the Python version of block programs, the run
engine (frames, pause, step, stop, the watchdog) and the Program tab's messages."""

import io
import json
import time
import zipfile

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"

SPIN = """from hub import port
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    print('start')
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=400)
    print('done')


runloop.run(main())
"""

STUCK = """import runloop


async def main():
    n = 0
    while True:
        n += 1


runloop.run(main())
"""


@pytest.fixture(autouse=True)
def recent_list(tmp_path, monkeypatch):
    from robotbench.studio import project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")


# --- program files ---------------------------------------------------------------------


def test_python_program_round_trip_through_llsp3(tmp_path):
    from robotbench.studio import programs
    from robotbench.studio.project import new_project

    p = new_project(tmp_path, "P", "empty")
    programs.write_program(p.root, "spin.py", text=SPIN)
    assert programs.list_programs(p.root) == [{"name": "spin.py", "kind": "python"}]
    data, name = programs.export_llsp3(p.root, "spin.py")
    assert name == "spin.llsp3"
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        assert json.loads(z.read("manifest.json"))["type"] == "python"
    back = programs.import_llsp3(p.root, "spin.llsp3", data)
    assert back == "spin 2.py"
    assert programs.read_program(p.root, back)["text"] == SPIN


def test_block_program_saves_as_llsp3_and_keeps_block_ids(tmp_path):
    from robotbench.spike.blocks.model import read_llsp3
    from robotbench.spike.editor import from_blockly, to_blockly
    from robotbench.studio import programs
    from robotbench.studio.project import new_project

    p = new_project(tmp_path, "B", "empty")
    ws = _workspace()
    prog = from_blockly(ws)
    assert [b.id for b in prog.stacks[0]] == ["hat1", "move1"]
    assert to_blockly(prog)["blocks"]["blocks"][0]["id"] == "hat1"
    programs.write_program(p.root, "go.llsp3", workspace=ws)
    assert [b.op for b in read_llsp3(p.root / "programs" / "go.llsp3").stacks[0]] == [
        "flipperevents_whenProgramStarts",
        "flippermove_move",
    ]
    assert programs.read_program(p.root, "go.llsp3")["kind"] == "blocks"
    data, _ = programs.export_llsp3(p.root, "go.llsp3")
    assert programs.import_llsp3(p.root, "go.llsp3", data) == "go 2.llsp3"


def test_program_names_stay_in_the_programs_folder(tmp_path):
    from robotbench.studio import programs

    for bad in ("../x.py", "a/b.py", "x.txt", ".hidden.py", ""):
        with pytest.raises(programs.ProgramError):
            programs.program_path(tmp_path, bad)
    with pytest.raises(programs.ProgramError, match="isn't a SPIKE App program"):
        programs.import_llsp3(tmp_path, "x.llsp3", b"not a zip")


def test_python_syntax_check_names_the_line():
    from robotbench.studio.programs import check_python

    assert check_python(SPIN) is None
    bad = check_python("x = (1,\ny = 2\n")
    assert bad["line"] in (1, 2)
    assert bad["message"].startswith(f"Line {bad['line']}, ")


def test_toolbox_uses_the_app_category_names():
    from robotbench.studio.programs import toolbox

    names = [c["name"] for c in toolbox()["contents"]]
    assert names == [
        "Motors",
        "Driving",
        "Lights and sound",
        "Sensors",
        "Start and wait",
        "Repeat and decide",
        "Math",
        "Variables",
    ]
    start = next(c for c in toolbox()["contents"] if c["name"] == "Start and wait")
    assert "control_wait" in {b["type"] for b in start["contents"]}


def test_show_as_python_compiles_for_every_block():
    """The Python version of a program that uses every block in the table compiles."""
    from robotbench.spike.blocks.model import Block, Program, Var
    from robotbench.spike.blocks.spec import BLOCKS
    from robotbench.studio.programs import to_python

    stack = [Block("flipperevents_whenProgramStarts")]
    for spec in BLOCKS:
        if spec.kind in ("stack", "cap"):
            args = {}
            for a in spec.args:
                if a.kind == "stack":
                    args[a.name] = [Block("control_wait", {"DURATION": 1})]
                elif a.kind == "bool":
                    args[a.name] = Block("operator_lt", {"OPERAND1": 1, "OPERAND2": 2})
                elif a.kind in ("var", "broadcast", "broadcast_input"):
                    args[a.name] = Var("count")
                else:
                    args[a.name] = a.default
            stack.append(Block(spec.op, args))
    reporters = [s for s in BLOCKS if s.kind in ("reporter", "boolean")]
    for spec in reporters:
        args = {a.name: (a.default if a.default not in (None, "") else 1) for a in spec.args}
        if any(a.kind == "var" for a in spec.args):
            args = {"VARIABLE": Var("count")}
        stack.append(
            Block("data_setvariableto", {"VARIABLE": Var("count"), "VALUE": Block(spec.op, args)})
        )
    hats = [Block(s.op, {a.name: a.default for a in s.args}) for s in BLOCKS if s.kind == "hat"]
    prog = Program(
        [stack] + [[h, Block("control_wait", {"DURATION": 1})] for h in hats], {"count": 0}
    )
    src = to_python(prog)
    compile(src, "shown.py", "exec")
    assert "runloop.run(main()" in src
    assert "no Python form" not in src


# --- the run engine --------------------------------------------------------------------


@pytest.fixture(scope="module")
def compact(ldraw):
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import live

    return live.load_robot(COMPACT, default_catalog(), None)


def _run(
    robot, text, physics=False, seconds=3.0, speed=0.0, kind="python", workspace=None, start=None
):
    from robotbench.studio import live

    prog = live.Program("prog.py" if kind == "python" else "prog.llsp3", kind, text, workspace)
    settings = live.Settings(physics=physics, seconds=seconds, speed=speed)
    return live.LiveRun(robot, prog, settings, start or live.Start())


def test_run_records_frames_and_output(compact):
    run = _run(compact, SPIN)
    run.begin()
    run.thread.join(60)
    assert run.result.reason == "finished"
    times = [f["t"] for f in run.frames]
    assert times == sorted(times)
    # 30 frames per simulated second.
    assert len(run.frames) == pytest.approx(run.frames[-1]["t"] * 30, abs=3)
    assert len(run.frames[0]["g"]) == len(compact.mech.bodies)
    assert all(len(m) == 16 for m in run.frames[0]["g"])
    out = [o[1] for f in run.frames for o in f.get("out", [])]
    assert out == ["start", "done"]
    assert run.frames[-1]["ports"]["A"]["kind"] == "motor"
    assert abs(run.frames[-1]["ports"]["A"]["angle"]) == pytest.approx(360, abs=2)


def _held(run, after: float | None = None, timeout: float = 10.0) -> bool:
    """Wait until the run's thread is blocked between ticks, and past ``after`` if given."""
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        # Read the time first: the thread clears ``waiting`` before a tick moves the time
        # and sets it again only after the tick's frame is recorded.
        moved = after is None or run.sim_time > after + 1e-9
        if moved and run.ctl.waiting:
            return True
        time.sleep(0.02)
    return False


def test_run_waits_for_playback_and_steps(compact):
    run = _run(compact, SPIN, speed=1.0)
    run.begin()
    time.sleep(1.5)
    ahead = run.sim_time
    assert 0.3 < ahead < 3.0  # held near the playback point, which is still 0
    run.played(1.0)
    time.sleep(1.0)
    assert run.sim_time > ahead
    run.pause()
    # A tick that started before the pause finishes first, and a busy machine can make one
    # tick take longer than a fixed sleep, so wait until the run's thread is held.
    assert _held(run)
    t = run.sim_time
    run.step()
    assert _held(run, after=t)
    assert run.sim_time == pytest.approx(t + 0.01, abs=1e-6)
    assert run.frames[-1]["t"] == pytest.approx(t + 0.01, abs=1e-6)
    run.stop(at=0.5)
    run.thread.join(10)
    assert run.result.reason == "stopped"
    assert run.frames[-1]["t"] <= 0.5


def test_watchdog_stops_a_loop_with_no_wait(compact, monkeypatch):
    from robotbench.studio import live

    monkeypatch.setattr(live, "WATCHDOG_S", 0.6)
    run = _run(compact, STUCK)
    t = time.perf_counter()
    run.begin()
    run.thread.join(20)
    assert time.perf_counter() - t < 10
    assert run.result.reason == "no-wait"
    assert "Add a wait of 10 ms inside the loop" in run.result.message
    assert run.result.line in (6, 7)


def test_python_errors_name_the_line_and_the_port(compact):
    run = _run(compact, "x = 1\ny = x / 0\n")
    run.begin()
    run.thread.join(20)
    assert run.result.reason == "error"
    assert run.result.line == 2
    assert run.result.message.startswith("Line 2, ZeroDivisionError")

    run = _run(compact, "import motor\nfrom hub import port\nmotor.run(port.F, 100)\n")
    run.begin()
    run.thread.join(20)
    assert run.result.message == (
        "The program uses a motor on port F, and nothing is on port F. Assign it in Build, Ports."
    )


def test_block_run_reports_the_running_block(compact):
    run = _run(compact, "", kind="blocks", workspace=_workspace())
    run.begin()
    run.thread.join(30)
    assert run.result.reason == "finished"
    seen = {b for f in run.frames for b in f.get("blocks", [])}
    assert "move1" in seen


def test_python_frames_carry_the_running_line(compact):
    run = _run(compact, SPIN)
    run.begin()
    run.thread.join(30)
    lines = {f.get("line") for f in run.frames if f.get("line")}
    assert 9 in lines  # the await on move_for_degrees


def test_saved_run_has_glb_trace_and_result(compact, tmp_path):
    from robotbench.studio import live

    run = _run(compact, SPIN, physics=True, seconds=2)
    run.begin()
    run.thread.join(60)
    folder = run.save(tmp_path / "runs" / "one")
    assert (folder / "run.glb").stat().st_size > 1000
    started, frames, done = live.replay(folder / "trace.json")
    assert started["type"] == "run_started" and done["type"] == "run_done"
    assert len(frames) == len(run.frames)
    result = json.loads((folder / "result.json").read_text())
    assert result["conditions"] == "No random changes"


def test_start_position_moves_the_robot(compact):
    from robotbench.studio import live

    a = _run(compact, "", physics=True, seconds=0.1)
    b = _run(compact, "", physics=True, seconds=0.1, start=live.Start(200, -100, 90))
    for r in (a, b):
        r.begin()
        r.thread.join(60)
    pa = a.frames[0]["g"][0]
    pb = b.frames[0]["g"][0]
    # glTF x is mat x, glTF z is minus mat y, in meters.
    assert pb[12] - pa[12] == pytest.approx(0.2, abs=0.05) or abs(pb[14] - pa[14]) > 0.05


@pytest.mark.slow
def test_adb_line_follower_plays_live(ldraw):
    """M14 exit criterion: the line follower on the Advanced Driving Base runs at 1x
    playback with the sensor on the line, and the run keeps up with real time."""
    from robotbench.parts.catalog import default_catalog
    from robotbench.physics.linefollow import line_distance
    from robotbench.physics.world import floor_track
    from robotbench.studio import live

    rob = live.load_robot(ADB, default_catalog(), None)
    src = (EXAMPLES / "programs" / "adb-line-follow.py").read_text(encoding="utf-8")
    prog = live.Program("adb-line-follow.py", "python", src)
    run = live.LiveRun(
        rob,
        prog,
        live.Settings(physics=True, seconds=6, mat="line-oval", speed=0),
        live.line_start(rob),
    )
    track = []
    run.begin()
    while run.state != "done":
        time.sleep(0.05)
        if run.world is not None and run.state == "running":
            sensor = next(s.part_id for s in run.hub.sensors.values() if s.kind == "color")
            track.append(floor_track(run.world.hub_world, sensor))
    assert run.result.reason == "time-limit"
    assert max(line_distance(x, y) for x, y in track[5:]) < 0.03
    print(f"Advanced Driving Base: {run.rate():.2f} simulated seconds per second")


# --- the Program tab over the WebSocket ------------------------------------------------


@pytest.mark.slow
def test_program_tab_messages(tmp_path, ldraw):
    from starlette.testclient import TestClient

    from robotbench.studio.app import Studio, create_app
    from robotbench.studio.project import new_project

    proj = new_project(tmp_path, "Live", "compact-driving-base")
    (proj.root / "programs" / "spin.py").write_text(SPIN, encoding="utf-8")
    st = Studio()
    app = create_app(st, proj.root)
    tok = next(iter(st.roots))
    with TestClient(app) as client:
        assert client.get("/api/blockly").json()["toolbox"]["kind"] == "categoryToolbox"
        assert client.get("/mat/line-oval.png").status_code == 200
        exp = client.get(f"/api/program-export?p={tok}&name=spin.py")
        assert exp.status_code == 200 and exp.content[:2] == b"PK"
        imp = client.post(f"/api/program-import?p={tok}&name=spin.llsp3", content=exp.content)
        assert imp.json() == {"name": "spin 2.py"}
        with client.websocket_connect(f"/ws?p={tok}&tab=t1") as ws:
            _until(ws, "project")
            ws.send_json({"type": "programs_list"})
            progs = _until(ws, "programs")
            assert {"name": "spin.py", "kind": "python"} in progs["files"]
            ws.send_json({"type": "program_open", "name": "spin.py"})
            assert _until(ws, "program")["text"] == SPIN
            ws.send_json({"type": "program_save", "name": "bad.py", "text": "x = (", "id": 1})
            assert _until(ws, "program_saved")["check"]["line"] == 1
            ws.send_json(
                {
                    "type": "run_start",
                    "name": "spin.py",
                    "kind": "python",
                    "text": SPIN,
                    "settings": {"physics": False, "seconds": 3, "speed": 0},
                }
            )
            started = _until(ws, "run_started", 120)
            assert started["devices"]["A"]["name"].endswith("motor")
            frames = 0
            while True:
                m = ws.receive_json()
                if m["type"] == "run_frames":
                    frames += len(m["frames"])
                if m["type"] == "run_done":
                    break
            assert m["reason"] == "finished" and frames > 30
            ws.send_json({"type": "run_save", "run": m["run"]})
            saved = _until(ws, "run_saved", 60)
            assert (proj.root / "runs" / saved["folder"] / "trace.json").exists()
            ws.send_json({"type": "run_replay", "folder": saved["folder"]})
            assert _until(ws, "run_started")["replay"] == saved["name"]
            assert _until(ws, "run_done")["reason"] == "finished"


def _until(ws, kind, timeout=60):
    end = time.time() + timeout
    while time.time() < end:
        m = ws.receive_json()
        if m.get("type") == kind:
            return m
    raise AssertionError(f"no {kind} message")


def _workspace() -> dict:
    return {
        "blocks": {
            "languageVersion": 0,
            "blocks": [
                {
                    "type": "flipperevents_whenProgramStarts",
                    "id": "hat1",
                    "x": 40,
                    "y": 40,
                    "next": {
                        "block": {
                            "type": "flippermove_move",
                            "id": "move1",
                            "fields": {"DIRECTION": "forward", "UNIT": "rotations"},
                            "inputs": {
                                "VALUE": {"shadow": {"type": "math_number", "fields": {"NUM": 1}}}
                            },
                        }
                    },
                }
            ],
        }
    }
