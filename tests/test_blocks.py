import pytest

from .conftest import DATA

SAMPLE = DATA / "llsp3" / "guided-mission-bioglow-11.llsp3"

PROGRAM = """when program starts
  set movement motors to A+B
  set movement speed to 50 %
  move forward for 2 rotations
  C set speed to 100 %
  C run clockwise for 90 degrees
  set [count] to 0
  repeat 3
    change [count] by 1
  if <(count) = 3> then
    C run counterclockwise for 1 rotations
  else
    C run clockwise for 1 rotations
"""


def _hub():
    from robotbench.spike.hub import VirtualHub

    hub = VirtualHub()
    for p in "ABC":
        hub.add_motor(p, p.lower(), 1050)
    return hub


def test_text_round_trip():
    from robotbench.spike.blocks.text import parse, render

    assert render(parse(PROGRAM)) == PROGRAM


def test_unknown_line_names_closest_block():
    from robotbench.spike.blocks.text import TextError, parse

    with pytest.raises(TextError) as e:
        parse("when program starts\n  mvoe forward for 3 cm\n")
    assert e.value.line == 2 and "move forward" in str(e.value)


def test_llsp3_from_the_app_reads_and_round_trips(tmp_path):
    from robotbench.spike.blocks.model import read_llsp3, write_llsp3
    from robotbench.spike.blocks.text import render

    prog = read_llsp3(SAMPLE)
    text = render(prog)
    assert text.startswith("when program starts\n  set movement motors to C+D\n")
    assert "wait until <(yaw angle) < -20>" in text
    out = write_llsp3(prog, tmp_path / "copy.llsp3")
    assert render(read_llsp3(out)) == text


def test_interpreter_motor_angles():
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse

    hub = _hub()
    it = run_program(parse(PROGRAM), hub, seconds=20)
    # Forward: the left motor turns counterclockwise, the right clockwise.
    assert hub.motors["A"].position == pytest.approx(-720)
    assert hub.motors["B"].position == pytest.approx(720)
    assert hub.motors["C"].position == pytest.approx(90 - 360)
    assert it.variables["count"] == 3


def test_movement_in_cm_uses_wheel_rotation():
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse

    hub = _hub()
    run_program(
        parse("when program starts\n  set movement motors to A+B\n  move forward for 17.5 cm\n"),
        hub,
    )
    assert hub.motors["B"].position == pytest.approx(360)


def test_steering_and_wait_until_with_sensor():
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse
    from robotbench.spike.hub import Sensor

    hub = _hub()
    hub.sensors["D"] = Sensor("D", "s", "color", forced=9)
    prog = parse(
        "when program starts\n  set movement motors to A+B\n"
        "  wait until <D is color red ?>\n  move 50 for 1 rotations\n"
    )
    run_program(prog, hub)
    # Steering 50 stops the right wheel and turns the left one full speed.
    assert hub.motors["A"].position == pytest.approx(-360)
    assert hub.motors["B"].position == pytest.approx(0)


def test_event_hat_fires_on_rising_edge():
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse

    hub = _hub()
    prog = parse("when timer > 0.5\n  C run clockwise for 180 degrees\n")
    run_program(prog, hub, seconds=2)
    assert hub.motors["C"].position == pytest.approx(180)


def test_unsupported_block_is_reported():
    from robotbench.spike.blocks.interp import BlockError, run_program
    from robotbench.spike.blocks.model import Block, Program

    prog = Program([[Block("flipperevents_whenProgramStarts"), Block("flippermystery_thing")]])
    with pytest.raises(BlockError) as e:
        run_program(prog, _hub())
    assert "stack 1, block 1" in str(e.value)


@pytest.mark.library
def test_blocks_drive_the_reduction(ldraw):
    import math

    import numpy as np

    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse
    from robotbench.spike.runner import make_hub

    hub = make_hub(DATA.parent.parent / "examples" / "reduction.tdl.yaml")
    run_program(parse("when program starts\n  A run clockwise for 1 rotations\n"), hub)
    w = hub.world
    g = {w.mech.group_name(i): i for i in range(len(w.mech.bodies))}["out_axle"]
    r = w.poses[g][:3, :3]
    assert math.degrees(math.acos(np.clip((np.trace(r) - 1) / 2, -1, 1))) == pytest.approx(24)


def test_blockly_round_trip_and_definitions():
    from robotbench.spike.blocks.model import read_llsp3
    from robotbench.spike.blocks.spec import BLOCKS
    from robotbench.spike.blocks.text import parse, render
    from robotbench.spike.editor import blockly_definitions, from_blockly, to_blockly, toolbox

    for prog in (parse(PROGRAM), read_llsp3(SAMPLE)):
        assert render(from_blockly(to_blockly(prog))) == render(prog)
    defs = blockly_definitions()
    assert len(defs) == len(BLOCKS)
    for d in defs:
        assert d["message0"].count("%") >= len(d["args0"])
    assert toolbox()["contents"]


def test_my_blocks_round_trip_and_run(tmp_path):
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.model import (
        PROC_ARG,
        PROC_CALL,
        PROC_DEF,
        Block,
        read_llsp3,
        write_llsp3,
    )
    from robotbench.spike.blocks.text import parse

    proccode = "turn C %s"
    prog = parse("when program starts\n  C set speed to 100 %\n")
    prog.stacks[0].append(Block(PROC_CALL, {"PROCCODE": proccode, "ARGS": [90]}))
    body = parse("when program starts\n  C run clockwise for 1 degrees\n").stacks[0][1]
    body.args["VALUE"] = Block(PROC_ARG, {"VALUE": "angle"})
    prog.stacks.append([Block(PROC_DEF, {"PROCCODE": proccode, "ARGNAMES": ["angle"]}), body])

    back = read_llsp3(write_llsp3(prog, tmp_path / "proc.llsp3"))
    call = back.stacks[0][-1]
    assert call.op == PROC_CALL and call.args == {"PROCCODE": proccode, "ARGS": ["90"]}
    definition = back.stacks[1]
    assert definition[0].args == {"PROCCODE": proccode, "ARGNAMES": ["angle"]}
    assert definition[1].args["VALUE"].op == PROC_ARG

    hub = _hub()
    run_program(back, hub, 5)
    assert hub.motor("C").position == pytest.approx(90, abs=3)


def test_more_motors_blocks_round_trip_and_run(tmp_path):
    """Stop mode, acceleration and relative position: the formats the SPIKE app saves, and the
    manifest fields the app needs to open the file (a costume per target, state, extraFiles)."""
    import json
    import zipfile
    from io import BytesIO

    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.model import read_llsp3, write_llsp3
    from robotbench.spike.blocks.text import parse

    prog = parse(
        "when program starts\n"
        "  set movement acceleration to fast\n"
        "  set movement motors to hold position at stop\n"
        "  C set motor to coast at stop\n"
        "  C set acceleration to slow\n"
        "  C run clockwise for 90 degrees\n"
        "  C set relative position to 0\n"
        "  C run clockwise for 45 degrees\n"
        "  set [rel] to (C relative position)\n"
    )
    path = write_llsp3(prog, tmp_path / "more.llsp3")
    with zipfile.ZipFile(path) as z:
        manifest = json.loads(z.read("manifest.json"))
        project = json.loads(zipfile.ZipFile(BytesIO(z.read("scratch.sb3"))).read("project.json"))
    assert manifest["state"]["playMode"] == "download" and manifest["extraFiles"] == []
    assert manifest["id"].isalnum()
    assert all(t["costumes"] for t in project["targets"])
    assert {"flippermoremove", "flippermoremotor"} <= set(project["extensions"])
    blocks = project["targets"][1]["blocks"].values()
    menus = [b for b in blocks if b["opcode"].endswith("_menu_acceleration")]
    assert sorted(b["fields"]["acceleration"][0] for b in menus) == ["1000 1000", "10000 10000"]
    stops = {b["opcode"]: b["fields"]["STOP"][0] for b in blocks if "STOP" in b["fields"]}
    assert stops == {
        "flippermoremove_movementSetStopMethod": "2",
        "flippermoremotor_motorSetStopMethod": "0",
    }

    back = read_llsp3(path)
    assert [b.op for b in back.stacks[0]] == [b.op for b in prog.stacks[0]]
    hub = _hub()
    it = run_program(back, hub, 5)
    assert it.variables["rel"] == pytest.approx(45, abs=3)
    assert hub.motor("C").stop_mode == 0
