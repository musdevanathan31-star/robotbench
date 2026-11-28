"""Build arm_drive.llsp3 and gyro_straight.llsp3 for the SPIKE app.

Run: uv run python examples/fll/word-blocks/arm_drive_llsp3.py [output folder, default ./out]

Ports follow the Advanced Driving Base: A left wheel, E right wheel, D arm, 8.8 cm wheels
(13 degrees of wheel turn per cm). Gyro straight measures distance as the average of the two
wheels' relative positions. Wheel A counts down and wheel E counts up when the robot drives
forward, so the average uses abs of each. While the gyro corrects, one wheel runs faster than
the other, and the average is the distance the middle of the robot moved.
"""

from __future__ import annotations

import sys
from pathlib import Path

from robotbench.spike.blocks.model import (
    PROC_ARG,
    PROC_CALL,
    PROC_DEF,
    Block,
    Program,
    Var,
    write_llsp3,
)
from robotbench.spike.blocks.text import parse

GYRO_STRAIGHT = "gyro straight %s cm at speed %s"
GYRO_TURN = "gyro turn %s"

SETUP = """when program starts
  set movement motors to A+E
  set movement acceleration to medium
  set movement motors to brake at stop
"""

MAIN = (
    SETUP
    + """  D set motor to hold position at stop
  D set speed to 30 %
  broadcast [lift arm]
"""
)

ARM = """when I receive [lift arm]
  D run clockwise for 90 degrees
"""

WHEELS = "((abs of (A relative position)) + (abs of (E relative position)))"
STRAIGHT_BODY = f"""when program starts
  set yaw angle to 0
  A set relative position to 0
  E set relative position to 0
  repeat until <({WHEELS} / 2) > ((distance) * 13)>
    start moving at ((speed) - ((yaw angle) * 2)) ((speed) + ((yaw angle) * 2)) % speed
  stop moving
"""

TURN_BODY = """when program starts
  set yaw angle to 0
  set [direction] to ((degrees) / (abs of (degrees)))
  start moving at ((direction) * 25) ((direction) * -25) % speed
  wait until <(abs of (yaw angle)) > ((abs of (degrees)) - 20)>
  start moving at ((direction) * 8) ((direction) * -8) % speed
  wait until <(abs of (yaw angle)) > ((abs of (degrees)) - 1)>
  stop moving
"""


def stack(text: str) -> list[Block]:
    return parse(text).stacks[0]


def as_inputs(v, names: set[str]):
    """Turn reads of the My Block's input names into input reporters, everywhere in v."""
    if isinstance(v, Var) and v.name in names:
        return Block(PROC_ARG, {"VALUE": v.name})
    if isinstance(v, Block):
        if v.op == "data_variable":
            name = getattr(v.args.get("VARIABLE"), "name", v.args.get("VARIABLE"))
            if isinstance(name, str) and name in names:
                return Block(PROC_ARG, {"VALUE": name})
        v.args = {k: as_inputs(x, names) for k, x in v.args.items()}
        return v
    if isinstance(v, list):
        return [as_inputs(x, names) for x in v]
    return v


def definition(proccode: str, names: list[str], body_text: str) -> list[Block]:
    body = stack(body_text)[1:]
    head = Block(PROC_DEF, {"PROCCODE": proccode, "ARGNAMES": names})
    return [head] + as_inputs(body, set(names))


def call(proccode: str, *args) -> Block:
    return Block(PROC_CALL, {"PROCCODE": proccode, "ARGS": list(args)})


def gyro_straight() -> list[Block]:
    return definition(GYRO_STRAIGHT, ["distance", "speed"], STRAIGHT_BODY)


def program() -> Program:
    main = stack(MAIN) + [call(GYRO_STRAIGHT, 20, -30), call(GYRO_TURN, 90)]
    prog = Program(name="Arm and drive")
    prog.stacks = [
        main,
        stack(ARM),
        gyro_straight(),
        definition(GYRO_TURN, ["degrees"], TURN_BODY),
    ]
    prog.variables = {"direction": 1}
    return prog


def straight_program() -> Program:
    prog = Program(name="Gyro straight")
    prog.stacks = [stack(SETUP) + [call(GYRO_STRAIGHT, 20, -30)], gyro_straight()]
    return prog


def main() -> None:
    outdir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "out"
    outdir.mkdir(parents=True, exist_ok=True)
    print(write_llsp3(program(), outdir / "arm_drive.llsp3"))
    print(write_llsp3(straight_program(), outdir / "gyro_straight.llsp3"))


if __name__ == "__main__":
    main()
