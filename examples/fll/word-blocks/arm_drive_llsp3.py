"""Build arm_drive.llsp3: back up with gyro straight while the arm lifts, then gyro turn.

Run: uv run python examples/fll/word-blocks/arm_drive_llsp3.py [output folder, default ./out]

Ports follow the Advanced Driving Base: A left wheel, E right wheel, D arm, 8.8 cm wheels
(13 degrees of wheel turn per cm). The file uses only blocks whose project.json format is
known. Motor stop mode, movement acceleration and relative position are not among them, so
gyro straight counts wheel degrees from the plain position block, which wraps at 180.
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

MAIN = """when program starts
  set movement motors to A+E
  D set speed to 30 %
  broadcast [lift arm]
"""

ARM = """when I receive [lift arm]
  D run clockwise for 90 degrees
"""

STRAIGHT_BODY = """when program starts
  set yaw angle to 0
  set [turned] to 0
  set [last position] to (A position)
  repeat until <(turned) > ((distance) * 13)>
    start moving at ((speed) - ((yaw angle) * 2)) ((speed) + ((yaw angle) * 2)) % speed
    set [step] to ((A position) - (last position))
    set [last position] to (A position)
    if <(step) > 180> then
      change [step] by -360
    if <(step) < -180> then
      change [step] by 360
    change [turned] by (abs of (step))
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
            if name in names:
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


def program() -> Program:
    main = stack(MAIN) + [call(GYRO_STRAIGHT, 20, -30), call(GYRO_TURN, 90)]
    prog = Program(name="Arm and drive")
    prog.stacks = [
        main,
        stack(ARM),
        definition(GYRO_STRAIGHT, ["distance", "speed"], STRAIGHT_BODY),
        definition(GYRO_TURN, ["degrees"], TURN_BODY),
    ]
    prog.variables = {"turned": 0, "last position": 0, "step": 0, "direction": 1}
    return prog


def main() -> None:
    outdir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "out"
    outdir.mkdir(parents=True, exist_ok=True)
    print(write_llsp3(program(), outdir / "arm_drive.llsp3"))


if __name__ == "__main__":
    main()
