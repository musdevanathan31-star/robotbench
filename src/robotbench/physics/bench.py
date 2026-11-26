"""Speed benchmark for the MuJoCo worlds.

    uv run --no-sync python -m robotbench.physics.bench [CASE ...] [--no-fold] [--no-sleep]
        [--no-split]

Each case builds a world, drives the robot 1 m straight at 500 deg/s, and prints:

- build: seconds to build the world, robot analysis included.
- nbody, nv: MuJoCo bodies and degrees of freedom.
- ngeom, npair: MuJoCo geoms and explicit contact pairs.
- rows: constraint rows per step (``data.nefc``), averaged over the drive.
- run: seconds per simulated second for the whole run: the program, the hub, its sensor
  reads and ``world.step``. Everything runs on one thread, so this is the CPU time.
- step: the part of it in ``world.step``, split into ``mj_step`` and the Python around it.
- drive: how far the robot's middle moved, in mm.

The cases are ``compact`` (the compact driving base in ``MujocoWorld``), ``adb`` (the
Advanced Driving Base in ``MujocoWorld``), ``adb-test-field`` (the ADB in ``FieldWorld`` on
tests/data/environments/test-field), ``adb-basket`` (the ADB with the test basket of
tests/data/robots/adb-basket.tdl.yaml in ``FieldWorld`` on tests/data/environments/test-field-2)
and ``adb-bioglow`` (the ADB in ``FieldWorld`` on examples/environments/bioglow-2026).
``--no-split`` gives every body one hull and the arms no contact pairs, as before
``physics.collision``. Set OPENBLAS_NUM_THREADS=1 before running it, so the
numbers don't depend on how many cores are free.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
COMPACT = ROOT / "examples" / "spike" / "driving-base-simple.tdl.yaml"
ADB = ROOT / "examples" / "spike" / "advanced-driving-base" / "robot.tdl.yaml"
TEST_FIELD = ROOT / "tests" / "data" / "environments" / "test-field"
TEST_FIELD_2 = ROOT / "tests" / "data" / "environments" / "test-field-2"
ADB_BASKET = ROOT / "tests" / "data" / "robots" / "adb-basket.tdl.yaml"
BIOGLOW = ROOT / "examples" / "environments" / "bioglow-2026"
SPEED = 500  # deg/s

DRIVE = """from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.{right})
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, {deg}, 0, velocity={speed})
runloop.run(main())
"""


@dataclass
class Case:
    name: str
    robot: Path
    right: str  # the drive motor paired with port A
    field: Path | None = None
    start: tuple[float, float, float] | None = None  # FieldWorld start, mm and degrees


CASES = {
    c.name: c
    for c in (
        Case("compact", COMPACT, "B"),
        Case("adb", ADB, "E"),
        Case("adb-test-field", ADB, "E", TEST_FIELD, (300, 200, 0)),
        Case("adb-basket", ADB_BASKET, "E", TEST_FIELD_2, (300, 450, 0)),
        Case("adb-bioglow", ADB, "E", BIOGLOW, (250, 330, 0)),
    )
}


def _tire_radius(world) -> float:
    """The largest tire cylinder's radius (m)."""
    import mujoco

    m = world.model
    cyl = [
        float(m.geom_size[g][0])
        for g in range(m.ngeom)
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER
    ]
    return max(cyl)


def _middle(world) -> np.ndarray:
    """The robot's position on the floor (m)."""
    if hasattr(world, "pose_of"):
        return np.array(world.pose_of("robot")[:2]) / 1000
    return np.array(world.data.qpos[:2])


def build(case: Case, fold: bool = True, sleep: bool = True, split: bool = True):
    from robotbench.physics.world import MujocoWorld
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    mech = analyze(load(case.robot))
    kw = {} if fold else {"fold_idle": False}
    if case.field is None:
        return MujocoWorld(mech, **kw)
    from robotbench.physics.field import FieldWorld

    if not sleep:
        kw["sleep"] = False
    if not split:
        kw["split"] = False
    return FieldWorld(mech, case.field, start=case.start, **kw)


def run(case: Case, fold: bool = True, sleep: bool = True, split: bool = True) -> dict:
    import mujoco

    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    t = time.perf_counter()
    w = build(case, fold, sleep, split)
    built = time.perf_counter() - t
    deg = round(1.0 / (2 * math.pi * _tire_radius(w)) * 360)
    seconds = deg / SPEED + 1.0
    hub = VirtualHub(w.asm, w, w.env)

    spent = {"step": 0.0, "mj": 0.0, "ticks": 0, "rows": 0}
    raw_step, raw_mj = w.step, mujoco.mj_step

    def mj_step(m, d, *a):
        t0 = time.perf_counter()
        raw_mj(m, d, *a)
        spent["mj"] += time.perf_counter() - t0

    def step(dt, refs):
        t0 = time.perf_counter()
        raw_step(dt, refs)
        spent["step"] += time.perf_counter() - t0
        spent["ticks"] += 1
        spent["rows"] += int(w.data.nefc)

    w.step = step
    mujoco.mj_step = mj_step
    p0 = _middle(w)
    sim0 = float(w.data.time)
    t0 = time.perf_counter()
    try:
        run_program(
            DRIVE.format(right=case.right, deg=deg, speed=SPEED), hub, seconds=seconds, settle=0
        )
    finally:
        mujoco.mj_step = raw_mj
        w.step = raw_step
    total = time.perf_counter() - t0
    sim = float(w.data.time) - sim0
    return {
        "case": case.name,
        "build_s": built,
        "nbody": int(w.model.nbody),
        "nv": int(w.model.nv),
        "ngeom": int(w.model.ngeom),
        "npair": int(w.model.npair),
        "rows": spent["rows"] / max(1, spent["ticks"]),
        "run": total / sim,
        "step": spent["step"] / sim,
        "mj_step": spent["mj"] / sim,
        "python": (spent["step"] - spent["mj"]) / sim,
        "drive_mm": float(np.linalg.norm(_middle(w) - p0) * 1000),
    }


HEADER = (
    f"{'case':<16}{'build s':>9}{'nbody':>7}{'nv':>6}{'ngeom':>7}{'npair':>7}{'rows':>7}"
    f"{'run':>7}{'step':>7}{'mj_step':>9}{'python':>8}{'drive mm':>10}"
)


def line(r: dict) -> str:
    return (
        f"{r['case']:<16}{r['build_s']:>9.1f}{r['nbody']:>7}{r['nv']:>6}{r['ngeom']:>7}"
        f"{r['npair']:>7}{r['rows']:>7.0f}"
        f"{r['run']:>7.3f}{r['step']:>7.3f}{r['mj_step']:>9.3f}{r['python']:>8.3f}{r['drive_mm']:>10.1f}"
    )


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description="Time the MuJoCo worlds on a 1 m drive.")
    ap.add_argument("cases", nargs="*", help=f"cases to run: {', '.join(CASES)} (all)")
    ap.add_argument("--no-fold", action="store_true", help="keep idle bodies as their own")
    ap.add_argument("--no-sleep", action="store_true", help="turn MuJoCo sleep off")
    ap.add_argument("--no-split", action="store_true", help="one hull per body, no arm pairs")
    args = ap.parse_args(argv)
    for name in args.cases:
        if name not in CASES:
            ap.error(f"{name} isn't a case. Use {', '.join(CASES)}.")
    print("run, step, mj_step and python are seconds per simulated second.")
    print(HEADER)
    for name in args.cases or list(CASES):
        r = run(
            CASES[name], fold=not args.no_fold, sleep=not args.no_sleep, split=not args.no_split
        )
        print(line(r), flush=True)


if __name__ == "__main__":
    main()
