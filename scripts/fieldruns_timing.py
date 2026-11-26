"""Time a live run on an FLL field with FieldWorld (docs/build/fieldruns.md).

    uv run python scripts/fieldruns_timing.py [PROJECT] [--position "M01 push bar"]

It loads the project's robot with the start position's attachments, builds the FieldWorld
for the project's environment and docks, and runs the position's program twice at "As fast
as possible" with the same seed. It prints the build times, the wall time per simulated
second, and how much of it is the FieldWorld step.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

DEFAULT = Path.home() / "Documents" / "robotbench" / "projects" / "BIOGLOW 2026-27"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("project", nargs="?", default=str(DEFAULT))
    ap.add_argument("--position", default="M01 push bar")
    args = ap.parse_args()

    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live, programs, project

    root = Path(args.project)
    proj = project.open_project(root)
    env = proj.environment()
    phys = field.physics_folder(env)
    docks = field.project_docks(proj.settings, env)
    pos = next(r for r in project.read_positions(root) if r["name"] == args.position)

    t = time.perf_counter()
    att = live.attachment_key(pos.get("attachments"))
    rob = live.load_robot(proj.robot, default_catalog(), None, att, root)
    print(f"robot with attachments: {time.perf_counter() - t:.1f} s, {len(rob.mech.bodies)} bodies")
    t = time.perf_counter()
    mat = field.physics_mat(field.read_field(env, docks))
    sim = live.FieldSim(rob, field.physics_environment(phys, docks), mat)
    print(f"FieldWorld: {time.perf_counter() - t:.1f} s, {sim.world.model.nbody} MuJoCo bodies")

    w = sim.world
    spent = [0.0]
    step = w.step

    def timed(dt, refs):
        t0 = time.perf_counter()
        step(dt, refs)
        spent[0] += time.perf_counter() - t0

    w.step = timed
    ref = field.reference(rob.asm, rob.mech)
    start = field.start_from_mat(pos["x"], pos["y"], pos["heading"], ref)
    data = programs.read_program(root, pos["program"])
    prog = live.Program(pos["program"], data["kind"], data.get("text", ""), data.get("workspace"))
    for k in range(2):
        spent[0] = 0.0
        s = live.Settings.from_dict(
            {"physics": True, "seconds": 30, "mat": "field", "speed": 0, "seed": 1}
        )
        run = live.LiveRun(rob, prog, s, start, run_id=k + 1)
        run.field_sim, run.field_mat = sim, mat
        run.begin()
        while run.state != "done":
            time.sleep(0.1)
        sim_t = run.result.seconds
        per = 1 / run.rate() if run.rate() else float("nan")
        print(
            f"run {k + 1}: {run.result.reason}, {sim_t:.2f} simulated s, "
            f"{per:.2f} s per simulated second ({run.rate():.2f}x real time), "
            f"FieldWorld.step {spent[0] / sim_t:.2f} s of it"
        )
        x, y, h = w.pose_of("robot")
        print(f"  robot ends at x {x:.0f}, y {y:.0f}, heading {h:.0f}")


if __name__ == "__main__":
    main()
