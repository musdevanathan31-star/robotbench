"""Run SPIKE 3 Python programs against a virtual hub.

The stand-in modules in ``spike/stubs`` go first on the import path, so a program's
``import motor`` or ``from hub import port`` reaches the virtual hub. ``run_program`` runs
in the current process. ``run_subprocess`` runs a program in a separate Python process
with a wall-clock time limit and returns the motor trace as JSON, which is what the CLI
uses for programs you didn't write yourself.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from robotbench.spike.hub import VirtualHub

STUBS = Path(__file__).parent / "stubs"
STUB_MODULES = (
    "hub",
    "motor",
    "motor_pair",
    "runloop",
    "color_sensor",
    "distance_sensor",
    "force_sensor",
    "color",
)


def make_hub(
    model: str | Path | None,
    kinematic: bool = True,
    environment=None,
    physics: bool = False,
    mat: str | Path | None = None,
    mat_size_mm: tuple[float, float] = (1200, 900),
    free: bool = True,
    realism=None,
) -> VirtualHub:
    """A hub driving a model: kinematic by default, or MuJoCo dynamics with physics=True.

    With physics, the model stands on a floor (free=True lets it drive around) and a mat
    image, if given, lies on the floor centered on the origin for the color sensors.
    """
    asm = world = None
    if model is not None:
        from robotbench.solve.kinematics import KinematicWorld
        from robotbench.tdl.assemble import load
        from robotbench.tdl.check import run_checks

        asm = load(model)
        mech = run_checks(asm, collisions=False)
        if physics and mech is not None:
            from robotbench.physics.world import Environment, Mat, MujocoWorld

            environment = environment or Environment(Mat.load(mat, mat_size_mm) if mat else None)
            world = MujocoWorld(mech, free=free, environment=environment, realism=realism)
        elif kinematic and mech is not None:
            world = KinematicWorld(mech)
    return VirtualHub(asm, world, environment)


def run_program(
    source: str,
    hub: VirtualHub,
    filename: str = "program.py",
    seconds: float = 60.0,
    settle: float = 0.3,
) -> VirtualHub:
    hub.time_limit = seconds
    hub.activate()
    saved = {m: sys.modules.pop(m) for m in STUB_MODULES if m in sys.modules}
    sys.path.insert(0, str(STUBS))
    try:
        code = compile(source, filename, "exec")
        exec(code, {"__name__": "__main__", "__file__": filename})
    finally:
        sys.path.remove(str(STUBS))
        for m in STUB_MODULES:
            sys.modules.pop(m, None)
        sys.modules.update(saved)
    hub.settle(settle)
    return hub


def trace_json(hub: VirtualHub) -> dict:
    return {
        "time": hub.time,
        "motors": {p: round(m.position, 3) for p, m in hub.motors.items()},
        "events": hub.trace.events,
    }


def run_subprocess(
    program: str | Path, model: str | Path | None, seconds: float = 60.0, wall_limit: float = 120.0
) -> dict:
    cmd = [
        sys.executable,
        "-m",
        "robotbench.spike.runner",
        str(program),
        str(model or ""),
        str(seconds),
    ]
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=wall_limit)
    if out.returncode != 0:
        raise RuntimeError(out.stderr.strip().splitlines()[-1] if out.stderr else "failed")
    return json.loads(out.stdout.strip().splitlines()[-1])


if __name__ == "__main__":
    prog, model, secs = sys.argv[1], sys.argv[2] or None, float(sys.argv[3])
    hub = make_hub(model)
    run_program(Path(prog).read_text(encoding="utf-8"), hub, prog, secs)
    print(json.dumps(trace_json(hub)))
