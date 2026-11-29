"""Pose each run's lift arm 90 degrees above its file pose, report where the tip points, and
render the posed robot.

Usage: arm_start_proto.py [m02 m04 ...]
"""
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from ruamel.yaml import YAML

H = Path(r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
sys.path.insert(0, str(H))
import make_handouts as mh  # noqa: E402

from robotbench.export.ldraw import to_mpd  # noqa: E402
from robotbench.solve.kinematics import KinematicWorld  # noqa: E402
from robotbench.tdl.assemble import load  # noqa: E402
from robotbench.tdl.check import run_checks  # noqa: E402

MOTOR = "front/motor"
OUT = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\armstart")


def pose_arm(asm, mech, up_deg):
    """Turn motor D so the arm rises up_deg; set every instance to its posed matrix.
    Returns the tip's elevation in degrees (0 level, 90 straight up) and the angle reached."""
    atts = [i for i, inst in asm.instances.items() if i.startswith("att") and inst.matrix is not None]
    kw = KinematicWorld(mech)

    def origin(k, iid):
        return k.body_pose(iid, asm.instances[iid].part.bodies[0].name)

    before = {i: origin(kw, i) for i in atts}
    kw.step(1.0, {MOTOR: 10.0})
    after = {i: origin(kw, i) for i in atts}
    moved = {i: np.linalg.norm(after[i][:3, 3] - before[i][:3, 3]) for i in atts}
    tip = max(moved, key=moved.get)
    d = after[tip] @ np.linalg.inv(before[tip])
    rotv = __import__("scipy.spatial.transform", fromlist=["Rotation"]).Rotation.from_matrix(d[:3, :3]).as_rotvec()
    step_deg = math.degrees(np.linalg.norm(rotv))
    centre = np.linalg.lstsq(np.eye(3) - d[:3, :3], d[:3, 3], rcond=None)[0]
    up = after[tip][1, 3] < before[tip][1, 3]
    up_per_motor = step_deg / 10.0 * (1 if up else -1)
    kw = KinematicWorld(mech)
    deg = up_deg / up_per_motor
    t = max(1.0, abs(deg) / 90.0)
    kw.step(t, {MOTOR: deg / t})
    for iid, inst in asm.instances.items():
        if inst.matrix is None or not inst.part.bodies:
            continue
        b0 = inst.part.bodies[0]
        inst.matrix = kw.body_pose(iid, b0.name) @ np.linalg.inv(b0.matrix)
    p0 = before[tip][:3, 3]
    p1 = asm.instances[tip].matrix @ asm.instances[tip].part.bodies[0].matrix
    reached = math.degrees(math.acos(np.clip(np.dot(p0 - centre, p1[:3, 3] - centre)
                                             / (np.linalg.norm(p0 - centre) * np.linalg.norm(p1[:3, 3] - centre)), -1, 1)))
    v = p1[:3, 3] - centre
    elev = math.degrees(math.atan2(-v[1], math.hypot(v[0], v[2])))
    v0 = p0 - centre
    elev0 = math.degrees(math.atan2(-v0[1], math.hypot(v0[0], v0[2])))
    return elev0, elev, reached, tip


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    data = YAML(typ="safe").load((H / "missions.yaml").read_text(encoding="utf-8"))
    keys = sys.argv[1:] or [k for k in data if k.startswith("m")]
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for k in keys:
            m = data[k]
            for idx, run in enumerate(m.get("runs") or [], 1):
                if not any("arm" in s for s in run["route"]):
                    continue
                sub = {"attachments": [dict(file=f, **m["attachments"][f]) for f in run["uses"]]}
                sub["pins_pushed_in"] = any(m["attachments"][f].get("pins_pushed_in") for f in run["uses"])
                fit = tmp / f"{k}_{idx}.tdl.yaml"
                fit.write_text(mh.fit_text(sub), encoding="utf-8")
                asm = load(fit)
                mech = run_checks(asm, collisions=False)
                e0, e1, got, tip = pose_arm(asm, mech, float(run.get("arm_start", 90)))
                mpd = OUT / f"{k}_run{idx}_start.mpd"
                mpd.write_text(to_mpd(asm), encoding="utf-8")
                png = OUT / f"{k}_run{idx}_start.png"
                subprocess.run([sys.executable, "-m", "robotbench.cli", "render", str(mpd), "--view", "iso",
                                "--size", "1000x800", "-o", str(png)], capture_output=True, check=False)
                print(f"{k} run {idx}: tip {tip}: file pose {e0:.0f} deg, after +90: {e1:.0f} deg "
                      f"(turned {got:.0f}); {png.name} {'ok' if png.exists() else 'MISSING'}", flush=True)


if __name__ == "__main__":
    main()
