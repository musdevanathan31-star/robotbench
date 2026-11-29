"""Hold the M13 insert at a reading, let the trees settle, print angles and save tree poses."""
import sys, math, json
from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m13")
m = w.model
qadr, dadr, q0, scale, _ = w._mech.joints["m13.insert"]
jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
trees = ["beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8"]
tj = {}
for t in trees:
    g = o.mech.group_of[(t, "main")]
    tj[t] = int(m.jnt_qposadr[m.joint(o.names["joints"][g]).id])
out = {}
for r in [float(v) for v in sys.argv[1:]]:
    w.reset(0)
    w.data.qpos[qadr] = q0 + r / scale
    m.jnt_limited[jid] = 1; m.jnt_range[jid] = (w.data.qpos[qadr] - 1e-6, w.data.qpos[qadr] + 1e-6)
    mujoco.mj_forward(m, w.data)
    w.step(2.0, {})
    ang = {t: round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 1) for t, a in tj.items()}
    print("insert reading", round(w.field_state().joints["m13.insert"], 1), "trees", ang, "young-trees", round(w.field_state().joints["m13.young-trees"], 1))
    P = w.part_poses()
    F0 = o.asm.instances["frame_7x11_1"].matrix
    rel = {t: (F0 @ np.linalg.inv(P["m13/frame_7x11_1"]) @ P[f"m13/{t}"]).tolist() for t in trees + ["p64782_1"]}
    out[str(r)] = {"angles": ang, "poses": rel}
json.dump(out, open(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix\m13rest.json", "w"))
