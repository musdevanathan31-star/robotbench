import math
from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m13"); m = w.model
trees = ["beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8"]
tj = {t: int(m.jnt_qposadr[m.joint(o.names["joints"][o.mech.group_of[(t, "main")]]).id]) for t in trees}
ang = lambda: {t: round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 1) for t, a in tj.items()}
w.reset(0)
for k in range(6):
    w.step(1.0, {}); print("untouched", k + 1, "s", ang())
qadr, dadr, q0, scale, _ = w._mech.joints["m13.insert"]
jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
for mm in [4, 8, 12, 16]:
    w.reset(0)
    w.data.qpos[qadr] = q0 + mm / scale
    m.jnt_limited[jid] = 1; lo = w.data.qpos[qadr]; m.jnt_range[jid] = (lo - 1e-6, lo + 1e-6)
    mujoco.mj_forward(m, w.data); w.step(2.0, {})
    print("insert", mm, "mm:", ang(), "young-trees", round(w.field_state().joints["m13.young-trees"], 1))
