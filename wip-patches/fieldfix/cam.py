from pathlib import Path
import mujoco, numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
qadr, dadr, q0, scale, mid = w._mech.joints["tree.camera-trap"]
m = w.model
jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
print("limited", m.jnt_limited[jid], "range", np.degrees(m.jnt_range[jid]-q0)*np.sign(scale), "damp", m.dof_damping[dadr], "fric", m.dof_frictionloss[dadr])
for a in [-20, -5, -1, 1, 5, 20]:
    w.reset(0)
    w.data.qpos[qadr] = q0 + a / scale; mujoco.mj_forward(m, w.data)
    w.step(1.5, {})
    print(a, "->", round(w.field_state().joints["tree.camera-trap"], 1))
