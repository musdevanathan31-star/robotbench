from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0); w.field_state()
o = next(o for o in w._owners if o.name == "m12")
adr, scale = next((a, s) for n, a, s in w._adapter.joints if n == "m12.cane")
q0 = w.model.qpos0[adr]
for r in [-30, -10, -5, 0, 10, 45, 90]:
    w.data.qpos[adr] = q0 + r / scale; mujoco.mj_forward(w.model, w.data)
    P = w.part_poses()
    a = P["m12/tree/angle_connector_1_1"][:3,3]; b = P["m12/tree/beam_1_1"][:3,3]; t = P["m12/tree/p74611_1"][:3,3]
    print(r, "pivot-ish", a.round(0), "top", b.round(0), "tree", t.round(0))
w.data.qpos[adr] = q0; mujoco.mj_forward(w.model, w.data)
w.step(1.0, {})
print("rest after 1 s:", round(w.field_state().joints["m12.cane"], 1))
