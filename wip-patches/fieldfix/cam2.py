from pathlib import Path
import mujoco, numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
qadr, dadr, q0, scale, mid = w._mech.joints["tree.camera-trap"]
m = w.model; d = w.data
w.reset(0)
for a in [-30, -10, -5, 0, 2, 5, 10, 30, 60, 90]:
    d.qpos[qadr] = q0 + a / scale; d.qvel[:] = 0; mujoco.mj_forward(m, d)
    print(a, "gravity torque in reading direction (N m):", round(-d.qfrc_bias[dadr] * np.sign(scale), 5), "contacts", d.ncon)
