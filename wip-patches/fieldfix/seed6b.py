import math, sys
import numpy as np, mujoco
from pathlib import Path
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
mech = w._mech; m, d = w.model, w.data
k = next(i for i, h in enumerate(mech.holds) if h.name == "tree.seed"); h = mech.holds[k]
w.reset(0); m, d = w.model, w.data
qadr, dadr, q0, scale, _ = mech.joints["tree.platform"]
for i in range(56):
    d.qfrc_applied[:] = 0; d.qfrc_applied[dadr] = 6.0 * (1 if scale > 0 else -1); w.step(0.005, {})
for i in range(60):
    d.qfrc_applied[:] = 0; d.qfrc_applied[dadr] = 6.0 * (1 if scale > 0 else -1); w.step(0.001, {})
    b = h.body
    v = d.cvel[b]
    cs = []
    for c in d.contact[:d.ncon]:
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if b in (b1, b2):
            o = b2 if b1 == b else b1
            cs.append((m.body(o).name, m.geom(c.geom2 if b1 == b else c.geom1).name, round(c.dist * 1000, 2)))
    print(round(d.time, 3), [round(x) for x in d.xpos[b] * 1000], round(float(np.linalg.norm(v[3:])), 2), cs[:4])
