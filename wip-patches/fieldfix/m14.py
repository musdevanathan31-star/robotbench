from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
for k in range(4):
    w.step(0.5, {})
    vs=[(np.linalg.norm(w.data.cvel[b][3:])*1000, w.model.body(b).name) for b in range(w.model.nbody) if w.model.body(b).name.startswith(('m14_','m7_'))]
    vs.sort(reverse=True); print(0.5*(k+1), [(round(a,2),n) for a,n in vs[:6]])
m = w.model; d = w.data
o = next(o for o in w._owners if o.name == "m14")
inv = {}
for g, b in o.bodies.items(): inv.setdefault(int(b), []).append(g)
for b in range(m.nbody):
    n = m.body(b).name
    if not (n.startswith("m14_") or n.startswith("m7_")): continue
    v = np.linalg.norm(d.cvel[b][3:]) * 1000
    if v > 0.5:
        gs = inv.get(b, [])
        parts = [i for g in gs for i, _ in o.mech.bodies[g]][:4] if n.startswith("m14_") else ""
        jn = [m.joint(j).name for j in range(m.njnt) if m.jnt_bodyid[j] == b]
        print(n, round(v, 2), "mm/s", parts, jn)
