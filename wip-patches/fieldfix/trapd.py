from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0); mujoco.mj_forward(w.model, w.data)
o = next(o for o in w._owners if o.name == "m06"); m = w.model; d = w.data
tb = o.bodies[o.mech.group_of[("beam_5_2", "main")]]
gi = {n: gi for gi, n in o.names["hull_geoms"]}
lb = o.bodies[o.mech.group_of[("beam_15_1", "main")]]
rb = o.bodies[o.mech.ground]
def geoms(b): return [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
print("trap body", m.body(tb).name, len(geoms(tb)), "lever body", m.body(lb).name, len(geoms(lb)), "root", m.body(rb).name, len(geoms(rb)))
ft = np.zeros(6); res = []
for g in geoms(tb):
    for h in range(m.ngeom):
        hb = m.geom_bodyid[h]
        if hb in (tb,) or not m.body(hb).name.startswith("m6_"): continue
        dist = mujoco.mj_geomDistance(m, d, g, h, 0.02, ft)
        if dist < 0.01: res.append((round(dist * 1000, 2), m.geom(h).name, m.body(hb).name, [i for i, _ in o.mech.bodies[gi[m.geom(h).name]]][:3] if m.geom(h).name in gi else None))
for r in sorted(res)[:8]: print(r)
ex = [(m.body(s >> 16).name, m.body(s & 0xFFFF).name) for s in m.exclude_signature[:m.nexclude]]
print("excluded with trap:", [e for e in ex if m.body(tb).name in e])
