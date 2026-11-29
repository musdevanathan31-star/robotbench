from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
o = next(o for o in w._owners if o.name == "m13"); m = w.model; d = w.data
b = int(o.bodies[o.mech.group_of[("beam_7_7", "main")]])
mujoco.mj_forward(m, d)
print("tree body", m.body(b).name)
geoms = [gg for gg in range(m.ngeom) if m.geom_bodyid[gg] == b]
print("hull groups", sorted({gi for gi, n in o.names["hull_geoms"] if o.names["bodies"][gi] == m.body(b).name}))
b = m.geom_bodyid[geoms[0]] if geoms else b
print("tree geoms", [m.geom(g).name for g in geoms])
for i in range(d.ncon):
    c = d.contact[i]
    if c.geom1 in geoms or c.geom2 in geoms:
        other = c.geom2 if c.geom1 in geoms else c.geom1
        print("contact", m.geom(other).name, "body", m.body(m.geom_bodyid[other]).name, "dist mm", round(c.dist * 1000, 2))
# distance to every other m13 geom (incl. excluded) via mj_geomDistance
fromto = np.zeros(6)
res = []
for g in geoms:
    for h in range(m.ngeom):
        if m.geom_bodyid[h] == b or not m.geom(h).name.startswith("m12_"): continue
        dist = mujoco.mj_geomDistance(m, d, g, h, 0.01, fromto)
        if dist < 0.002: res.append((round(dist * 1000, 2), m.geom(g).name, m.geom(h).name, m.body(m.geom_bodyid[h]).name))
for r in sorted(res)[:12]: print(r)
print("excluded pairs with tree body:", [(m.body(m.exclude_signature[k] >> 16).name, m.body(m.exclude_signature[k] & 0xFFFF).name) for k in range(m.nexclude) if b in (m.exclude_signature[k] >> 16, m.exclude_signature[k] & 0xFFFF)])
