from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m14"); m = w.model; d = w.data
print("m14 joints:", {g: [i for i, _ in o.mech.bodies[g]][:2] for g in o.names["joints"]})
w.reset(0)
c = w.field_state().bodies["m14.station"].position
name = "m02.seed-1"
h0 = next(hh for hh in w._mech.holds if hh.name == name); w._mech.release(h0, "test")
x, y, h = w.pose_of(name); b = w.field_state().bodies[name]
w.move_body(name, (c[0] - (b.position[0] - x), c[1] - (b.position[1] - y), h), start=False)
print("seed at", [round(v) for v in w.field_state().bodies[name].position])
w.step(1.5, {})
print("seed at", [round(v) for v in w.field_state().bodies[name].position])
gi = {n: g for g, n in o.names["hull_geoms"]}
sb = m.body(next(dd["body"] for oo in w._owners for n, dd in oo.names.get("detached", {}).items() if n == name)).id
for i in range(d.ncon):
    cc = d.contact[i]; b1, b2 = m.geom_bodyid[cc.geom1], m.geom_bodyid[cc.geom2]
    if sb in (b1, b2):
        og = cc.geom2 if b1 == sb else cc.geom1
        n = m.geom(og).name
        print("seed contact", n, m.body(m.geom_bodyid[og]).name, [i for i, _ in o.mech.bodies[gi[n]]][:3] if n in gi else "", "z mm", round(cc.pos[2] * 1000, 1))
