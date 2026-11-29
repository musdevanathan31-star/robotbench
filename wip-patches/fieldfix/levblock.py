from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
o = next(o for o in w._owners if o.name == "m06"); m = w.model; d = w.data
gi = {n: g for g, n in o.names["hull_geoms"]}
qadr, dadr, q0, scale, _ = w._mech.joints["m07.lever"]
for k in range(50):
    d.qfrc_applied[:] = 0; d.qfrc_applied[dadr] = 2.0 * (1 if scale > 0 else -1); w.step(0.01, {})
print("lever", round(w.field_state().joints["m07.lever"], 1), "myc", round(w.field_state().joints["m07.mycelium"], 1))
mov = {o.bodies[o.mech.group_of[(p, "main")]] for p in ["beam_15_1", "beam_5_2", "beam_bent_3x7_1", "beam_bent_3x7_2"]}
for i in range(d.ncon):
    c = d.contact[i]; b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
    if (b1 in mov) != (b2 in mov) or (b1 in mov and b2 in mov and b1 != b2):
        n1, n2 = m.geom(c.geom1).name, m.geom(c.geom2).name
        p1 = [i for i, _ in o.mech.bodies[gi[n1]]][:2] if n1 in gi else n1
        p2 = [i for i, _ in o.mech.bodies[gi[n2]]][:2] if n2 in gi else n2
        print(m.body(b1).name, p1, "|", m.body(b2).name, p2, "dist", round(c.dist * 1000, 2))
