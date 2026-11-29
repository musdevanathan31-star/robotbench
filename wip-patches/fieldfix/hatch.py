from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
qadr, dadr, q0, scale, _ = w._mech.joints["m15.hatch"]
for k in range(15):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 0.05 * (1 if scale > 0 else -1); w.step(0.1, {})
st = w.field_state()
print("hatch", round(st.joints["m15.hatch"], 1), "touching", sorted(st.touching_any("m15.hatch")))
m = w.model; d = w.data
o = next(o for o in w._owners if o.name == "m15")
hb = o.bodies[o.mech.group_of[("m15/p32249_1", "main")]]
for i in range(d.ncon):
    c = d.contact[i]
    b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
    if hb in (b1, b2):
        other = b2 if b1 == hb else b1
        print("contact with body", m.body(other).name, "geom", m.geom(c.geom2 if b1 == hb else c.geom1).name, "pos", (c.pos * 1000).round(0), "dist", round(c.dist * 1000, 2))
print("hatch lowest z mm", )
