import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.physics.world import _tree
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m05")
m = o.mech
nm = lambda g: [i for i,_ in m.bodies[g]][:3]
print("ground", m.ground, nm(m.ground))
for j in m.joints:
    if j.kind != "fixed":
        a, b = m.group_of[j.a], m.group_of[j.b]
        print("kept", j.kind, a, nm(a), b, nm(b))
print("joints", o.names["joints"])
w.reset(0)
def pos():
    return {p: w.data.xpos[o.bodies[m.group_of[(p, "main")]]].copy() for p in ["p32271_2", "p32316_3", "p32524_1"]}
p0 = pos(); w.step(1.0, {}); p1 = pos()
print({k: round(float(np.linalg.norm(p1[k]-p0[k])*1000), 1) for k in p0}, "root", round(w.field_state().joints["m05.root"], 1))
