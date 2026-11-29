import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
fs = w._state_adapter()
bodies = {b.name: b for b in fs.bodies} if hasattr(fs, "bodies") and not isinstance(fs.bodies, dict) else None
print(type(fs).__name__, [a for a in dir(fs) if not a.startswith("__")][:40])
nb = [b for b in fs.bodies if b.name == "m06.nest"][0]
o = nb.owner
print("frame", nb.frame, "groups", nb.groups[:80])
m = w.model
def gpos():
    return {g: w.data.xpos[m.body(o.names["bodies"][g]).id].copy() for g in nb.groups}
p0 = gpos()
w.step(1.0, {})
p1 = gpos()
for g in nb.groups:
    d = np.linalg.norm(p1[g]-p0[g])*1000
    if d > 0.5: print("group", g, [i for i,_ in o.mech.bodies[g]][:5], o.names["bodies"][g], round(d,1))
