from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
st = w.field_state()
for b in ["m01.scan-marker", "m01.drone", "m01.axles", "m01-stand.lidar-map"]:
    s = st.bodies.get(b)
    if s: print(b, [round(v) for v in s.position], "half", [round(v) for v in s.half])
o = next(o for o in w._owners if o.name == "m01")
m = w.model
for g, jn in o.names["joints"].items():
    j = m.joint(jn); print("joint", jn, [i for i, _ in o.mech.bodies[g]][:2], "axis(world)", np.round(w.data.xaxis[j.id], 2), "anchor mm", np.round(w.data.xanchor[j.id] * 1000))
print({k: v for k, v in st.areas.items() if k[1] == "m01-survey-area"})
