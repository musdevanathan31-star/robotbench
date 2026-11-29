import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
m = w.model
# hinge joints of the m06 placement
o = next(o for o in w._owners if o.name == "m06")
print("owner joints:", o.names["joints"])
jn = {g: n for g, n in o.names["joints"].items()}
def angles():
    return {g: round(math.degrees(w.data.qpos[m.jnt_qposadr[m.joint(n).id]] - m.qpos0[m.jnt_qposadr[m.joint(n).id]]), 1) for g, n in jn.items()}
print("meshes:", o.names.get("meshes"))
res = score_run(ENV, w)
for c in res.get("checks", [])[:0]:
    pass
print({k: v for k, v in res.items() if k not in ("missions",)}.keys())
qadr, dadr, q0, scale, mid = w._mech.joints["m06.ant"]
for k in range(10):
    w.data.qfrc_applied[:] = 0
    w.data.qfrc_applied[dadr] = 0.5
    w.step(0.1, {})
    print(round(w.field_state().joints["m06.ant"], 1), angles(), {b: round(math.dist(s.position, s.start_position), 1) for b, s in w.field_state().bodies.items() if "fragment" in b})
st = w.field_state()
for f in range(1, 5):
    print(f, st.areas.get((f"m06.fragment-{f}", "m06-nest-inside")))
