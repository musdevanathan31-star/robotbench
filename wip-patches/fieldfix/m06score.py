import math, json
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
qadr, dadr, q0, scale, mid = w._mech.joints["m06.ant"]
for k in range(10):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 0.5; w.step(0.1, {})
out = score_run(ENV, w)
for m in out["list"]:
    if m["id"] == "M06":
        print(json.dumps(m, indent=1, default=str)[:3000])
st = w.field_state()
for b in ["m06.nest", "m06.fragment-1", "m06.fragment-4", "m06.ant"]:
    s = st.bodies[b]; print(b, [round(v) for v in s.position], [round(v) for v in s.half] if hasattr(s, "half") else "")
