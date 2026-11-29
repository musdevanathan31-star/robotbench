from pathlib import Path
import math
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
st = w.field_state(); b = st.bodies["tree.vine"]
print("untouched:", "moved", round(math.dist(b.position, b.start_position), 1), "M08", score_run(ENV, w)["missions"]["M08"], sorted(st.touching_any("tree.vine")))
for tq in []:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["tree.vine"]
    out = []
    for k in range(10):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = tq * (1 if scale > 0 else -1); w.step(0.1, {})
        out.append(round(w.field_state().joints["tree.vine"]))
    w.data.qfrc_applied[:] = 0; w.step(1.5, {})
    st = w.field_state()
    print(tq, out, "after", round(st.joints["tree.vine"]), "M08", score_run(ENV, w)["missions"]["M08"])
# lift: push the vine body up with an external force on its lowest point region
import mujoco, numpy as np
for f in [0.5, 2.0, 4.0]:
    w.reset(0)
    st = w.field_state()
    bid = w.model.body(next(dd["body"] for o in w._owners for n, dd in o.names.get("detached", {}).items() if n == "tree.vine")).id
    h = next(h for h in w._mech.holds if h.name == "tree.vine")
    k = 0
    while k < 50 and w._mech._state["active"][h.index if hasattr(h, "index") else w._mech.holds.index(h)]:
        w.data.xfrc_applied[:] = 0; w.data.xfrc_applied[bid, 2] = f; w.step(0.01, {}); k += 1
    print("  released after", k * 10, "ms")
    w.data.xfrc_applied[:] = 0; w.step(2.0, {})
    st = w.field_state(); b = st.bodies["tree.vine"]
    print("lift", f, "N: moved", round(math.dist(b.position, b.start_position), 1), "M08", score_run(ENV, w)["missions"]["M08"], sorted(st.touching_any("tree.vine")))
