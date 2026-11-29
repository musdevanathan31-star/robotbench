import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
m = w.model; d = w.data
for k in range(2):
    w.step(1.0, {})
    vs = sorted(((np.linalg.norm(d.cvel[b][3:]) * 1000, m.body(b).name) for b in range(m.nbody) if m.body(b).name.startswith(("m14_", "m7_"))), reverse=True)
    print("untouched", k + 1, "s fastest", [(round(a, 2), n) for a, n in vs[:3]], "M14", score_run(ENV, w)["missions"]["M14"])
st = w.field_state()
c = st.bodies["m14.station"].position
print("station", [round(v) for v in c])
for name in ["m02.seed-1", "tree.seed", "m11.seed"]:
    w.reset(0)
    x, y, h = w.pose_of(name)
    b = w.field_state().bodies[name]
    off = (b.position[0] - x, b.position[1] - y)
    h0 = next(hh for hh in w._mech.holds if hh.name == name)
    w._mech.release(h0, "test")
    w.move_body(name, (c[0] - off[0], c[1] - off[1], h), start=False)
    # lift it above the station
    o = w.field_state().bodies[name]
    print(name, "placed at", [round(v) for v in o.position])
    w.step(1.5, {})
    st = w.field_state(); o = st.bodies[name]
    print("  dropped", [round(v) for v in o.position], sorted(st.touching_any(name)), score_run(ENV, w)["missions"]["M14"])
    bid = w.model.body(next(dd["body"] for oo in w._owners for n, dd in oo.names.get("detached", {}).items() if n == name)).id
    for k in range(100):
        w.data.xfrc_applied[:] = 0; w.data.xfrc_applied[bid, :3] = [0.3, 0.2, -2.0]; w.step(0.01, {})
    w.data.xfrc_applied[:] = 0; w.step(1.5, {})
    st = w.field_state(); o = st.bodies[name]
    print("  pushed down", [round(v) for v in o.position], "touching", sorted(st.touching_any(name)), "M14", score_run(ENV, w)["missions"]["M14"])
