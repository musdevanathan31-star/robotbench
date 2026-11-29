import math, sys
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
mech = w._mech
k = next(i for i, h in enumerate(mech.holds) if h.name == "tree.seed"); h = mech.holds[k]
w.reset(0); w.step(3.0, {}); st = w.field_state(); s = st.bodies["tree.seed"]
print("rest active", h.active, "moved", round(math.dist(s.position, s.start_position), 2), score_run(ENV, w)["missions"]["M09"])
for f in (1.5, 2.0, 3.0, 6.0):
    w.reset(0)
    qadr, dadr, q0, scale, _ = mech.joints["tree.platform"]
    rel = None
    for i in range(400):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1)
        w.step(0.01, {})
        if rel is None and not h.active: rel = (round((i+1)/100, 2), round(w.field_state().joints["tree.platform"], 1))
    st = w.field_state(); s = st.bodies["tree.seed"]
    print(f, "N released at", rel, "platform", round(st.joints["tree.platform"], 1), "seed z", round(s.position[2]), sorted(st.touching_any("tree.seed")), "M09", score_run(ENV, w)["missions"]["M09"])
