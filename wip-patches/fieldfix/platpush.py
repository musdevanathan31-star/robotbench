import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
st = w.field_state()
print("untouched 2 s:", round(st.joints["tree.platform"], 1), score_run(ENV, w)["missions"]["M09"], "events", [e["kind"] for e in w.events()][:5])
for f in [1.5, 2.0, 3.0]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
    out = []
    for k in range(15):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1); w.step(0.1, {})
        out.append(round(w.field_state().joints["tree.platform"], 1))
    st = w.field_state(); s = st.bodies["tree.seed"]
    print(f, out, "M09", score_run(ENV, w)["missions"]["M09"], "seed moved", round(math.dist(s.position, s.start_position), 1), sorted(st.touching_any("tree.seed")), [e["kind"] for e in w.events()][:5])
    w.data.qfrc_applied[:] = 0; w.step(1.0, {})
    print("   release:", round(w.field_state().joints["tree.platform"], 1))
