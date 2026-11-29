import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
qadr, dadr, q0, scale, _ = w._mech.joints["m03.flag"]
def show(t):
    st = w.field_state(); b = st.bodies["m03.rock"]
    print(t, "flag", round(st.joints["m03.flag"], 1), "rock moved", round(math.dist(b.position, b.start_position), 1), "M03", score_run(ENV, w)["missions"]["M03"], [e["kind"] for e in w.events()][:3])
w.step(1.0, {}); show("untouched")
for tq, lab in [(0.3, "flip"), (-0.3, "flip back")]:
    for k in range(20):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = tq * (1 if scale > 0 else -1); w.step(0.1, {})
    w.data.qfrc_applied[:] = 0; w.step(1.0, {}); show(lab)
