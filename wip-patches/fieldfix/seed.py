import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "tree"); m = w.model
def ang(p):
    g = o.mech.group_of[(p, "main")]; jn = o.names["joints"].get(g)
    if jn is None: return None
    a = m.jnt_qposadr[m.joint(jn).id]; return round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 1)
w.reset(0)
for k in range(3):
    w.step(1.0, {}); st = w.field_state(); s = st.bodies["tree.seed"]
    print("untouched", k + 1, "lever", ang("beam_7_5"), "branch", ang("beam_bent_3x7_3"), "seed moved", round(math.dist(s.position, s.start_position), 1), "M09", score_run(ENV, w)["missions"]["M09"], sorted(st.touching_any("tree.seed")))
w.reset(0)
qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
for k in range(30):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 3.0 * (1 if scale > 0 else -1); w.step(0.1, {})
    if k % 5 == 4:
        st = w.field_state(); s = st.bodies["tree.seed"]
        print("push", (k + 1) / 10, "s platform", round(st.joints["tree.platform"], 1), "lever", ang("beam_7_5"), "branch", ang("beam_bent_3x7_3"), "seed moved", round(math.dist(s.position, s.start_position), 1), "M09", score_run(ENV, w)["missions"]["M09"], sorted(st.touching_any("tree.seed")), [round(v) for v in s.position], round(st.joints["tree.camera-trap"],1))


