import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); p0 = w.pose_of("tree.seed"); w.step(1.0, {}); p1 = w.pose_of("tree.seed")
o = next(o for o in w._owners if o.name == "tree"); m = w.model
def ang(p):
    g = o.mech.group_of[(p, "main")]; jn = o.names["joints"].get(g)
    a = m.jnt_qposadr[m.joint(jn).id]; return round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 2)
print("seed drift", round(math.dist(p0[:2], p1[:2]), 2), "lever", ang("beam_7_5"), "branch", ang("beam_bent_3x7_3"))
