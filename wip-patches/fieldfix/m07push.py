import math
from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m06")
def arm_angles():
    out = {}
    for p in ["beam_bent_3x7_1", "beam_bent_3x7_2", "p42195_2"]:
        b = o.bodies[o.mech.group_of[(p, "main")]]
        out[p] = w.data.xpos[b].copy()
    return out
w.reset(0)
a0 = arm_angles()
w.step(1.0, {})
a1 = arm_angles()
print("untouched 1 s:", {k: round(float(np.linalg.norm(a1[k]-a0[k])*1000),1) for k in a0}, "myc", round(w.field_state().joints["m07.mycelium"],1), {k:v for k,v in score_run(ENV,w)["missions"].items() if v})
for tq in [0.05, 0.1, 0.2]:
    w.reset(0)
    qadr, dadr, q0, scale, mid = w._mech.joints["m07.mycelium"]
    out = []
    for k in range(20):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = tq * (1 if scale > 0 else -1); w.step(0.1, {})
        out.append(round(w.field_state().joints["m07.mycelium"]))
    sc = score_run(ENV, w)["missions"].get("M07")
    w.data.qfrc_applied[:] = 0; w.step(1.0, {})
    print(tq, out, "M07", sc, "after release", round(w.field_state().joints["m07.mycelium"]), score_run(ENV, w)["missions"].get("M07"), "events", [e["kind"] for e in w.events()][:5])
