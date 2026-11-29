import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m13"); m = w.model
trees = ["beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8"]
tj = {t: int(m.jnt_qposadr[m.joint(o.names["joints"][o.mech.group_of[(t, "main")]]).id]) for t in trees}
ang = lambda: {t: round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 1) for t, a in tj.items()}
w.reset(0); w.step(2.0, {})
print("untouched:", round(w.field_state().joints["m13.insert"], 1), ang(), "M13", score_run(ENV, w)["missions"]["M13"])
for f in [0.5, 1.5, 3.0]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["m13.insert"]
    for k in range(10):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1); w.step(0.1, {})
    print(f, "insert", round(w.field_state().joints["m13.insert"], 1), ang())
    w.data.qfrc_applied[:] = 0; w.step(1.0, {})
    print("   release", round(w.field_state().joints["m13.insert"], 1), ang())
