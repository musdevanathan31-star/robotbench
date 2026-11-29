import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m13"); m = w.model
trees = ["beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8"]
tj = {t: int(m.jnt_qposadr[m.joint(o.names["joints"][o.mech.group_of[(t, "main")]]).id]) for t in trees}
ang = lambda: {t: round(math.degrees(w.data.qpos[a] - m.qpos0[a]), 1) for t, a in tj.items()}
w.reset(0); w.step(3.0, {}); print("untouched 3 s", ang(), "insert", round(w.field_state().joints["m13.insert"], 1))
qadr, dadr, q0, scale, _ = w._mech.joints["m13.insert"]
for target in [8, 16]:
    w.reset(0); k = 0
    while w.field_state().joints["m13.insert"] < target and k < 300:
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 1.5 * (1 if scale > 0 else -1); w.step(0.01, {}); k += 1
    w.data.qfrc_applied[:] = 0; w.step(2.0, {})
    print("pushed to", target, "-> insert", round(w.field_state().joints["m13.insert"], 1), ang(), "young-trees", round(w.field_state().joints["m13.young-trees"], 1))
