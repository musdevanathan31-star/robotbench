from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
print("untouched 2 s:", round(w.field_state().joints["tree.camera-trap"], 1), score_run(ENV, w)["missions"]["M09"])
for tq in [0.002, 0.01, 0.05, -0.05]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["tree.camera-trap"]
    out = []
    for k in range(10):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = tq * (1 if scale > 0 else -1); w.step(0.1, {})
        out.append(round(w.field_state().joints["tree.camera-trap"], 1))
    w.data.qfrc_applied[:] = 0; w.step(1.0, {})
    print(tq, out, "after", round(w.field_state().joints["tree.camera-trap"], 1), "M09", score_run(ENV, w)["missions"]["M09"])
