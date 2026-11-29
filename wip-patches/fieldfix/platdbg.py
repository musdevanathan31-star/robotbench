from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(1.0, {})
qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
for k in range(10):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 2.0 * (1 if scale > 0 else -1); w.step(0.1, {})
    st = w.field_state(); m9 = next(m for m in score_run(ENV, w)["list"] if m["id"] == "M09")
    print(k, round(st.joints["tree.platform"], 1), round(st.joints["tree.camera-trap"], 1), [c["passed"] for c in m9["conditions"]])
