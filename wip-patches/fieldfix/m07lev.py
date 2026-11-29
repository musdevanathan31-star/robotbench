from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
for k in range(4):
    w.step(0.5, {}); st = w.field_state()
    print("untouched", 0.5*(k+1), "lever", round(st.joints["m07.lever"], 1), "myc", round(st.joints["m07.mycelium"], 1), "M07", score_run(ENV, w)["missions"]["M07"])
for f in [0.5, 1.0, 2.0]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["m07.lever"]
    out = []
    for k in range(10):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1); w.step(0.1, {})
        st = w.field_state(); out.append((round(st.joints["m07.lever"]), round(st.joints["m07.mycelium"])))
    w.data.qfrc_applied[:] = 0; w.step(1.5, {})
    st = w.field_state()
    print(f, out, "after", round(st.joints["m07.lever"]), round(st.joints["m07.mycelium"]), "M07", score_run(ENV, w)["missions"]["M07"])
