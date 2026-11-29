from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
for k in range(3):
    w.step(1.0, {}); st = w.field_state()
    print("untouched", k + 1, "lever", round(st.joints["m07.lever"], 1), "myc", round(st.joints["m07.mycelium"], 1), "M07", score_run(ENV, w)["missions"]["M07"])
for f in [3.0, -3.0]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["m07.lever"]
    mx = -999
    for k in range(100):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1); w.step(0.01, {})
        mx = max(mx, w.field_state().joints["m07.mycelium"])
    w.data.qfrc_applied[:] = 0
    for k in range(100):
        w.step(0.01, {}); mx = max(mx, w.field_state().joints["m07.mycelium"])
    st = w.field_state()
    print("pull", f, "N 1 s: lever", round(st.joints["m07.lever"], 1), "myc", round(st.joints["m07.mycelium"], 1), "peak", round(mx, 1), "M07", score_run(ENV, w)["missions"]["M07"])
