from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(1.0, {}); st = w.field_state()
print("untouched lever", round(st.joints["m07.lever"], 1), "myc", round(st.joints["m07.mycelium"], 1))
for f, dur in [(3.0, 0.05), (-3.0, 0.05), (10.0, 0.03), (-10.0, 0.03), (1.0, 0.5), (-1.0, 0.5)]:
    w.reset(0)
    qadr, dadr, q0, scale, _ = w._mech.joints["m07.lever"]
    n = int(dur / 0.01); mx = 0
    for k in range(n):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1); w.step(0.01, {})
    w.data.qfrc_applied[:] = 0
    for k in range(150):
        w.step(0.01, {}); mx = max(mx, w.field_state().joints["m07.mycelium"]) if k % 10 == 0 else mx
    st = w.field_state()
    print(f, dur, "lever", round(st.joints["m07.lever"], 1), "myc", round(st.joints["m07.mycelium"], 1), "max", round(mx, 1), "M07", score_run(ENV, w)["missions"]["M07"])
