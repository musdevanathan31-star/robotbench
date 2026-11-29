from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
mech = w._mech
for f in (0.0, 1.5):
    w.reset(0)
    qadr, dadr, q0, scale, _ = mech.joints["tree.platform"]
    for i in range(8):
        w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1)
        w.step(0.5, {})
        st = w.field_state()
        print(f, (i+1)/2, {k: round(v, 1) for k, v in st.joints.items() if k.startswith("tree")}, score_run(ENV, w)["missions"]["M09"])
