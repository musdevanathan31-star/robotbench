import math, sys
from pathlib import Path
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
mech = w._mech
k = next(i for i, h in enumerate(mech.holds) if h.name == "tree.seed"); h = mech.holds[k]
f = float(sys.argv[1])
w.reset(0)
qadr, dadr, q0, scale, _ = mech.joints["tree.platform"]
for i in range(400):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1)
    w.step(0.005, {})
    st = w.field_state(); s = st.bodies["tree.seed"]
    if i % 4 == 3 and i > 40: print(round((i+1)*0.005, 3), h.active, round(st.joints["tree.platform"], 1), [round(v) for v in s.position], sorted(st.touching_any("tree.seed"))[:3])
