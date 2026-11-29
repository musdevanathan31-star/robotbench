import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
mech = w._mech
k = next(i for i, h in enumerate(mech.holds) if h.name == "tree.seed"); h = mech.holds[k]
print("seed mass g", round(w.model.body_subtreemass[h.body] * 1000, 2))
mech._limit_f[k] = 1e9; mech._limit_t[k] = 1e9; mech._limit_tilt[k] = 1e9
def run(push):
    w.reset(0)
    mech._limit_f[k] = 1e9; mech._limit_t[k] = 1e9
    qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
    mf = mt = 0.0; rows = []
    for i in range(300):
        w.data.qfrc_applied[:] = 0
        if push: w.data.qfrc_applied[dadr] = 3.0 * (1 if scale > 0 else -1)
        w.step(0.01, {})
        mf = max(mf, h.force); mt = max(mt, h.torque)
        if i % 25 == 24: rows.append((round((i+1)/100, 2), round(h.force, 4), round(h.torque, 6)))
    print("push" if push else "rest", "max force", round(mf, 4), "max torque", round(mt, 6)); print(rows)
run(False); run(True)
