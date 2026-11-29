"""Build the BIOGLOW FieldWorld, check the untouched field, then push a named joint."""
import sys, time, math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run

R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
name, mission = sys.argv[1], sys.argv[2]
forces = [float(v) for v in sys.argv[3:]]
t0 = time.time()
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
print(f"built in {time.time()-t0:.0f} s")
w.reset(0)
sc = score_run(ENV, w)["missions"]
print("untouched:", {k: v for k, v in sc.items() if v}, "joints", w.field_state().joints)
w.step(1.0, {})
st = w.field_state()
sc = score_run(ENV, w)["missions"]
print("after 1 s:", {k: v for k, v in sc.items() if v}, "warnings", int(w.data.warning.number.sum()))
for b, s in st.bodies.items():
    if b.split(".")[0] == mission.lower() or b.startswith(name.split(".")[0]):
        print(f"   {b}: moved {math.dist(s.position, s.start_position):.1f} mm")
for f in forces:
    w.reset(0)
    qadr, dadr, q0, scale, mid = w._mech.joints[name]
    out = []
    for k in range(10):
        w.data.qfrc_applied[:] = 0
        w.data.qfrc_applied[dadr] = f * (1 if scale > 0 else -1)
        w.step(0.1, {})
        out.append(round(w.field_state().joints[name], 1))
    sc = score_run(ENV, w)["missions"].get(mission)
    w.data.qfrc_applied[:] = 0
    w.step(1.0, {})
    sc2 = score_run(ENV, w)["missions"].get(mission)
    st = w.field_state()
    print(f"{name} push {f:+.3f}: {out}; score {sc}; 1 s after release {st.joints[name]:.1f}, score {sc2}")
    for b, s in st.bodies.items():
        if b.split(".")[0] == mission.lower():
            print(f"   {b}: moved {math.dist(s.position, s.start_position):.1f} mm")
