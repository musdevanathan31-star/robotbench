"""Push a named field joint with a steady torque and report how far it turns."""
import sys
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run

R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
name, mission = sys.argv[1], sys.argv[2]
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
for tq in [float(v) for v in sys.argv[3:]]:
    w.reset(0)
    qadr, dadr, q0, scale, mid = w._mech.joints[name]
    out = []
    for k in range(10):
        w.data.qfrc_applied[:] = 0
        w.data.qfrc_applied[dadr] = tq * (1 if scale > 0 else -1)
        w.step(0.1, {})
        out.append(round(w.field_state().joints[name], 1))
    w.data.qfrc_applied[:] = 0
    w.step(1.0, {})
    sc = score_run(ENV, w)["missions"].get(mission)
    print(f"{name} torque {tq:+.3f} N m: readings {out}; 1 s after release {w.field_state().joints[name]:.1f}; {mission} score {sc}")
