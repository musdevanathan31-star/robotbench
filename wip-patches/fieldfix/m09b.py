import math, sys
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
tq = float(sys.argv[1])
w.reset(0)
qadr, dadr, q0, scale, mid = w._mech.joints["tree.platform"]
def show(t):
    st = w.field_state(); out = score_run(ENV, w)
    m9 = next(m for m in out["list"] if m["id"] == "M09")
    s = st.bodies["tree.seed"]
    print(f"{t}: M09 {m9['points']} {[c['passed'] for c in m9['conditions']]} plat {st.joints['tree.platform']:.1f} cam {st.joints['tree.camera-trap']:.1f} seed moved {math.dist(s.position, s.start_position):.1f} touching {sorted(st.touching_any('tree.seed'))} events {[e['kind'] for e in w.events()]}")
for k in range(10):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = tq; w.step(0.1, {})
    if k % 3 == 0: show(f"push {k}")
w.data.qfrc_applied[:] = 0; w.step(1.0, {}); show("release")
