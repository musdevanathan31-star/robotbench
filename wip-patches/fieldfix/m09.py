import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
for k in range(8):
    w.step(0.5, {})
    st = w.field_state()
    out = score_run(ENV, w)
    m9 = next(m for m in out["list"] if m["id"] == "M09")
    s = st.bodies["tree.seed"]
    print(f"t {0.5*(k+1):.1f}: M09 {m9['points']} {[ (c['text'][:20], c['passed']) for c in m9['conditions']]} plat {st.joints['tree.platform']:.1f} cam {st.joints['tree.camera-trap']:.1f} seed moved {math.dist(s.position, s.start_position):.1f} touching {sorted(st.touching_any('tree.seed'))}")
