import math, sys
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run, Scorer
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = Path(sys.argv[1])
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
fs = w._state_adapter() if hasattr(w, "_state_adapter") else None
st = w.field_state()
print({b: (round(math.dist(s.position, s.start_position),1)) for b, s in st.bodies.items() if b.startswith("m06") or b.startswith("m07")})
w.step(1.0, {})
st = w.field_state()
print({b: (round(math.dist(s.position, s.start_position),1)) for b, s in st.bodies.items() if b.startswith("m06") or b.startswith("m07")})
print({k: round(v,1) for k, v in st.joints.items()})
