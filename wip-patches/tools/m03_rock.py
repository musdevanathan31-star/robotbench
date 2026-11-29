import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
for tq in (0.05, 0.2, 1.0):
    w.reset(0)
    qadr, dadr, q0, scale, mid = w._mech.joints["m03.flag"]
    for k in range(10):
        w.data.qfrc_applied[:] = 0
        w.data.qfrc_applied[dadr] = tq
        w.step(0.1, {})
    st = w.field_state()
    b = st.bodies["m03.rock"]
    r = np.asarray(b.rotation) @ np.asarray(b.start_rotation).T
    ang = math.degrees(math.acos(max(-1, min(1, (np.trace(r) - 1) / 2))))
    print(f"torque {tq}: flag {st.joints['m03.flag']:.1f}, rock turned {ang:.1f} deg, rock moved {np.linalg.norm(np.subtract(b.position, b.start_position)):.1f} mm")
