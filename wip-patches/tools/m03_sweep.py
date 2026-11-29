"""Push m03.flag with a steady torque and print the flag reading against the platform's turn."""
import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m03")
w.reset(0)
bp = o.bodies[o.mech.group_of[("p64782_2", "main")]]
r0 = w.data.xmat[bp].reshape(3, 3).copy()
qadr, dadr, q0, scale, mid = w._mech.joints["m03.flag"]
for k in range(40):
    w.data.qfrc_applied[:] = 0
    w.data.qfrc_applied[dadr] = 0.3
    w.step(0.05, {})
    r = w.data.xmat[bp].reshape(3, 3) @ r0.T
    ang = math.degrees(math.acos(max(-1, min(1, (np.trace(r) - 1) / 2))))
    print(f"t {0.05 * (k + 1):.2f} s: flag {w.field_state().joints['m03.flag']:7.1f}  platform turned {ang:6.1f}")
