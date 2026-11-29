"""Push m03.flag and print how far chosen parts' bodies turn, and which MuJoCo body hosts each."""
import math
from pathlib import Path
import numpy as np
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m03")
parts = ["p64782_1", "p64782_2", "p73507_1", "p73507_2", "p3035_3", "p3035_1", "beam_5_1", "beam_bent_4x6_1", "beam_3x3_block_1", "p2391_1", "frame_7x11_1"]
w.reset(0)
start = {p: w.data.xmat[o.bodies.get(o.mech.group_of[(p, "main")], o.root)].reshape(3, 3).copy() for p in parts}
qadr, dadr, q0, scale, mid = w._mech.joints["m03.flag"]
for k in range(10):
    w.data.qfrc_applied[:] = 0
    w.data.qfrc_applied[dadr] = 1.0
    w.step(0.1, {})
for p in parts:
    g = o.mech.group_of[(p, "main")]
    b = o.bodies.get(g, o.root)
    r = w.data.xmat[b].reshape(3, 3) @ start[p].T
    ang = math.degrees(math.acos(max(-1, min(1, (np.trace(r) - 1) / 2))))
    print(f"{p:18s} g{g:<3d} body {w.model.body(b).name:10s} turned {ang:6.1f}")
print("flag", w.field_state().joints["m03.flag"])
