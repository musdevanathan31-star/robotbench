"""Set m07.mycelium by hand and print where the trap body's center of mass goes."""
from pathlib import Path

import mujoco
import numpy as np

from robotbench.physics.field import FieldWorld

R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
qadr, dadr, q0, scale, mid = w._mech.joints["m07.mycelium"]
m, d = w.model, w.data
jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
b = m.jnt_bodyid[j := jid]
print("scale", scale, "axis", m.jnt_axis[jid], "body", m.body(b).name, "subtree mass", m.body_subtreemass[b])
for a in ():
    d.qpos[qadr] = q0 + a / scale
    mujoco.mj_forward(m, d)
    c = d.subtree_com[b] * 1000
    print(f"reading {a:5d}: trap center x {c[0]:7.1f} y {c[1]:7.1f} z {c[2]:6.1f}  contacts {d.ncon}")

from robotbench.environment.scoring import score_run
for start in (0, 60, 90, 100, 120, -100):
    w.reset(0)
    m, d = w.model, w.data
    d.qpos[qadr] = q0 + start / scale
    d.qvel[dadr] = 0
    mujoco.mj_forward(m, d)
    r0 = w.field_state().joints["m07.mycelium"]
    w.step(0.1, {})
    r1 = w.field_state().joints["m07.mycelium"]
    w.step(1.9, {})
    r = w.field_state().joints["m07.mycelium"]
    print(f"  set {start}: right away {r0:.1f}, after 0.1 s {r1:.1f}, qpos {d.qpos[qadr]:.3f}")
    sc = score_run(R / "environments" / "bioglow-2026", w)["missions"]
    print(f"set {start}: after 2 s reads {r:.1f}; M07 score {sc.get('M07')}")
