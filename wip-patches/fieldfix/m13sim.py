import math
from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "m13")
m = w.model
w.reset(0)
print("joints", w.field_state().joints.get("m13.platform"), w.field_state().joints.get("m13.young-trees"))
print("owner joints", o.names["joints"])
qadr, dadr, q0, scale, _ = w._mech.joints["m13.platform"]
jt = {}
for g, jn in o.names["joints"].items():
    j = m.joint(jn); jt[g] = (int(m.jnt_qposadr[j.id]), j.type, [i for i,_ in o.mech.bodies[g]][:1])
def tree_angles():
    return {v[2][0]: round(math.degrees(w.data.qpos[v[0]] - m.qpos0[v[0]]), 1) for g, v in jt.items() if v[1] == 3}
for up in [0, -5, -10, -16]:
    w.reset(0)
    w.data.qpos[qadr] = q0 + up / scale
    # hold the platform there with its range
    jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
    m.jnt_limited[jid] = 1; m.jnt_range[jid] = (min(w.data.qpos[qadr], w.data.qpos[qadr]+1e-6), max(w.data.qpos[qadr], w.data.qpos[qadr]+1e-6))
    mujoco.mj_forward(m, w.data)
    w.step(2.0, {})
    print("platform reading", round(w.field_state().joints["m13.platform"], 1), "trees", tree_angles())
w.reset(0)
b = o.bodies[o.mech.group_of[("p64782_1", "main")]]
z0 = w.data.xpos[b][2]
w.data.qpos[qadr] = q0 + 10 / scale; mujoco.mj_forward(m, w.data)
print("reading +10 moves insert z by mm:", round((w.data.xpos[b][2] - z0) * 1000, 2))
