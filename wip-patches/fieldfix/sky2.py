from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
qadr, dadr, q0, scale, _ = w._mech.joints["m15.skylight"]
m = w.model
jid = next(j for j in range(m.njnt) if m.jnt_qposadr[j] == qadr)
print("joint axis world", w.data.xaxis[jid].round(3), "scale", scale)
P0 = w.part_poses()
w.data.qpos[qadr] = q0 + 32 / scale; mujoco.mj_forward(m, w.data)
P1 = w.part_poses()
for p in ["m15/m15/p10202_1", "m15/m15/p2653_1", "m15/m15/p3008_4"]:
    print(p, (P1[p][:3, 3] - P0[p][:3, 3]).round(1))
# the m15 local z axis in world (LDraw world): from p2653_1 local frame
l = __import__("robotbench.tdl.assemble", fromlist=["load"]).load(Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m15.tdl.yaml"))
Rw = P0["m15/m15/p2653_1"][:3, :3] @ np.linalg.inv(l.instances["p2653_1"].matrix[:3, :3])
print("m15 -z in world LDraw", (Rw @ [0, 0, -1]).round(3), "tile moved dir", ((P1["m15/m15/p10202_1"][:3, 3] - P0["m15/m15/p10202_1"][:3, 3]) / 80).round(3))
