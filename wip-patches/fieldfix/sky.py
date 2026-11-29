from pathlib import Path
import numpy as np, mujoco
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0)
o = next(o for o in w._owners if o.name == "m15")
P0 = w.part_poses()
qadr, dadr, q0, scale, _ = w._mech.joints["m15.skylight"]
w.data.qpos[qadr] = q0 + 32 / scale; mujoco.mj_forward(w.model, w.data)
P1 = w.part_poses()
# tile pose relative to the building's front-wall brick, start vs pushed, in m15's own frame
def rel(P, p):
    return (np.linalg.inv(P["m15/m15/p3008_4"]) @ P[f"m15/m15/{p}"])[:3, 3]
print("tile vs front 1x8 brick, start", rel(P0, "p10202_1").round(1), "pushed 32", rel(P1, "p10202_1").round(1))
