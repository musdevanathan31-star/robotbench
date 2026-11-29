from pathlib import Path
import mujoco
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.field_state()
qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
w.data.qvel[:] = 0; mujoco.mj_forward(w.model, w.data)
print("gravity force along slide (N, reading direction):", -w.data.qfrc_bias[dadr] * (1 if scale > 0 else -1))
