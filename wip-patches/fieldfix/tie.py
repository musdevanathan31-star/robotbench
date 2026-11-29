from pathlib import Path
import math
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
st = w.field_state(); b = st.bodies["m12.support-tie"]
print("untouched moved", round(math.dist(b.position, b.start_position), 1), "M12", score_run(ENV, w)["missions"]["M12"], sorted(st.touching_any("m12.support-tie")), b.position)
print("post", st.bodies["m12.post"].position)
w.reset(0)
px, py, pz = w.field_state().bodies["m12.post"].position
x, y, h = w.pose_of("m12.support-tie")
w.move_body("m12.support-tie", (px + (x - b.position[0]), py + (y - b.position[1]), h), start=False)
w.step(1.0, {})
st = w.field_state(); b = st.bodies["m12.support-tie"]
print("over post:", [round(v) for v in b.position], "M12", score_run(ENV, w)["missions"]["M12"])
