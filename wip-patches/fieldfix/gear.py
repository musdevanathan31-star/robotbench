import math
from pathlib import Path
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
st = w.field_state()
for b in ["tree.platform-gear", "tree.seed"]:
    s = st.bodies[b]; print("untouched", b, round(math.dist(s.position, s.start_position), 2), sorted(st.touching_any(b)))
print("M09", score_run(ENV, w)["missions"]["M09"], "M08", score_run(ENV, w)["missions"]["M08"])
w.reset(0)
qadr, dadr, q0, scale, _ = w._mech.joints["tree.platform"]
for k in range(30):
    w.data.qfrc_applied[:] = 0; w.data.qfrc_applied[dadr] = 3.0 * (1 if scale > 0 else -1); w.step(0.1, {})
st = w.field_state()
P = w.part_poses()
print("platform", round(st.joints["tree.platform"], 1), "gear moved", round(math.dist(st.bodies["tree.platform-gear"].position, st.bodies["tree.platform-gear"].start_position), 1), "seed touching", sorted(st.touching_any("tree.seed")), "M09", score_run(ENV, w)["missions"]["M09"])
