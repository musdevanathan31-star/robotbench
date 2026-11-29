"""Set named field joints by hand, let the field settle, and print reading and score."""
import sys
from pathlib import Path
import mujoco
from robotbench.physics.field import FieldWorld
from robotbench.environment.scoring import score_run

R = Path(r"D:\noscm\claude\lego-technik-render\examples")
ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
for name, mission, angles in (("m03.flag", "M03", (0, 30, 60, 90, -30, -60, -90)),):
    for a in angles:
        w.reset(0)
        m, d = w.model, w.data
        qadr, dadr, q0, scale, mid = w._mech.joints[name]
        d.qpos[qadr] = q0 + a / scale
        d.qvel[dadr] = 0
        mujoco.mj_forward(m, d)
        w.step(1.0, {})
        r = w.field_state().joints[name]
        sc = score_run(ENV, w)["missions"].get(mission)
        print(f"{name} set {a:4d}: after 1 s reads {r:6.1f}, {mission} score {sc}")
