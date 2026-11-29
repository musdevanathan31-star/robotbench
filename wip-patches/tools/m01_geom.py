"""M01: the bar's extent on the robot (u forward, v left, from the axle midpoint), and the
scan marker's box on the mat."""
import sys, tempfile
from pathlib import Path
import numpy as np
import mujoco
from ruamel.yaml import YAML
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
import check_routes as cr

data = YAML(typ="safe").load((cr.HERE / "missions.yaml").read_text(encoding="utf-8"))
m = data["m01"]; run = m["runs"][0]
sub = {"attachments": [dict(file=f, **m["attachments"][f]) for f in run["uses"]], "pins_pushed_in": False}
with tempfile.TemporaryDirectory() as td:
    clouds, _ = cr.robot_clouds(sub, Path(td), [0.0])
q = clouds[min(clouds)]
print(f"robot u {q[:,0].min():.0f}..{q[:,0].max():.0f}  v {q[:,1].min():.0f}..{q[:,1].max():.0f}")
for lo in (q[:,0].max()-30, 100, 60):
    s = q[q[:,0] > lo]
    print(f"  points ahead of u {lo:.0f}: v {s[:,1].min():.0f}..{s[:,1].max():.0f}, z {s[:,2].min():.0f}..{s[:,2].max():.0f}")
s = q[q[:,1] < q[:,1].min()+12]
print(f"  outermost right 12 mm: u {s[:,0].min():.0f}..{s[:,0].max():.0f}, z {s[:,2].min():.0f}..{s[:,2].max():.0f}")

from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
st = w.field_state()
for name in st.bodies:
    if name.startswith("m01"):
        print(name, [round(v) for v in st.bodies[name].position])
mm, d = w.model, w.data
for bname in [mm.body(b).name for b in range(mm.nbody)]:
    pass
target = np.array(st.bodies["m01.scan-marker"].position) / 1000
b = int(np.argmin(np.linalg.norm(d.xpos - target, axis=1)))
print("body", mm.body(b).name)
for g in range(mm.ngeom):
    if mm.geom_bodyid[g] != b:
        continue
    if mm.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        mid = mm.geom_dataid[g]
        v0, nv = mm.mesh_vertadr[mid], mm.mesh_vertnum[mid]
        V = mm.mesh_vert[v0:v0+nv] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
    else:
        V = d.geom_xpos[g][None, :]
    V = V * 1000
    print(f"  geom {g} type {mm.geom_type[g]}: x {V[:,0].min():.0f}..{V[:,0].max():.0f} y {V[:,1].min():.0f}..{V[:,1].max():.0f} z {V[:,2].min():.0f}..{V[:,2].max():.0f}")
