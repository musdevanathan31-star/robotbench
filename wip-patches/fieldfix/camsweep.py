"""Sweep tree.camera-trap and count lever vertices inside other tree parts' hulls."""
from pathlib import Path
import numpy as np, mujoco
from scipy.spatial import Delaunay, cKDTree
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0); w.field_state()
o = next(o for o in w._owners if o.name == "tree")
asm, mech = o.asm, o.mech
qadr, dadr, q0, scale, _ = w._mech.joints["tree.camera-trap"]
cb = o.bodies[mech.group_of[("p2477_1", "main")]]
ids = [i for i in asm.instances if asm.instances[i].matrix is not None and (i, "main") in mech.group_of]
lever = [i for i in ids if o.bodies[mech.group_of[(i, "main")]] == cb]
print("lever parts", lever)
def pts(P, i):
    inst = asm.instances[i]; body = inst.part.body("main"); mesh = asm.catalog.meshes.get(body.ldraw)
    if mesh is None: return None
    mm = P[f"tree/{i}"] @ body.matrix
    return mesh.positions.astype(float) @ mm[:3,:3].T + mm[:3,3]
mujoco.mj_forward(w.model, w.data)
P = w.part_poses()
pivot = None
others = {i: pts(P, i) for i in ids if i not in lever}
hulls = {}
for i, p in others.items():
    if p is not None and len(p) > 4:
        try: hulls[i] = Delaunay(p)
        except Exception: pass
for a in [50, 54, 56, 58, 60, 62, 64, 66, 70]:
    w.data.qpos[qadr] = q0 + a / scale; mujoco.mj_forward(w.model, w.data)
    P = w.part_poses()
    lp = np.vstack([p for p in (pts(P, i) for i in lever) if p is not None])
    hits = {}
    for i, h in hulls.items():
        n = int((h.find_simplex(lp) >= 0).sum())
        if n > 3: hits[i] = n
    print(a, hits)
