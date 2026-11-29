"""Sweep the M12 cane reading and print its gap to the rest of the M12 model."""
import math
from pathlib import Path
import numpy as np
import mujoco
from scipy.spatial import cKDTree
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0)
w.field_state()
o = next(o for o in w._owners if o.name == "m12")
asm, mech = o.asm, o.mech
adr, scale = next((a, s) for n, a, s in w._adapter.joints if n == "m12.cane")
q0 = w.model.qpos0[adr]
cg = mech.group_of[("tree/angle_connector_1_1", "main")]
# groups that move with the cane: same MuJoCo body
cb = o.bodies[cg]
def pts(poses, ids):
    out = []
    for i in ids:
        inst = asm.instances[i]
        if inst.hidden: continue
        body = inst.part.body("main"); mesh = asm.catalog.meshes.get(body.ldraw)
        if mesh is None: continue
        m = poses[f"m12/{i}"] @ body.matrix
        out.append(mesh.positions.astype(float) @ m[:3, :3].T + m[:3, 3])
    return np.vstack(out)
cane_ids = [i for i in asm.instances if asm.instances[i].matrix is not None and (i, "main") in mech.group_of and o.bodies[mech.group_of[(i, "main")]] == cb]
print("cane parts:", cane_ids)
from scipy.spatial import Delaunay
for r in [-10,-8,-6,-4,-2,0,2,4,6,8,10,12]:
    w.data.qpos[adr] = q0 + r / scale
    mujoco.mj_forward(w.model, w.data)
    poses = w.part_poses()
    rest = [i for i in asm.instances if asm.instances[i].matrix is not None and i not in cane_ids and i not in ('tree/axle_2_3',) and (i, "main") in mech.group_of]
    pc = pts(poses, cane_ids)
    hub = poses['m12/tree/angle_connector_1_1'][:3,3]
    pc = pc[np.linalg.norm(pc-hub,axis=1) > 30]
    tree = cKDTree(pts(poses, rest))
    d, k = tree.query(pc)
    # nearest rest part
    allr = []
    for i in rest:
        try:
            dd, _ = cKDTree(pts(poses, [i])).query(pc)
            allr.append((dd.min(), i))
        except Exception:
            pass
    allr.sort()
    inside = {}
    for dd, i in allr[:8]:
        try:
            hull = Delaunay(pts(poses, [i]))
            n = int((hull.find_simplex(pc) >= 0).sum())
            if n: inside[i] = n
        except Exception:
            pass
    allp = pts(poses, [i for i in asm.instances if asm.instances[i].matrix is not None and (i,"main") in mech.group_of]); pcf = pts(poses, cane_ids)
    print(f"cane lowest y {pcf[:,1].max():.1f} model lowest y {allp[:,1].max():.1f}");print(f"reading {r:+4d}: min gap {d.min():.1f} LDU, inside {inside}")
