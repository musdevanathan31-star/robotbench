"""Lift the platform cluster straight up (LDraw -Y) and count its vertices inside other parts' hulls."""
from pathlib import Path
import numpy as np
from scipy.spatial import Delaunay
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m08-09.tdl.yaml")
asm = load(F); m = analyze(asm)
G = m.ground
adj = {}
for j in m.joints:
    a, b = m.group_of[j.a], m.group_of[j.b]
    adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
comp = {G}; todo = [G]
while todo:
    g = todo.pop()
    for o in adj.get(g, []):
        if o not in comp: comp.add(o); todo.append(o)
plat = {i for g in comp for i, _ in m.bodies[g]}
def pts(i):
    inst = asm.instances[i]; body = inst.part.body("main"); mesh = asm.catalog.meshes.get(body.ldraw)
    if mesh is None or inst.matrix is None: return None
    mm = inst.matrix @ body.matrix
    return mesh.positions.astype(float) @ mm[:3,:3].T + mm[:3,3]
pp = np.vstack([p for p in (pts(i) for i in plat) if p is not None])
hulls = {}
for i in asm.instances:
    if i in plat or asm.instances[i].hidden: continue
    p = pts(i)
    if p is not None and len(p) > 4:
        try: hulls[i] = Delaunay(p)
        except Exception: pass
base = None
for lift in range(0, 400, 20):
    q = pp + [0, -lift, 0]
    hits = {i: int((h.find_simplex(q) >= 0).sum()) for i, h in hulls.items()}
    hits = {k: v for k, v in hits.items() if v > 3}
    if base is None: base = hits
    new = {k: v for k, v in hits.items() if k not in base or v > base[k] * 1.5 + 10}
    print(lift, "LDU", round(lift * 0.4, 1), "mm new:", dict(sorted(new.items(), key=lambda x: -x[1])[:5]))
print("at rest:", dict(sorted(base.items(), key=lambda x: -x[1])[:10]))
