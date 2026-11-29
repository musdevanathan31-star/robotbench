from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
asm = load(Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m08-09.tdl.yaml"))
seed = "angle_connector_1_1 axle_2_26 p59900_2 p78258_1 p4733_2 p68211_2 p68211_3 p68211_4 p68211_5".split()
def bb(i):
    inst = asm.instances[i]; body = inst.part.body("main"); mesh = asm.catalog.meshes.get(body.ldraw)
    mm = inst.matrix @ body.matrix; p = mesh.positions.astype(float) @ mm[:3,:3].T + mm[:3,3]
    return p.min(0), p.max(0)
lo = np.min([bb(i)[0] for i in seed], 0); hi = np.max([bb(i)[1] for i in seed], 0)
print("seed bbox", lo.round(0), hi.round(0))
out = []
for i, inst in asm.instances.items():
    if i in seed or inst.matrix is None or inst.hidden: continue
    a, b = bb(i)
    if a[0] < hi[0] and b[0] > lo[0] and a[2] < hi[2] and b[2] > lo[2]:
        out.append((round(a[1]), round(b[1]), i))
for o in sorted(out): print(o)
