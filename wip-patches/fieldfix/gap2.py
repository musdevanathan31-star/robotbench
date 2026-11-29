"""Min distance from ant parts (shifted by dx along X) to every part outside a set."""
import sys
import numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
from robotbench.tdl.assemble import load
asm = load(Path(sys.argv[1]))
A = sys.argv[2].split(","); EX = set(sys.argv[3].split(","))
def pts(i):
    inst = asm.instances[i]; body = inst.part.body("main")
    mesh = asm.catalog.meshes.get(body.ldraw); m = inst.matrix @ body.matrix
    return mesh.positions.astype(float) @ m[:3,:3].T + m[:3,3]
pa = np.vstack([pts(i) for i in A])
others = [i for i, x in asm.instances.items() if i not in EX and i not in A and x.matrix is not None]
for dx in [float(v) for v in sys.argv[4:]]:
    best = []
    for o in others:
        pb = pts(o)
        d, k = cKDTree(pb).query(pa + [dx,0,0])
        best.append((d.min(), o))
    best.sort()
    print(dx, [(round(a,1), b) for a, b in best[:5]])
