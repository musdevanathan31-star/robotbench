"""Min distance between mesh vertex clouds of two part sets, shifting set A along +X by dx (LDU)."""
import sys
import numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
from robotbench.tdl.assemble import load
asm = load(Path(sys.argv[1]))
A = sys.argv[2].split(","); B = sys.argv[3].split(",")
def pts(ids):
    out=[]
    for i in ids:
        inst = asm.instances[i]; body = inst.part.body("main")
        mesh = asm.catalog.meshes.get(body.ldraw); m = inst.matrix @ body.matrix
        out.append(mesh.positions.astype(float) @ m[:3,:3].T + m[:3,3])
    return np.vstack(out)
pa, pb = pts(A), pts(B)
t = cKDTree(pb)
for dx in [float(v) for v in sys.argv[4:]]:
    d, k = t.query(pa + [dx,0,0])
    i = d.argmin()
    print(f"dx {dx:6.1f}: min dist {d.min():.1f} LDU at A {(pa[i]+[dx,0,0]).round(0)} B {pb[k[i]].round(0)}")
