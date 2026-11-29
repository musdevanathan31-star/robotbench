"""Print part positions (LDU), bbox of mesh, and connectors in model coords for given ids."""
import sys
import numpy as np
from pathlib import Path
from robotbench.tdl.assemble import load
asm = load(Path(sys.argv[1]))
ids = sys.argv[2:]
used = set()
for c in asm.connections:
    used.add((c.male, c.male_conn)); used.add((c.female, c.female_conn))
for i in ids:
    inst = asm.instances[i]
    M = inst.matrix
    body = inst.part.body("main")
    mesh = asm.catalog.meshes.get(body.ldraw)
    m = M @ body.matrix
    P = mesh.positions.astype(float) @ m[:3,:3].T + m[:3,3]
    print(f"{i} {inst.part.name} pos {M[:3,3].round(1)} bbox {P.min(0).round(0)} .. {P.max(0).round(0)}")
    if "-c" in sys.argv[0:1] or True:
        for c in inst.part.connectors:
            if c.kind in ("stud","antistud") and len(ids) > 3: continue
            cen = M[:3,:3] @ c.center + M[:3,3]
            ax = M[:3,:3] @ c.axis
            print(f"    {c.name:12s} {c.kind:9s} {cen.round(1)} ax {ax.round(2)} {'USED' if (i,c.name) in used else ''}")
