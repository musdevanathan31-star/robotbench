import sys
from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
F = Path(sys.argv[1]); part = sys.argv[2]; kinds = sys.argv[3].split(",")
asm = load(F); m = analyze(asm)
g = m.group_of[(part, "main")]
used = set()
for c in asm.connections:
    used.add((c.male, c.male_conn)); used.add((c.female, c.female_conn))
for i, _ in m.bodies[g]:
    inst = asm.instances[i]
    for c in inst.part.connectors:
        if c.kind not in kinds or (i, c.name) in used: continue
        cen = inst.matrix[:3,:3] @ c.center + inst.matrix[:3,3]
        ax = inst.matrix[:3,:3] @ c.axis
        print(f"{i:28s} {c.name:12s} {c.kind:9s} {cen.round(1)} ax {ax.round(2)}")
