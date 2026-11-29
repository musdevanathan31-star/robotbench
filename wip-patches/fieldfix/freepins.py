import sys
from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
F = Path(sys.argv[1]); asm = load(F)
used = {}
for c in asm.connections:
    used.setdefault((c.male, c.male_conn), []).append(c.station)
targets = [np.array([float(v) for v in t.split(",")]) for t in sys.argv[2:]]
for i, inst in asm.instances.items():
    if inst.matrix is None: continue
    for c in inst.part.connectors:
        if c.kind not in ("pin", "axle"): continue
        if (i, c.name) in used: continue
        cen = inst.matrix[:3,:3] @ c.center + inst.matrix[:3,3]
        ax = inst.matrix[:3,:3] @ c.axis
        for t in targets:
            if np.linalg.norm(cen - t) < 60:
                print(f"{i:22s} {c.name:6s} {c.kind:5s} {cen.round(1)} ax {ax.round(2)} near {t} d {np.linalg.norm(cen-t):.0f}")
