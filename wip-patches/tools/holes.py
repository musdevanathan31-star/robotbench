"""List every hole of every part with world pos (studs) and axis; optional transform to robot axes.
usage: holes.py MODEL [rightside|rear] [filter-substring]"""
import sys
import numpy as np
from technik.tdl.assemble import load
a = load(sys.argv[1])
mode = sys.argv[2] if len(sys.argv) > 2 else ""
flt = sys.argv[3] if len(sys.argv) > 3 else ""
R = np.eye(3)
if mode == "leftside":
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
if mode == "rightside":
    R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
for i in a.placed():
    if flt and flt not in i.id:
        continue
    M = i.matrix
    for c in i.part.connectors:
        if "hole" not in c.kind and c.kind not in ("pin_hole", "axle_hole"):
            continue
        p = R @ ((M[:3, :3] @ c.center + M[:3, 3]) / 20)
        ax = R @ (M[:3, :3] @ c.axis)
        print(f"{i.id:20s} {c.name:12s} {c.kind:9s} pos {p.round(2)} axis {ax.round(2)}")
