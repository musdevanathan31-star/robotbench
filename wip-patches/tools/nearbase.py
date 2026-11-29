"""For each connector of the named parts, list connectors of parts in other groups that sit
within RADIUS LDU, with the angle between their axes and whether the file joins them.

Usage: nearbase.py MODEL_TDL RADIUS PART_ID [PART_ID ...]
"""
import sys

import numpy as np

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    rad = float(sys.argv[2])
    ids = sys.argv[3:]
    groups = {mech.group_of.get((i, "main")) for i in ids}
    big = max(range(len(mech.bodies)), key=lambda k: len(mech.bodies[k]))
    joined = set()
    for c in asm.connections:
        joined.add((c.male, c.female))
        joined.add((c.female, c.male))
    others = [o for o in asm.placed() if mech.group_of.get((o.id, "main")) not in groups]
    for pid in ids:
        inst = asm.instances[pid]
        for cn in inst.part.connectors:
            f = inst.world(cn)
            p, a = f[:3, 3], f[:3, 2]
            for o in others:
                for oc in o.part.connectors:
                    g = o.world(oc)
                    d = np.linalg.norm(g[:3, 3] - p)
                    if d < rad:
                        ang = np.degrees(np.arccos(min(1, abs(float(a @ g[:3, 2])))))
                        og = mech.group_of.get((o.id, "main"))
                        print(f"{pid}.{cn.name:10s} -> {o.id}.{oc.name:10s} ({o.part.name}) d {d:5.1f} ang {ang:4.0f}"
                              f" g{og}{' BASE' if og == big else ''}{' joined' if (pid, o.id) in joined else ''}")


if __name__ == "__main__":
    main()
