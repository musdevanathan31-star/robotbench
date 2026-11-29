"""Parts joined (through any joints) to a part, and the closest connector pairs between that
set and the largest group.

Usage: component.py MODEL_TDL PART_ID [RADIUS]
"""
import sys
from collections import deque

import numpy as np

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    rad = float(sys.argv[3]) if len(sys.argv) > 3 else 30
    big = max(range(len(mech.bodies)), key=lambda k: len(mech.bodies[k]))
    adj = {}
    for j in mech.joints:
        ga, gb = mech.group_of.get((j.a[0], j.a[1])), mech.group_of.get((j.b[0], j.b[1]))
        if ga is None or gb is None or ga == gb:
            continue
        adj.setdefault(ga, set()).add(gb)
        adj.setdefault(gb, set()).add(ga)
    g0 = mech.group_of[(sys.argv[2], "main")]
    seen, q = {g0}, deque([g0])
    while q:
        k = q.popleft()
        for n in adj.get(k, ()):
            if n not in seen:
                seen.add(n)
                q.append(n)
    print(f"reaches base: {big in seen}; {len(seen)} groups")
    parts = [i for g in seen for i, _ in mech.bodies[g]]
    print(" ".join(sorted(parts)))
    base = [asm.instances[i] for i, _ in mech.bodies[big]]
    best = []
    for pid in parts:
        inst = asm.instances[pid]
        for cn in inst.part.connectors:
            p = inst.world(cn)[:3, 3]
            for o in base:
                for oc in o.part.connectors:
                    d = np.linalg.norm(o.world(oc)[:3, 3] - p)
                    if d < rad:
                        best.append((d, f"{pid}.{cn.name} -> {o.id}.{oc.name} ({o.part.name})"))
    for d, s in sorted(best)[:25]:
        print(f"  {d:5.1f}  {s}")


if __name__ == "__main__":
    main()
