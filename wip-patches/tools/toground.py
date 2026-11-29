"""Does a part's group reach mech.ground through joints? Prints the ground group's parts
(a few), the part's joint component (groups with sizes and sample parts), and the closest
connector pairs between that component and the ground group.

Usage: toground.py MODEL_TDL PART_ID [RADIUS]
"""
import sys
from collections import deque

import numpy as np

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    rad = float(sys.argv[3]) if len(sys.argv) > 3 else 25
    gr = mech.ground
    print(f"ground g{gr}: {len(mech.bodies[gr])} parts, e.g. {[i for i, _ in mech.bodies[gr]][:8]}")
    adj = {}
    for j in mech.joints:
        a, b = mech.group_of[j.a], mech.group_of[j.b]
        if a != b:
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
    g0 = mech.group_of[(sys.argv[2], "main")]
    seen, q = {g0}, deque([g0])
    while q:
        k = q.popleft()
        for n in adj.get(k, ()):
            if n not in seen:
                seen.add(n)
                q.append(n)
    print(f"reaches ground: {gr in seen}; component {len(seen)} groups")
    for g in sorted(seen, key=lambda g: -len(mech.bodies[g]))[:8]:
        print(f"  g{g}: {len(mech.bodies[g])} parts, e.g. {[i for i, _ in mech.bodies[g]][:6]}")
    if gr in seen:
        return
    comp = [i for g in seen for i, _ in mech.bodies[g]]
    base = [asm.instances[i] for i, _ in mech.bodies[gr]]
    best = []
    for pid in comp:
        inst = asm.instances[pid]
        for cn in inst.part.connectors:
            f = inst.world(cn)
            for o in base:
                for oc in o.part.connectors:
                    w = o.world(oc)
                    d = np.linalg.norm(w[:3, 3] - f[:3, 3])
                    if d < rad:
                        ang = np.degrees(np.arccos(min(1, abs(float(f[:3, 2] @ w[:3, 2])))))
                        best.append((d, f"{pid}.{cn.name} -> {o.id}.{oc.name} ({o.part.name}) ang {ang:.0f}"))
    for d, s in sorted(best)[:20]:
        print(f"  {d:5.1f}  {s}")


if __name__ == "__main__":
    main()
