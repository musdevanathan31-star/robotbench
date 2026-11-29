"""Why a named joint part doesn't read as a hinge: its group, the group's joints and where they lead.

Usage: jointdiag.py MODEL_TDL PART_ID
"""
import sys
from collections import deque

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    pid = sys.argv[2]
    g = mech.group_of[(pid, "main")]
    big = max(range(len(mech.bodies)), key=lambda k: len(mech.bodies[k]))
    print(f"{pid}: group {g}, {len(mech.bodies[g])} parts: {[i for i, _ in mech.bodies[g]][:12]}")
    print(f"largest group {big}, {len(mech.bodies[big])} parts")
    adj = {}
    for j in mech.joints:
        ga, gb = mech.group_of.get((j.a[0], j.a[1])), mech.group_of.get((j.b[0], j.b[1]))
        if ga is None or gb is None or ga == gb:
            continue
        adj.setdefault(ga, []).append((gb, j))
        adj.setdefault(gb, []).append((ga, j))
    for other, j in adj.get(g, []):
        # does the other group reach the largest group without passing through g?
        seen, q, reach = {g, other}, deque([other]), False
        while q:
            k = q.popleft()
            if k == big:
                reach = True
                break
            for n, _ in adj.get(k, []):
                if n not in seen:
                    seen.add(n)
                    q.append(n)
        print(f"  {j.kind}: {j.a[0]} <-> {j.b[0]}  other group {other} ({len(mech.bodies[other])} parts)"
              f"{'  reaches the base' if reach else ''}")


if __name__ == "__main__":
    main()
