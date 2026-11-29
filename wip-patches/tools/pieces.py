"""Physical pieces of a model: parts joined by any TDL connection, or touching within 2 mm.

Usage: pieces.py MODEL_TDL [--touch]
Prints each piece: part count, centre and size in mm (x = LDraw X, y = LDraw Z, z up from the
lowest point), colors, part kinds and up to 6 ids, plus the revolute joints between rigid
groups with the pieces on each side.
"""
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from technik.ldraw.colors import ColorTable
from technik.solve.mechanism import analyze
from technik.tdl.assemble import load


def main():
    path = Path(sys.argv[1])
    asm = load(path)
    cols = ColorTable(asm.catalog.library.ldconfig)
    placed = [i for i in asm.placed()]
    ids = [i.id for i in placed]
    idx = {k: n for n, k in enumerate(ids)}
    parent = list(range(len(ids)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        parent[find(a)] = find(b)

    for c in asm.connections:
        if c.male in idx and c.female in idx:
            union(idx[c.male], idx[c.female])
    mech = analyze(asm)
    for members in mech.bodies:
        ms = [idx[i] for i, _ in members if i in idx]
        for a in ms[1:]:
            union(ms[0], a)
    floor = max(i.matrix[1, 3] for i in placed) * 0.4
    comps = {}
    for n in range(len(ids)):
        comps.setdefault(find(n), []).append(n)
    print(f"{path.name}: {len(ids)} parts, {len(comps)} pieces")
    order = sorted(comps.values(), key=len, reverse=True)
    piece_of = {}
    for k, ms in enumerate(order):
        for n in ms:
            piece_of[ids[n]] = k
        P = np.array([placed[n].matrix[:3, 3] for n in ms]) * 0.4
        c, s = P.mean(0), P.max(0) - P.min(0)
        cn = Counter(cols.colors[placed[n].color].name if placed[n].color in cols.colors else str(placed[n].color)
                     for n in ms).most_common(3)
        kinds = Counter(placed[n].part.name for n in ms).most_common(4)
        print(f" P{k}: {len(ms)} parts at x {c[0]:.0f} y {c[2]:.0f} z {floor - c[1]:.0f} size {s[0]:.0f}x{s[2]:.0f}x{s[1]:.0f}"
              f" | {cn} | {kinds} | {[ids[n] for n in ms[:6]]}")
    for j in mech.joints:
        if j.kind != "revolute" and j.kind != "prismatic":
            continue
        a, b = j.a[0], j.b[0]
        ga, gb = mech.group_of.get((a, j.a[1])), mech.group_of.get((b, j.b[1]))
        print(f" joint {j.kind}: {a} (P{piece_of.get(a)}, g{ga}, {len(mech.bodies[ga]) if ga is not None else '?'} parts) <-> "
              f"{b} (P{piece_of.get(b)}, g{gb}, {len(mech.bodies[gb]) if gb is not None else '?'} parts)")


if __name__ == "__main__":
    main()
