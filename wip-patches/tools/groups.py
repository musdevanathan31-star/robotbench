"""List a model's rigid groups and joints from the mechanism solver.

Usage: groups.py MODEL_TDL [min_parts]
Group lines: index, part count, centre (mm: x = LDraw X, y = LDraw Z, z up from the lowest
point), size, colors, a few part ids. Joint lines: kind, the two groups, the part ids.
"""
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    path = Path(sys.argv[1])
    minp = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    asm = load(path)
    mech = analyze(asm)
    floor = max(i.matrix[1, 3] for i in asm.placed())
    print(f"{path.name}: {len(asm.placed())} parts, {len(mech.bodies)} groups, {len(mech.joints)} joints")
    for g, members in enumerate(mech.bodies):
        ids = [iid for iid, _ in members]
        if len(ids) < minp:
            continue
        P = np.array([asm.instances[i].matrix[:3, 3] for i in ids]) * 0.4
        c = P.mean(0)
        size = P.max(0) - P.min(0)
        cols = Counter(str(asm.instances[i].color) for i in ids).most_common(3)
        print(f"  g{g}: {len(ids)} parts  at x {c[0]:.0f} y {c[2]:.0f} z {(floor * 0.4 - c[1]):.0f}"
              f"  size {size[0]:.0f}x{size[2]:.0f}x{size[1]:.0f}  colors {cols}  e.g. {ids[:4]}")
    for j in mech.joints:
        if j.kind in ("motor",):
            continue
        ga = mech.group_of.get((j.a[0], j.a[1])) if isinstance(j.a, tuple) else None
        gb = mech.group_of.get((j.b[0], j.b[1])) if isinstance(j.b, tuple) else None
        print(f"  joint {j.kind}: g{ga} {j.a[0] if isinstance(j.a, tuple) else j.a} <-> g{gb} "
              f"{j.b[0] if isinstance(j.b, tuple) else j.b}")


if __name__ == "__main__":
    main()
