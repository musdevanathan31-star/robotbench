"""TDL part ids of a mission model with the fll-sim LDraw comment above each part.

Usage: labels.py MODEL_ID [LDR_NAME]
Prints: line number in the .ldr, comment, TDL part id, position (mm: x, y = LDraw Z, z up).
"""
import sys
from pathlib import Path

import numpy as np

from technik.tdl.assemble import load

REPO = Path(r"D:\noscm\claude\lego-technik-render")
ENV = REPO / "examples/environments/bioglow-2026/models"
LDR = REPO / "refs/library/github-martijas--fll-sim/apps/desktop/resources/missions"


def main():
    mid = sys.argv[1]
    ldr = sys.argv[2] if len(sys.argv) > 2 else mid
    asm = load(ENV / f"{mid}.tdl.yaml")
    bodies = []
    for inst in asm.placed():
        for b in inst.part.bodies:
            m = inst.matrix @ b.matrix
            bodies.append((inst.id, b.ldraw.lower().removesuffix(".dat"), m[:3, 3]))
    used = set()
    floor = max(p[1] for _, _, p in bodies)
    comment = ""
    for n, line in enumerate((LDR / f"{ldr}.ldr").read_text(encoding="latin1").splitlines(), 1):
        t = line.split()
        if t[:2] == ["0", "//"]:
            comment = " ".join(t[2:])
            continue
        if len(t) < 15 or t[0] != "1":
            continue
        pos = np.array(list(map(float, t[2:5])))
        name = t[14].lower().removesuffix(".dat")
        best, bid = 1e9, None
        for k, (iid, f, p) in enumerate(bodies):
            if k in used or f != name:
                continue
            d = np.linalg.norm(p - pos)
            if d < best:
                best, bid = d, k
        tid = bodies[bid][0] if bid is not None and best < 2 else "?"
        if bid is not None and best < 2:
            used.add(bid)
        print(f"{n}	{comment}	{tid}	{pos[0]*0.4:.0f}	{pos[2]*0.4:.0f}	{(floor - pos[1])*0.4:.0f}")
        comment = ""


if __name__ == "__main__":
    main()
