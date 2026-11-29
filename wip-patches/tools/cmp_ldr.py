"""Compare a TDL import's part placements with the LDraw file it came from.

Usage: cmp_ldr.py TDL LDR
Prints how many bodies sit within 1 LDU of a same-file part in the LDraw model.
"""
import sys
from pathlib import Path

import numpy as np

from technik.tdl.assemble import load


def ldr_parts(path: Path, base=np.eye(4), files=None, out=None):
    text = path.read_text(encoding="latin1")
    if files is None:
        files = {}
        cur = None
        for line in text.splitlines():
            t = line.split()
            if len(t) >= 3 and t[0] == "0" and t[1].upper() == "FILE":
                cur = " ".join(t[2:]).lower()
                files[cur] = []
            elif cur is not None:
                files[cur].append(line)
        lines = files[next(iter(files))] if files else text.splitlines()
    else:
        lines = text
    out = [] if out is None else out
    for line in lines:
        t = line.split()
        if len(t) < 15 or t[0] != "1":
            continue
        x, y, z = map(float, t[2:5])
        a = list(map(float, t[5:14]))
        m = np.eye(4)
        m[:3, :3] = np.array(a).reshape(3, 3)
        m[:3, 3] = [x, y, z]
        name = " ".join(t[14:]).lower().replace("\\", "/")
        w = base @ m
        if name in files:
            ldr_parts(path, w, files, out) if False else _sub(files, name, w, out)
        else:
            out.append((name.removesuffix(".dat"), w))
    return out


def _sub(files, name, base, out):
    for line in files[name]:
        t = line.split()
        if len(t) < 15 or t[0] != "1":
            continue
        m = np.eye(4)
        m[:3, :3] = np.array(list(map(float, t[5:14]))).reshape(3, 3)
        m[:3, 3] = list(map(float, t[2:5]))
        n = " ".join(t[14:]).lower().replace("\\", "/")
        w = base @ m
        if n in files:
            _sub(files, n, w, out)
        else:
            out.append((n.removesuffix(".dat"), w))


def main():
    tdl, ldr = Path(sys.argv[1]), Path(sys.argv[2])
    asm = load(tdl)
    ref = ldr_parts(ldr)
    pos = {}
    for n, m in ref:
        pos.setdefault(n, []).append(m[:3, 3])
    bodies = asm.placements()
    off = []
    for _, m, f in bodies:
        f = f.lower().removesuffix(".dat")
        cands = pos.get(f)
        if not cands:
            off.append((f, None))
            continue
        d = min(np.linalg.norm(c - m[:3, 3]) for c in cands)
        off.append((f, d))
    good = sum(1 for _, d in off if d is not None and d < 1)
    miss = [f for f, d in off if d is None]
    far = sorted([(d, f) for f, d in off if d is not None and d >= 1], reverse=True)
    lo = np.min([m[:3, 3] for _, m in ref], axis=0)
    hi = np.max([m[:3, 3] for _, m in ref], axis=0)
    print(f"{tdl.name}: {len(bodies)} bodies, {len(ref)} ldr parts, {good} match, {len(far)} off, "
          f"{len(miss)} unmatched; worst {[(round(d), f) for d, f in far[:3]]}; ldr bbox {lo.round()} {hi.round()}")


if __name__ == "__main__":
    main()
