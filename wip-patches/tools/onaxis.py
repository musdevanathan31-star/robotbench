"""Holes of other parts that lie on a pin's or axle's line, and whether the file already joins them.

Usage: onaxis.py MODEL_TDL PART_ID
"""
import sys

import numpy as np

from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    inst = asm.instances[sys.argv[2]]
    males = [c for c in inst.part.connectors if c.gender in ("M", "male")]
    joined = {(c.female, c.female_conn) for c in asm.connections if c.male == inst.id}
    joined |= {(c.male, c.male_conn) for c in asm.connections if c.female == inst.id}
    for mc in males:
        f0 = inst.world(mc, 0.0)
        f1 = inst.world(mc, 1.0)
        p0 = f0[:3, 3]
        d = f0[:3, 2] if f1 is None or np.allclose(f1[:3, 3], p0) else (f1[:3, 3] - p0) / np.linalg.norm(f1[:3, 3] - p0)
        print(f"{inst.id}.{mc.name}: from {(p0 * 0.4).round(1)} along {d.round(2)}")
        for other in asm.placed():
            if other.id == inst.id:
                continue
            for cn in other.part.connectors:
                if "hole" not in cn.name:
                    continue
                w = other.world(cn)[:3, 3]
                v = w - p0
                t = v @ d
                if np.linalg.norm(v - t * d) < 3 and -25 < t < 70:
                    tag = "joined" if (other.id, cn.name) in joined else "NOT joined"
                    print(f"   {other.id:18s} {other.part.name:16s} {cn.name:9s} along {t / 20:.2f} studs  {tag}")


if __name__ == "__main__":
    main()
