"""Where a joint part's group ends up after idle and welded folding, and whether its host
body gets a MuJoCo joint.

Usage: foldcheck.py MODEL_TDL PART_ID [PART_ID ...]
"""
import sys

from robotbench.physics.world import _tree, fold_hosts, fold_welded
from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    h1 = fold_hosts(mech)
    h2 = fold_welded(mech, h1)
    bodies, _ = _tree(mech, h2)
    print(f"ground g{mech.ground}; idle groups {len(mech.idle)}")
    for pid in sys.argv[2:]:
        g = mech.group_of[(pid, "main")]
        h = h2[g]
        b = bodies.get(h) if isinstance(bodies, dict) else bodies[h]
        j = getattr(b, "joint", None)
        par = getattr(b, "parent", None)
        print(f"{pid}: group g{g} idle={g in mech.idle} -> after idle fold g{h1[g]} -> host g{h}; "
              f"host joint {j.kind if j else None} ({j.a[0] if j else ''} <-> {j.b[0] if j else ''}); "
              f"parent g{par}; ground host g{h2[mech.ground]}")


if __name__ == "__main__":
    main()
