"""Print the rigid group of each named part and whether that group is the largest one.

Usage: whichgroup.py MODEL_TDL PART_ID [PART_ID ...]
"""
import sys

from robotbench.solve.mechanism import analyze
from robotbench.tdl.assemble import load


def main():
    asm = load(sys.argv[1])
    mech = analyze(asm)
    big = max(range(len(mech.bodies)), key=lambda k: len(mech.bodies[k]))
    for pid in sys.argv[2:]:
        g = mech.group_of.get((pid, "main"))
        n = len(mech.bodies[g]) if g is not None else 0
        print(f"{pid:22s} g{g} ({n} parts){'  BASE' if g == big else ''}")


if __name__ == "__main__":
    main()
