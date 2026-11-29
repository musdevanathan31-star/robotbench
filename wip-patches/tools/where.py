"""Print each part's position in studs, or given connectors' world position and axis.
usage: where.py MODEL [part.connector ...]"""
import sys
import numpy as np
from technik.tdl.assemble import load

a = load(sys.argv[1])
for d in a.diagnostics:
    if d.severity == "error":
        print("ERR", d.code, d.message[:160])
refs = sys.argv[2:]
if not refs:
    for i in a.placed():
        if not i.auto:
            print(f"{i.id:22s} {i.part.name:22s} {(i.matrix[:3,3]/20).round(2)}")
for r in refs:
    pid, cname = r.split(".", 1)
    inst = a.instances[pid]
    c = inst.part.connector(cname)
    M = inst.matrix
    print(f"{r:28s} pos {((M[:3,:3]@c.center+M[:3,3])/20).round(2)} axis {(M[:3,:3]@c.axis).round(2)}")
