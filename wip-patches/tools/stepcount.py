import sys, glob, os
import numpy as np
from technik.tdl.assemble import load
from technik.render.instructions import part_steps
for f in sorted(glob.glob(sys.argv[1])):
    a = load(f)
    s = part_steps(a)
    print(f"{os.path.basename(f):42s} steps {len(set(s.values())):3d}  parts {len(s)}")
r = load(sys.argv[2])
for i in r.placed():
    if i.part.name.startswith("wheel") or i.part.name == "ball-19":
        print(i.id, i.part.name, (i.matrix[:3, 3] / 20).round(2))
xs = np.array([i.matrix[:3, 3] for i in r.placed()]) / 20
print("robot part-origin bbox studs", xs.min(0).round(1), xs.max(0).round(1))
