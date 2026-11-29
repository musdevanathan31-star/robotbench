"""Attachment extents relative to the wheel-axle center (x=-4 studs), in mm: forward, lateral (+left), height above mat (mat y=+2.5 studs... uses -Y up)."""
import sys, glob, os
from technik.tdl.assemble import load
for f in sorted(glob.glob(sys.argv[1])):
    a = load(f)
    pts = [i.matrix[:3, 3] / 20 for i in a.placed() if not i.hidden]
    fx = [(p[0] + 4) * 8 for p in pts]; lz = [p[2] * 8 for p in pts]; up = [(2.5 - p[1]) * 8 for p in pts]
    k = max(range(len(pts)), key=lambda i: fx[i])
    print(f"{os.path.basename(f):40s} fwd {min(fx):6.0f}..{max(fx):5.0f}  lat {min(lz):6.0f}..{max(lz):5.0f}  height {min(up):5.0f}..{max(up):5.0f}  front-most at lat {lz[k]:5.0f} h {up[k]:4.0f}")
