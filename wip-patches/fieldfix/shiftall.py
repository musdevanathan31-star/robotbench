"""Shift the M07 trap assembly's placed parts along the 15L by d LDU (writes to a file)."""
import re, sys
from pathlib import Path
import numpy as np
from scipy.spatial import Delaunay
from robotbench.tdl.assemble import load
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
S = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix")
PLACED = ["beam_1_1", "axle_pin_friction_4", "beam_1_2", "p76065_1", "p32474_1", "p32474_2", "beam_1_4"]
TRAP = ["beam_5_2", "beam_5_3", "beam_bent_3x7_1", "beam_bent_3x7_2", "pin_friction_2_11", "beam_1_4"]
BASE = ["p2477_1", "p2477_2", "p2477_3", "p2477_4", "beam_3_2", "beam_3_3", "p42195_1"]
orig = (S / "m0607.head.yaml").read_text(encoding="utf-8")
def shifted(d):
    t = orig
    for p in PLACED:
        pat = re.compile(r"\{place: " + p + r", pose: \{pos: \[([-\d.]+), ([-\d.]+), ([-\d.]+)\]")
        mt = pat.search(t); v = np.array([float(x) for x in mt.groups()]) + np.array([0.7071, 0, 0.7071]) * d / 20
        t = t[:mt.start()] + "{place: %s, pose: {pos: [%.4f, %.4f, %.4f]" % (p, *v) + t[mt.end():]
    return t
def pts(a, i):
    inst = a.instances[i]; body = inst.part.body("main"); mesh = a.catalog.meshes.get(body.ldraw); mm = inst.matrix @ body.matrix
    return mesh.positions.astype(float) @ mm[:3, :3].T + mm[:3, 3]
out = sys.argv[1]
for d in [float(v) for v in sys.argv[2:]]:
    t = shifted(d); tmp = S / "m0607_trial.tdl.yaml"; tmp.write_text(t, encoding="utf-8")
    a = load(tmp)
    errs = [x.code for x in a.diagnostics if x.severity == "error" and x.code != "E301"]
    hits = []
    for b in BASE:
        h = Delaunay(pts(a, b))
        for tp in TRAP:
            n = int((h.find_simplex(pts(a, tp)) >= 0).sum())
            if n: hits.append((tp, b, n))
    print(d, "errors", errs, "overlaps", hits)
    if out != "-": Path(out).write_text(t, encoding="utf-8")
