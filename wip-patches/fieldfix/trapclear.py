"""Shift the web trap assembly along its 15L (via beam_1_1's place) and measure its overlap with the web base's inner L-liftarms."""
import re, sys
from pathlib import Path
import numpy as np
from scipy.spatial import Delaunay
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
S = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix")
orig = F.read_text(encoding="utf-8")
pat = re.compile(r"\{place: beam_1_1, pose: \{pos: \[([-\d.]+), ([-\d.]+), ([-\d.]+)\]")
mt = pat.search(orig); p0 = np.array([float(v) for v in mt.groups()])
d_dir = np.array([0.7071, 0, 0.7071])  # away from the base, along the 15L
def pts(a, i):
    inst = a.instances[i]; body = inst.part.body("main"); mesh = a.catalog.meshes.get(body.ldraw); mm = inst.matrix @ body.matrix
    return mesh.positions.astype(float) @ mm[:3, :3].T + mm[:3, 3]
tmp = S / "m0607_trial.tdl.yaml"
for d in [float(v) for v in sys.argv[1:]]:
    p = p0 + d_dir * d / 20
    t = orig[:mt.start()] + "{place: beam_1_1, pose: {pos: [%.4f, %.4f, %.4f]" % tuple(p) + orig[mt.end():]
    tmp.write_text(t, encoding="utf-8")
    a = load(tmp)
    trap = ["beam_5_2", "beam_5_3", "beam_bent_3x7_1", "beam_bent_3x7_2"]
    res = []
    for L in ["p2477_1", "p2477_2", "p2477_3", "p2477_4", "beam_3_2", "beam_3_3", "p42195_1"]:
        h = Delaunay(pts(a, L))
        for tp in trap:
            n = int((h.find_simplex(pts(a, tp)) >= 0).sum())
            if n: res.append((tp, L, n))
    print(d, "LDU:", res, "errors", len([x for x in a.diagnostics if x.severity == "error"]))
