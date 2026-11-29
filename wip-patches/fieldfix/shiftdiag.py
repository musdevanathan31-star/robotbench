import re, sys
from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
S = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix")
orig = F.read_text(encoding="utf-8")
pat = re.compile(r"\{place: beam_1_1, pose: \{pos: \[([-\d.]+), ([-\d.]+), ([-\d.]+)\]")
mt = pat.search(orig); p0 = np.array([float(v) for v in mt.groups()])
d = float(sys.argv[1])
p = p0 + np.array([0.7071, 0, 0.7071]) * d / 20
t = orig[:mt.start()] + "{place: beam_1_1, pose: {pos: [%.4f, %.4f, %.4f]" % tuple(p) + orig[mt.end():]
tmp = S / "m0607_trial.tdl.yaml"; tmp.write_text(t, encoding="utf-8")
a = load(tmp)
for x in a.diagnostics:
    if x.severity == "error" and x.code != "E301": print(x.code, x.path, x.message[:200])
