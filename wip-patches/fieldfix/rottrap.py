"""Rotate the M07 trap-side placed parts about the tan pin's axis; report E401/E301 vs HEAD and base overlaps."""
import re, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from robotbench.tdl.assemble import load
S = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix")
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
TRAPSIDE = ["beam_1_1", "axle_pin_friction_4", "beam_1_2", "p76065_1"]
orig = (S / "m0607.head.yaml").read_text(encoding="utf-8")
a0 = load(S / "m0607.head.yaml")
pin = a0.instances["pin_3_smooth_1"]
c = pin.part.connectors[0]
center = pin.matrix[:3, 3]
axis = pin.matrix[:3, :3] @ np.array([1.0, 0, 0]); axis /= np.linalg.norm(axis)
def herr(a):
    return sorted({(x.code, x.message.split(" overlap")[0]) for x in a.diagnostics if x.severity == "error"})
base_err = set(herr(a0))
def rotated(th):
    R = Rotation.from_rotvec(axis * np.radians(th)).as_matrix()
    t = orig
    for p in TRAPSIDE:
        M = a0.instances[p].matrix.copy()
        M2 = np.eye(4); M2[:3, :3] = R @ M[:3, :3]; M2[:3, 3] = R @ (M[:3, 3] - center) + center
        pos = M2[:3, 3] / 20; rot = Rotation.from_matrix(M2[:3, :3]).as_euler("xyz", degrees=True)
        pat = re.compile(r"\{place: " + p + r", pose: \{pos: \[[^\]]*\], rot: \[[^\]]*\]\}\}")
        t = pat.sub("{place: %s, pose: {pos: [%s], rot: [%s]}}" % (p, ", ".join(f"{v:.4f}" for v in pos), ", ".join(f"{v:.4f}" for v in rot)), t, count=1)
    return t
out = sys.argv[1]
for th in [float(v) for v in sys.argv[2:]]:
    t = rotated(th); tmp = S / "m0607_trial.tdl.yaml"; tmp.write_text(t, encoding="utf-8")
    a = load(tmp)
    e = set(herr(a))
    new = sorted(e - base_err); gone = len(base_err - e)
    tb = [m for m in e if m[0]=="E301" and any(k in m[1] for k in ("beam_5_2","beam_5_3","beam_bent_3x7")) ]
    print(th, "new", len(new), "removed", gone, "trap overlaps", len(tb), [x[1][-60:] for x in tb][:5])
    if out != "-": Path(out).write_text(t, encoding="utf-8")
print("pin axis", axis.round(3), "center", center.round(1))
