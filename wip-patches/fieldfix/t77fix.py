"""Settle the M13 field untouched, then re-pose beam_7_7 and its leaves to where it settled."""
import re, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from robotbench.physics.field import FieldWorld
from robotbench.tdl.assemble import load
R = Path(r"D:\noscm\claude\lego-technik-render\examples")
F = R / "environments" / "bioglow-2026" / "models" / "m13.tdl.yaml"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", R / "environments" / "bioglow-2026", start=(250, 200, 45))
w.reset(0); w.step(2.0, {})
P = w.part_poses()
old = load(F)
F0 = old.instances["frame_7x11_1"].matrix
target = F0 @ np.linalg.inv(P["m13/frame_7x11_1"]) @ P["m13/beam_7_7"]
t = F.read_text(encoding="utf-8")
pat = re.compile(r"(- \{mount: beam_7_7\.hole\[7\], on: pin_1\.a, at: 0\.5, flip: \w+), angle: ([-\d.]+)\}")
mt = pat.search(t); a0 = float(mt.group(2))
best = None
for da in np.arange(-40, 40.01, 0.5):
    tt = t[:mt.start()] + f"{mt.group(1)}, angle: {(a0 + da) % 360:g}}}" + t[mt.end():]
    F.write_text(tt, encoding="utf-8")
    a = load(F)
    e = np.abs(a.instances["beam_7_7"].matrix - target).max()
    if best is None or e < best[0]: best = (e, da, tt)
    if e < 1.0: break
print("best", best[0], best[1])
t = best[2]; F.write_text(t, encoding="utf-8"); a = load(F)
D = a.instances["beam_7_7"].matrix @ np.linalg.inv(old.instances["beam_7_7"].matrix)
for lf in ["p32607_5", "p32607_6"]:
    L = D @ old.instances[lf].matrix
    pos = L[:3, 3] / 20; rot = Rotation.from_matrix(L[:3, :3]).as_euler("xyz", degrees=True)
    p2 = re.compile(r"\{place: " + lf + r", pose: \{pos: \[[^\]]*\], rot: \[[^\]]*\]\}\}")
    t = p2.sub("{place: %s, pose: {pos: [%s], rot: [%s]}}" % (lf, ", ".join(f"{v:.4g}" for v in pos), ", ".join(f"{v:.4g}" for v in rot)), t, count=1)
F.write_text(t, encoding="utf-8")
a = load(F)
for lf in ["p32607_5", "p32607_6"]:
    print(lf, np.abs(a.instances[lf].matrix - D @ old.instances[lf].matrix).max().round(2))
