import json, re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from robotbench.tdl.assemble import load
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m13.tdl.yaml")
S = Path(r"C:\Users\SD4\AppData\Local\Temp\claude\065951f8ed6d1825\187cb650-dea0-4b26-9401-1819efa327f9\scratchpad\fieldfix")
data = json.load(open(S / "m13rest.json"))["-16.0"]
target = {k: np.array(v) for k, v in data["poses"].items()}
ang = {k: v + 1.0 for k, v in data["angles"].items()}
orig = F.read_text(encoding="utf-8")
old = load(F)
trees = {"beam_7_5": "pin_3_smooth_1.c", "beam_7_6": "pin_2.b", "beam_7_7": "pin_1.a", "beam_7_8": "pin_3_smooth_2.c"}
leaves = {"beam_7_5": ["p32607_1", "p32607_2"], "beam_7_6": ["p32607_3", "p32607_4"],
          "beam_7_7": ["p32607_5", "p32607_6"], "beam_7_8": ["p32607_7", "p32607_8"]}

def write(signs):
    t = orig.replace("{place: pin_friction_2_35, pose: {pos: [-1, -5, -3]", "{place: pin_friction_2_35, pose: {pos: [-1, -7, -3]", 1)
    for tree, pin in trees.items():
        pat = re.compile(r"(- \{mount: " + tree + r"\.hole\[7\], on: " + re.escape(pin) + r", at: 0\.5, flip: \w+)(, angle: ([-\d.]+))?\}")
        mt = pat.search(t); assert mt, tree
        a0 = float(mt.group(3)) if mt.group(3) else 0.0
        a1 = (a0 + signs[tree] * ang[tree]) % 360
        t = t[:mt.start()] + f"{mt.group(1)}, angle: {a1:g}}}" + t[mt.end():]
    return t

def err(asm, tree):
    return np.abs(asm.instances[tree].matrix - target[tree]).max()

signs = {t: 1 for t in trees}
F.write_text(write(signs), encoding="utf-8"); a = load(F)
print("insert err", np.abs(a.instances["p64782_1"].matrix - target["p64782_1"]).max())
for tree in trees:
    if err(a, tree) > 40: signs[tree] = -1
F.write_text(write(signs), encoding="utf-8"); a = load(F)
for tree in trees: print(tree, signs[tree], "err", round(err(a, tree), 2))
# leaves follow their tree
t = F.read_text(encoding="utf-8")
for tree, ls in leaves.items():
    D = a.instances[tree].matrix @ np.linalg.inv(old.instances[tree].matrix)
    for lf in ls:
        L = D @ old.instances[lf].matrix
        pos = L[:3, 3] / 20
        rot = Rotation.from_matrix(L[:3, :3]).as_euler("xyz", degrees=True)
        pat = re.compile(r"\{place: " + lf + r", pose: \{pos: \[[^\]]*\], rot: \[[^\]]*\]\}\}")
        assert pat.search(t), lf
        t = pat.sub("{place: %s, pose: {pos: [%s], rot: [%s]}}" % (lf, ", ".join(f"{v:.4g}" for v in pos), ", ".join(f"{v:.4g}" for v in rot)), t, count=1)
F.write_text(t, encoding="utf-8")
a = load(F)
for tree, ls in leaves.items():
    D = a.instances[tree].matrix @ np.linalg.inv(old.instances[tree].matrix)
    for lf in ls:
        print(lf, "err", round(np.abs(a.instances[lf].matrix - D @ old.instances[lf].matrix).max(), 2))
