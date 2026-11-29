"""How far each route's working point moves relative to its target when the mat goes from 2020 to 2000 mm.

Start: red side keeps x (measured from the west edge), blue side x - 20 (measured from the east edge).
Targets: x * 2000 / 2020 (read off the stretched image).
"""
import math
import sys
from pathlib import Path

from ruamel.yaml import YAML

H = Path(sys.argv[1])
data = YAML(typ="safe").load((H / "missions.yaml").read_text(encoding="utf-8"))
F = 116  # robot front, mm ahead of the wheel axle midpoint
K = 2000 / 2020


def poses(start, route):
    x, y, h = float(start["x"]), float(start["y"]), float(start["heading"])
    out = [(x, y, h, -1)]
    for i, st in enumerate(route):
        if "drive" in st:
            d = float(st["drive"]) * 10
            x += d * math.cos(math.radians(h))
            y += d * math.sin(math.radians(h))
        elif "turn" in st:
            h += float(st["turn"])
        out.append((x, y, h, i))
    return out


def front(p):
    x, y, h, _ = p
    return x + F * math.cos(math.radians(h)), y + F * math.sin(math.radians(h))


for key, m in data.items():
    if not key.startswith("m"):
        continue
    for ri, run in enumerate(m["runs"], 1):
        s = run["start"]
        new_s = dict(s, x=s["x"] if s["area"] == "red" else s["x"] - 20)
        old = poses(s, run["route"])
        new = poses(new_s, run["route"])
        for t in run["targets"]:
            tx_new = t["x"] * K
            j = min(range(len(old)), key=lambda k: math.dist(front(old[k]), (t["x"], t["y"])))
            fo, fn = front(old[j]), front(new[j])
            eo = (fo[0] - t["x"], fo[1] - t["y"])
            en = (fn[0] - tx_new, fn[1] - t["y"])
            err = (en[0] - eo[0], en[1] - eo[1])
            print(f"{key} run{ri} target ({t['x']},{t['y']}) move {old[j][3] + 1}: shift {err[0]:+.1f},{err[1]:+.1f} mm "
                  f"(|{math.hypot(*err):.1f}|) heading {old[j][2] % 360:.0f}")
