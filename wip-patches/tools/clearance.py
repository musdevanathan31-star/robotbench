"""For each run: is the start body inside the launch area, and how close does the robot body get to other models."""
import math, sys
from pathlib import Path
from ruamel.yaml import YAML
H = Path(sys.argv[1])
data = YAML(typ="safe").load((H / "missions.yaml").read_text(encoding="utf-8"))
only = sys.argv[2:]
F, B, S, R = 116, 92, 88, 480
MODELS = {  # name: (x, y, r) approximate footprints in mm
    "M01box": (1065, 215, 70), "M02": (690, 560, 40), "M03": (100, 690, 110), "M04": (180, 1030, 110),
    "M05": (430, 1060, 90), "M0809": (600, 1050, 110), "M10snail": (800, 1080, 60), "M10spider": (1106, 770, 45),
    "M11": (1414, 608, 60), "M06": (1560, 1060, 90), "M07": (1680, 1060, 80), "M12": (1944, 763, 70),
    "M12post": (1880, 790, 25), "mine": (1900, 1030, 90), "farm": (1010, 629, 90), "city": (1303, 90, 90),
}
OWN = {"m01": ["M01box"], "m02": ["M02"], "m03": ["M03"], "m04": ["M04"], "m05": ["M05"], "m06": ["M06", "M07"],
       "m07": ["M07", "M06"], "m08": ["M0809"], "m09": ["M0809"], "m11": ["M11"], "m12": ["M12", "M12post"],
       "m13": ["mine"], "m14": ["farm"], "m15": ["city"]}
def corners(x, y, h):
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return [(x + fx * c - lz * s, y + fx * s + lz * c) for fx, lz in ((F, S), (F, -S), (-B, -S), (-B, S))]
def dist_rect(px, py, x, y, h):
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    dx, dy = px - x, py - y
    u, v = dx * c + dy * s, -dx * s + dy * c
    qu = max(-B - u, 0, u - F); qv = max(-S - v, 0, v - S)
    return math.hypot(qu, qv)
for key, m in data.items():
    if only and key not in only: continue
    for ri, run in enumerate(m["runs"], 1):
        st = run["start"]; x, y, h = float(st["x"]), float(st["y"]), float(st["heading"])
        cx = 0 if st["area"] == "red" else 2020
        out = max(math.hypot(px - cx, py) for px, py in corners(x, y, h)) - R
        low = min(min(py, px, 2020 - px) for px, py in corners(x, y, h))
        poses = [(x, y, h)]
        for step in run["route"]:
            if "drive" in step:
                d = float(step["drive"]) * 10
                for k in range(1, 11):
                    poses.append((x + d * k / 10 * math.cos(math.radians(h)), y + d * k / 10 * math.sin(math.radians(h)), h))
                x += d * math.cos(math.radians(h)); y += d * math.sin(math.radians(h))
            elif "turn" in step:
                t = float(step["turn"])
                for k in range(1, 7):
                    poses.append((x, y, h + t * k / 6))
                h += t
        worst = []
        for name, (mx, my, mr) in MODELS.items():
            if name in OWN.get(key, []): continue
            dmin = min(dist_rect(mx, my, *p) for p in poses) - mr
            if dmin < 40: worst.append(f"{name} {dmin:.0f}")
        edge = min(min(min(py, px, 2020 - px, 1143 - py) for px, py in corners(*p)) for p in poses)
        print(f"{key} run {ri}: start {'OK ' if out <= 0 else f'OUT {out:.0f}mm'} wall {low:.0f}  | edge min {edge:.0f} | close: {', '.join(worst) or '-'} | end {x:.0f},{y:.0f},{h % 360:.0f}")
