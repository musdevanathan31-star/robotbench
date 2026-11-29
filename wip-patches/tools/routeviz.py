"""Draw every run of missions.yaml on the mat: body box at start and at each stop, path, targets."""
import math, sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from ruamel.yaml import YAML
H = Path(sys.argv[1])
data = YAML(typ="safe").load((H / "missions.yaml").read_text(encoding="utf-8"))
mat = Image.open(H / "img" / "mat.jpg").convert("RGB")
W, HH = mat.size
F, B, S = 116, 92, 88
REACH = {"m01": 240, "m02": 300, "m04": 340, "m05": 280, "m07": 290, "m08": 250, "m09": 190, "m12": 330,
         "m13": 160, "m14": 230, "m15": 300, "m03": 250, "m11": 90, "m06": -100}
def box(x, y, h):
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return [(x + fx * c - lz * s, HH - (y + fx * s + lz * c)) for fx, lz in ((F, S), (F, -S), (-B, -S), (-B, S))]
tiles = []
font = ImageFont.load_default(40)
for key, m in data.items():
    for ri, run in enumerate(m["runs"]):
        im = mat.copy(); d = ImageDraw.Draw(im)
        st = run["start"]; x, y, h = float(st["x"]), float(st["y"]), float(st["heading"])
        for t in run.get("targets", []):
            r = t.get("r", 60); d.ellipse([t["x"] - r, HH - t["y"] - r, t["x"] + r, HH - t["y"] + r], outline=(255, 200, 0), width=8)
        for cx, cy, rr, col in ((0, 0, 490, (255, 0, 0)), (W, 0, 490, (0, 0, 255))):
            d.arc([cx - rr, HH - rr, cx + rr, HH + rr], 0, 360, fill=col, width=4)
        d.polygon(box(x, y, h), outline=(0, 0, 0), width=6)
        pts = [(x, HH - y)]
        for step in run["route"]:
            if "drive" in step:
                dd = float(step["drive"]) * 10
                x += dd * math.cos(math.radians(h)); y += dd * math.sin(math.radians(h))
                pts.append((x, HH - y))
                d.polygon(box(x, y, h), outline=(120, 120, 120), width=3)
            elif "turn" in step:
                h += float(step["turn"])
                d.polygon(box(x, y, h), outline=(120, 120, 120), width=3)
            rch = REACH.get(key, 200)
            tx, ty = x + rch * math.cos(math.radians(h)), y + rch * math.sin(math.radians(h))
            d.ellipse([tx - 12, HH - ty - 12, tx + 12, HH - ty + 12], fill=(255, 0, 255))
        d.line(pts, fill=(220, 0, 0), width=8)
        d.text((20, 20), f"{key} run {ri + 1}", fill=(255, 255, 255), font=font, stroke_width=3, stroke_fill=(0, 0, 0))
        tiles.append(im.resize((W // 2, HH // 2)))
cols = 3
rows = (len(tiles) + cols - 1) // cols
g = Image.new("RGB", (cols * W // 2, rows * HH // 2), "white")
for i, t in enumerate(tiles):
    g.paste(t, ((i % cols) * W // 2, (i // cols) * HH // 2))
g.save(sys.argv[2])
print(len(tiles), "runs")
