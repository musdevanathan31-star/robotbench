"""Draw robot body outlines along chosen handout runs over the field top view.

Usage: route_viz2.py OUT_PNG key:run [key:run ...]  (field-top.png must exist; crop box from env CROP=x0,y0,x1,y1 mat mm)
"""
import math
import os
import sys
from pathlib import Path

from PIL import Image, ImageDraw
from ruamel.yaml import YAML

sys.path.insert(0, str(Path(__file__).parent))
from route_clear import B, F, S, sweep  # noqa: E402

REPO = Path(r"D:\noscm\claude\lego-technik-render")
TOP = REPO / "examples/fll/bioglow/field/field-top.png"
OX, OY, HH = 38 + 181, 38, 1219
COLS = [(255, 0, 0), (0, 0, 255), (255, 0, 255), (0, 150, 0), (255, 140, 0)]


def px(x, y):
    return OX + x, HH - OY - y


def main():
    out = Path(sys.argv[1])
    data = YAML(typ="safe").load((REPO / "examples/fll/bioglow/handouts/missions.yaml").read_text(encoding="utf-8"))
    img = Image.open(TOP).convert("RGB")
    dr = ImageDraw.Draw(img, "RGBA")
    for n, spec in enumerate(sys.argv[2:]):
        key, run = spec.split(":")
        r = data[key]["runs"][int(run) - 1]
        col = COLS[n % len(COLS)]
        last = None
        for x, y, h, i in sweep(r):
            if last is not None and math.dist((x, y), last[:2]) < 30 and abs(h - last[2]) < 15:
                continue
            last = (x, y, h)
            c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
            pts = [px(x + u * c - v * s, y + u * s + v * c) for u, v in ((F, S), (F, -S), (-B, -S), (-B, S))]
            dr.polygon(pts, outline=col + (200,))
        for t in r["targets"]:
            cx, cy = px(t["x"], t["y"])
            dr.ellipse((cx - t["r"], cy - t["r"], cx + t["r"], cy + t["r"]), outline=(255, 255, 0, 255), width=3)
    if "CROP" in os.environ:
        x0, y0, x1, y1 = map(float, os.environ["CROP"].split(","))
        a, b = px(x0, y1)
        c, d = px(x1, y0)
        img = img.crop((int(a), int(b), int(c), int(d)))
    img.save(out)


if __name__ == "__main__":
    main()
