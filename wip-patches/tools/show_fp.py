"""Draw one model's floor outline at given poses over the wireframe.

Usage: show_fp.py WIRE_PNG OUT_PNG MODEL x,y,h [x,y,h ...]   (crop around the first pose)
"""
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).parent))
from fit_wire import LIB, MAT_H, MAT_W, footprint, wire_field  # noqa: E402


def main():
    png, out, k = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    poses = [tuple(map(float, p.split(","))) for p in sys.argv[4:]]
    key = "FIT_SRC_" + k.replace("-", "_")
    src = Path(os.environ[key]) if key in os.environ else LIB / f"apps-desktop-resources-missions-{k}.tdl.yaml"
    pts, _ = footprint(src)
    _, (x0, y1, sx, sy) = wire_field(png)
    img = Image.open(png).convert("RGB")
    dr = ImageDraw.Draw(img)
    cols = [(255, 0, 0), (0, 160, 0), (0, 0, 255), (255, 0, 255)]
    allx, ally = [], []
    for (x, y, h), col in zip(poses, cols):
        c, s = np.cos(np.radians(h)), np.sin(np.radians(h))
        mx = x + c * pts[:, 0] - s * pts[:, 1]
        my = y + s * pts[:, 0] + c * pts[:, 1]
        px, py = x0 + mx * sx, y1 - my * sy
        allx += list(px)
        ally += list(py)
        for a, b in zip(px, py):
            dr.ellipse((a - 3, b - 3, a + 3, b + 3), fill=col)
        ox, oy = x0 + x * sx, y1 - y * sy
        dr.line((ox - 15, oy, ox + 15, oy), fill=col, width=3)
        dr.line((ox, oy - 15, ox, oy + 15), fill=col, width=3)
    m = 120
    box = (int(min(allx)) - m, int(min(ally)) - m, int(max(allx)) + m, int(max(ally)) + m)
    crop = img.crop(box)
    crop.thumbnail((900, 900))
    crop.save(out)


if __name__ == "__main__":
    main()
