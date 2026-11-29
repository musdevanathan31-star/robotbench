"""Draw fitted mission models (proper axes) over the wireframe and the mat art.

Usage: overlay2.py WIRE_PNG FIT_JSON OUT_DIR
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).parent))
from fit_wire import LIB, MAT_H, MAT_W, wire_field  # noqa: E402
from overlay import model_tris  # noqa: E402

MAT = Path(r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts\img\mat.jpg")


def main():
    png, fitp, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    fits = json.loads(fitp.read_text())
    _, (x0, y1, sx, sy) = wire_field(png)
    wire = Image.open(png).convert("RGB")
    wire = wire.crop((int(x0), int(y1 - MAT_H * sy), int(x0 + MAT_W * sx), int(y1))).resize((2000, 1143))
    art = Image.open(MAT).convert("RGB").resize((2000, 1143))
    layers = []
    for k, f in fits.items():
        tris, lo, hi = model_tris(LIB / f"apps-desktop-resources-missions-{k}.tdl.yaml")
        c, s = np.cos(np.radians(f["heading"])), np.sin(np.radians(f["heading"]))
        for t, rgb in tris:
            u, v, up = 0.4 * t[..., 0], 0.4 * t[..., 2], -0.4 * t[..., 1]
            mx = f["x"] + c * u - s * v
            my = f["y"] + s * u + c * v
            for i in range(len(mx)):
                layers.append((up[i].max(), mx[i], my[i], rgb))
        print("model", k, flush=True)
    layers.sort(key=lambda r: r[0])
    for name, bg, alpha in (("wire", wire, 110), ("art", art, 200)):
        img = bg.copy()
        dr = ImageDraw.Draw(img, "RGBA")
        for _, xs, ys, rgb in layers:
            dr.polygon([(float(x), float(1143 - y)) for x, y in zip(xs, ys)], fill=rgb + (alpha,))
        img.save(out / f"fit_{name}.png")


if __name__ == "__main__":
    main()
