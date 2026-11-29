"""Draw mission model top views on the BIOGLOW mat with fll-sim's poses, in two axis conventions.

Usage: overlay.py OUT_DIR
Writes overlay_A.png (LDraw X east, Z north) and overlay_B.png (X west, Z south).
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from technik.export.ldraw import to_mpd
from technik.ldraw.colors import ColorTable
from technik.ldraw.model import load_text
from technik.tdl.assemble import load

REPO = Path(r"D:\noscm\claude\lego-technik-render")
LIB = REPO / "examples/library/github-martijas--fll-sim"
MAT = REPO / "examples/fll/bioglow/handouts/img/mat.jpg"
POSES = json.load(open(Path(sys.argv[0]).parent.parent / "fllsim/mission-models.json"))
SX, SY = 2020 / 2000, 1143 / 1140


def model_tris(tdl: Path):
    asm = load(tdl)
    m = load_text(to_mpd(asm), name=tdl.stem)
    cols = ColorTable(asm.catalog.library.ldconfig)
    out = []
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for inst in m.instances:
        mesh = m.mesh(inst.part)
        p = mesh.positions @ inst.matrix[:3, :3].T + inst.matrix[:3, 3]
        lo, hi = np.minimum(lo, p.min(0)), np.maximum(hi, p.max(0))
        for code, first, count, _ in mesh.groups:
            c = inst.color if code in (16, 24) else code
            col = cols.colors.get(c)
            rgb = tuple(int(v * 255) for v in col.rgb) if col else (128, 128, 128)
            tri = mesh.indices[first:first + count]
            out.append((p[tri], rgb))
    return out, lo, hi


def place(tris, lo, hi, pose, conv):
    cx, cy, h = pose["xMm"] * SX, pose["yMm"] * SY, np.radians(pose["headingDeg"])
    # fll-sim frame: x = -0.4 X, z = 0.4 Z, centered on the bbox.
    ox = -0.4 * (lo[0] + hi[0]) / 2
    oz = 0.4 * (lo[2] + hi[2]) / 2
    c, s = np.cos(h), np.sin(h)
    res = []
    for t, rgb in tris:
        x = -0.4 * t[..., 0] - ox
        z = 0.4 * t[..., 2] - oz
        if conv == "A":
            x = -x
        elif conv == "B":
            z = -z
        up = -0.4 * t[..., 1]
        mx = cx + c * x - s * z
        my = cy + s * x + c * z
        res.append((mx, my, up, rgb))
    return res


def main():
    out = Path(sys.argv[1])
    models = {k: v for k, v in POSES.items() if not k.startswith("_")}
    cache = {}
    for k in models:
        cache[k] = model_tris(LIB / f"apps-desktop-resources-missions-{k}.tdl.yaml")
        print("loaded", k, flush=True)
    for conv in ("fll", "A", "B"):
        img = Image.open(MAT).convert("RGB")
        dr = ImageDraw.Draw(img, "RGBA")
        for k, e in models.items():
            tris, lo, hi = cache[k]
            items = []
            for mx, my, up, rgb in place(tris, lo, hi, e["pose"], conv):
                for i in range(len(mx)):
                    items.append((up[i].max(), mx[i], my[i], rgb))
            items.sort(key=lambda r: r[0])
            for _, xs, ys, rgb in items:
                pts = [(float(x), float(1143 - y)) for x, y in zip(xs, ys)]
                dr.polygon(pts, fill=rgb + (170,))
        img.save(out / f"overlay_{conv}.png")
        print("wrote", conv, flush=True)


if __name__ == "__main__":
    main()
