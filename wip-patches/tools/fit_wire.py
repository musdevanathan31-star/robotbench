"""Fit each mission model's floor footprint to FIRST's BIOGLOW wireframe (page 2 of the wireframe PDF).

Proper axes: at heading 0 a model's LDraw +X points east, +Z points north and -Y points up.
Heading turns counterclockwise seen from above. Pose = mat position (mm, from the mat's south-west
corner) of the model's LDraw origin.

Usage: fit_wire.py WIRE_PNG OUT_JSON [model ...]
"""
import json
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

from technik.export.ldraw import to_mpd
from technik.ldraw.model import load_text
from technik.tdl.assemble import load

REPO = Path(r"D:\noscm\claude\lego-technik-render")
LIB = REPO / "examples/library/github-martijas--fll-sim"
HERE = Path(__file__).resolve().parent
FLL = json.load(open(HERE.parent / "fllsim/mission-models.json"))
MAT_W, MAT_H = 2000.0, 1143.0
LDU = 0.4  # mm


def wire_field(png: Path):
    a = np.asarray(Image.open(png).convert("RGB")).astype(int)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    h, w = r.shape
    red = (r > 180) & (g < 90) & (b < 90)
    blue = (b > 150) & (r < 90)
    band = slice(int(h * 0.3), int(h * 0.5))
    rc = red[band].sum(0)
    bc = blue[band].sum(0)
    xr = np.where(rc > rc.max() * 0.5)[0]
    xb = np.where(bc > bc.max() * 0.5)[0]
    x0, x1 = xr.mean(), xb.mean()
    dark = (r + g + b) < 450
    xm = int((x0 + x1) / 2)
    rows = dark[:, xm - 300:xm + 300].mean(1) > 0.6
    idx = np.where(rows)[0]
    top = idx[idx < h / 2]
    bot = idx[idx > h / 2]
    y0, y1 = top.mean(), bot.mean()  # y0 north edge, y1 south edge
    sx = (x1 - x0) / MAT_W
    sy = (y1 - y0) / MAT_H
    # Thin dark lines only: drop the thick black path lines.
    thick = ndimage.binary_opening((r + g + b) < 150, structure=np.ones((9, 9)))
    thick = ndimage.binary_dilation(thick, iterations=6)
    lines = dark & ~thick
    # Mat coordinates of every pixel.
    X = (np.arange(w) - x0) / sx
    Y = (y1 - np.arange(h)) / sy
    XX, YY = np.meshgrid(X, Y)
    keep = (XX > 8) & (XX < MAT_W - 8) & (YY > 8) & (YY < MAT_H - 8)
    keep &= np.hypot(XX, YY) > 500
    keep &= np.hypot(XX - MAT_W, YY) > 500
    lines &= keep
    dist = ndimage.distance_transform_edt(~lines) / ((sx + sy) / 2)  # mm
    return dist, (x0, y1, sx, sy)


def footprint(tdl: Path):
    """Outline points (mm, model frame u east / v north at heading 0) of the parts on the floor."""
    asm = load(tdl)
    m = load_text(to_mpd(asm), name=tdl.stem)
    tris_all = []
    for inst in m.instances:
        mesh = m.mesh(inst.part)
        p = mesh.positions @ inst.matrix[:3, :3].T + inst.matrix[:3, 3]
        tris_all.append(p[mesh.indices])
    tris = np.concatenate(tris_all)
    floor = tris[..., 1].max()
    low = tris[(tris[..., 1] > floor - 30).all(1)]  # triangles in the bottom 12 mm
    u = LDU * low[..., 0]
    v = LDU * low[..., 2]
    lo = np.array([u.min(), v.min()]) - 4
    hi = np.array([u.max(), v.max()]) + 4
    cell = 1.0
    W, H = (np.ceil((hi - lo) / cell)).astype(int) + 1
    canvas = Image.new("L", (W, H), 0)
    dr = ImageDraw.Draw(canvas)
    for tu, tv in zip(u, v):
        dr.polygon([((a - lo[0]) / cell, (b - lo[1]) / cell) for a, b in zip(tu, tv)], fill=255)
    mask = np.asarray(canvas) > 0
    mask = ndimage.binary_closing(mask, iterations=2)
    edge = mask & ~ndimage.binary_erosion(mask)
    jj, ii = np.nonzero(edge)
    pts = np.stack([lo[0] + ii * cell, lo[1] + jj * cell], 1)
    if len(pts) > 4000:
        pts = pts[np.random.default_rng(0).choice(len(pts), 4000, replace=False)]
    return pts, floor


def score(dist, geo, pts, x, y, hdeg):
    x0, y1, sx, sy = geo
    c, s = np.cos(np.radians(hdeg)), np.sin(np.radians(hdeg))
    mx = x + c * pts[:, 0] - s * pts[:, 1]
    my = y + s * pts[:, 0] + c * pts[:, 1]
    px = np.clip((x0 + mx * sx).astype(int), 0, dist.shape[1] - 1)
    py = np.clip((y1 - my * sy).astype(int), 0, dist.shape[0] - 1)
    return np.minimum(dist[py, px], 40).mean()


def fit(dist, geo, pts, guess, win=60):
    gx, gy = guess
    best = (1e9, 0, 0, 0)
    cen = pts.mean(0)
    rad = np.hypot(*(pts - cen).T).max()
    for h in np.arange(0, 360, 3):
        c, s = np.cos(np.radians(h)), np.sin(np.radians(h))
        # place the footprint's center near the guess
        ox = gx - (c * cen[0] - s * cen[1])
        oy = gy - (s * cen[0] + c * cen[1])
        for dx in np.arange(-win, win + 1, 6):
            for dy in np.arange(-win, win + 1, 6):
                sc = score(dist, geo, pts, ox + dx, oy + dy, h)
                if sc < best[0]:
                    best = (sc, ox + dx, oy + dy, h)
    for step_xy, step_h, span in ((2, 1, 3), (0.5, 0.25, 4)):
        sc0, bx, by, bh = best
        for h in bh + np.arange(-span, span + 0.01) * step_h:
            for dx in np.arange(-span, span + 0.01) * step_xy:
                for dy in np.arange(-span, span + 0.01) * step_xy:
                    sc = score(dist, geo, pts, bx + dx, by + dy, h)
                    if sc < best[0]:
                        best = (sc, bx + dx, by + dy, h)
    return best, rad


def main():
    png, out = Path(sys.argv[1]), Path(sys.argv[2])
    names = sys.argv[3:] or [k for k in FLL if not k.startswith("_")]
    dist, geo = wire_field(png)
    res = json.loads(out.read_text()) if out.exists() else {}
    for k in names:
        k, _, at = k.partition("@")
        src = Path(os.environ["FIT_SRC_" + k.replace("-", "_")]) if "FIT_SRC_" + k.replace("-", "_") in os.environ else LIB / f"apps-desktop-resources-missions-{k}.tdl.yaml"
        pts, floor = footprint(src)
        if "FIT_UMAX" in os.environ:
            pts = pts[pts[:, 0] < float(os.environ["FIT_UMAX"])]
        if at:
            # explicit guess for the footprint centre, small window
            gx, gy = map(float, at.split(","))
            (sc, x, y, h), rad = fit(dist, geo, pts, (gx, gy), win=30)
        else:
            # fll-sim's centre guess (their x/y are already 2000 x 1140 mat mm)
            p = FLL[k]["pose"]
            (sc, x, y, h), rad = fit(dist, geo, pts, (p["xMm"], p["yMm"] * MAT_H / 1140))
        res[k] = {"x": round(float(x), 1), "y": round(float(y), 1), "heading": round(float(h) % 360, 2),
                  "fit_mm": round(float(sc), 2), "floor_ldu": float(floor), "outline_pts": len(pts)}
        print(k, res[k], flush=True)
        out.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
