"""Fit a mission model's pose on the BIOGLOW mat to FIRST's wireframe sheet.

The wireframe sheet (refs/fll-bioglow/fll-challenge-bioglow-wireframe-grid.pdf, page 2) prints the
outline of every mission model's base and its Dual Lock squares. This script takes the outline of
the parts that touch the floor, and searches positions and headings for the one where the outline
lies closest to the printed lines. The result uses the pose convention of
examples/environments/bioglow-2026/environment.yaml, and a model path is relative to that folder's
models/ unless it's absolute.

    uv run --with pypdfium2 python examples/fll/bioglow/field/fit_poses.py m02.tdl.yaml --near 636,540
    uv run --with pypdfium2 python examples/fll/bioglow/field/fit_poses.py m10b.tdl.yaml --near 1039,720 --window 30 --u-below -80

--near is where the center of the floor outline should be, within --window mm. --u-below keeps only
outline points with model x (LDraw X times 0.4) below a value, for a model whose floor outline is
mostly unprinted, such as the M10 spider habitat, which shows only its two Dual Lock squares.
"""

from __future__ import annotations

import argparse
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

from robotbench.export.ldraw import to_mpd
from robotbench.ldraw.model import load_text
from robotbench.tdl.assemble import load

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
WIREFRAME = REPO / "refs/fll-bioglow/fll-challenge-bioglow-wireframe-grid.pdf"
MODELS = REPO / "examples/environments/bioglow-2026/models"
MAT_W, MAT_H = 2000.0, 1143.0
LDU = 0.4


@lru_cache(maxsize=1)
def wire_field(pdf: Path = WIREFRAME):
    """Distance in mm from every pixel of page 2 to the nearest thin printed line, and the
    page-to-mat mapping (x of the west edge, y of the south edge, pixels per mm in x and y)."""
    import pypdfium2 as pdfium

    im = pdfium.PdfDocument(str(pdf))[1].render(scale=8).to_pil().convert("RGB")
    a = np.asarray(im).astype(int)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    h, w = r.shape
    band = slice(int(h * 0.3), int(h * 0.5))
    rc = ((r > 180) & (g < 90) & (b < 90))[band].sum(0)  # red west edge line
    bc = ((b > 150) & (r < 90))[band].sum(0)  # blue east edge line
    x0 = np.where(rc > rc.max() * 0.5)[0].mean()
    x1 = np.where(bc > bc.max() * 0.5)[0].mean()
    dark = (r + g + b) < 450
    xm = int((x0 + x1) / 2)
    idx = np.where(dark[:, xm - 300 : xm + 300].mean(1) > 0.6)[0]
    y0, y1 = idx[idx < h / 2].mean(), idx[idx > h / 2].mean()  # north and south edge lines
    sx, sy = (x1 - x0) / MAT_W, (y1 - y0) / MAT_H
    # Keep thin lines. Drop the thick black path lines, the edges and the launch areas.
    thick = ndimage.binary_opening((r + g + b) < 150, structure=np.ones((9, 9)))
    lines = dark & ~ndimage.binary_dilation(thick, iterations=6)
    X, Y = np.meshgrid((np.arange(w) - x0) / sx, (y1 - np.arange(h)) / sy)
    keep = (X > 8) & (X < MAT_W - 8) & (Y > 8) & (Y < MAT_H - 8)
    keep &= (np.hypot(X, Y) > 500) & (np.hypot(X - MAT_W, Y) > 500)
    dist = ndimage.distance_transform_edt(~(lines & keep)) / ((sx + sy) / 2)
    return dist, (x0, y1, sx, sy)


def floor_outline(model: Path) -> np.ndarray:
    """Outline points (mm) of the parts within 12 mm of the floor, in the model frame:
    u = 0.4 * LDraw X, v = 0.4 * LDraw Z."""
    asm = load(model)
    m = load_text(to_mpd(asm), name=model.stem)
    tris = np.concatenate([
        (m.mesh(i.part).positions @ i.matrix[:3, :3].T + i.matrix[:3, 3])[m.mesh(i.part).indices]
        for i in m.instances
    ])
    floor = tris[..., 1].max()
    low = tris[(tris[..., 1] > floor - 30).all(1)]
    u, v = LDU * low[..., 0], LDU * low[..., 2]
    lo = np.array([u.min(), v.min()]) - 4
    size = (np.ceil(np.array([u.max(), v.max()]) + 4 - lo)).astype(int) + 1
    canvas = Image.new("L", tuple(size), 0)
    dr = ImageDraw.Draw(canvas)
    for tu, tv in zip(u, v):
        dr.polygon([(a - lo[0], b - lo[1]) for a, b in zip(tu, tv)], fill=255)
    mask = ndimage.binary_closing(np.asarray(canvas) > 0, iterations=2)
    jj, ii = np.nonzero(mask & ~ndimage.binary_erosion(mask))
    pts = np.stack([lo[0] + ii, lo[1] + jj], 1).astype(float)
    if len(pts) > 4000:
        pts = pts[np.random.default_rng(0).choice(len(pts), 4000, replace=False)]
    return pts


def score(pts: np.ndarray, x: float, y: float, heading: float) -> float:
    dist, (x0, y1, sx, sy) = wire_field()
    c, s = np.cos(np.radians(heading)), np.sin(np.radians(heading))
    mx = x + c * pts[:, 0] - s * pts[:, 1]
    my = y + s * pts[:, 0] + c * pts[:, 1]
    px = np.clip((x0 + mx * sx).astype(int), 0, dist.shape[1] - 1)
    py = np.clip((y1 - my * sy).astype(int), 0, dist.shape[0] - 1)
    return float(np.minimum(dist[py, px], 40).mean())


def fit(pts: np.ndarray, near: tuple[float, float], window: float = 60) -> tuple[float, float, float, float]:
    """Best (mean distance mm, x, y, heading): a 3 degree, 6 mm search, then two refinements."""
    cen = pts.mean(0)
    best = (1e9, 0.0, 0.0, 0.0)
    for h in np.arange(0, 360, 3):
        c, s = np.cos(np.radians(h)), np.sin(np.radians(h))
        ox = near[0] - (c * cen[0] - s * cen[1])
        oy = near[1] - (s * cen[0] + c * cen[1])
        for dx in np.arange(-window, window + 1, 6):
            for dy in np.arange(-window, window + 1, 6):
                sc = score(pts, ox + dx, oy + dy, h)
                if sc < best[0]:
                    best = (sc, ox + dx, oy + dy, h)
    for step_xy, step_h in ((2, 1), (0.5, 0.25)):
        _, bx, by, bh = best
        for h in bh + np.arange(-4, 5) * step_h:
            for dx in np.arange(-4, 5) * step_xy:
                for dy in np.arange(-4, 5) * step_xy:
                    sc = score(pts, bx + dx, by + dy, h)
                    if sc < best[0]:
                        best = (sc, bx + dx, by + dy, h)
    return best


def main() -> None:
    ap = argparse.ArgumentParser(description="Fit a model's pose to the BIOGLOW wireframe.")
    ap.add_argument("model", type=Path, help="TDL file, relative to the environment's models/ or absolute")
    ap.add_argument("--near", required=True, help="x,y in mat mm of the floor outline's center")
    ap.add_argument("--window", type=float, default=60, help="search half-width in mm")
    ap.add_argument("--u-below", type=float, help="keep outline points with u below this (mm)")
    args = ap.parse_args()
    model = args.model if args.model.is_absolute() else MODELS / args.model
    pts = floor_outline(model)
    if args.u_below is not None:
        pts = pts[pts[:, 0] < args.u_below]
    sc, x, y, h = fit(pts, tuple(map(float, args.near.split(","))), args.window)
    print(f"at: [{x:.1f}, {y:.1f}, {h % 360:g}]  fit_mm: {sc:.2f}")


if __name__ == "__main__":
    main()
