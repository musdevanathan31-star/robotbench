"""Connector check sheets: a part from three views with each connector drawn and labeled."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import ColorTable, lookup
from robotbench.ldraw.model import from_placements
from robotbench.parts import connectors as cn
from robotbench.parts.catalog import Catalog, PartDef
from robotbench.render.scene import TO_SCENE, View

ARROW = {
    cn.PIN_HOLE: (40, 110, 230),
    cn.AXLE_HOLE: (220, 60, 40),
    cn.PIN: (20, 150, 60),
    cn.AXLE: (200, 120, 0),
    cn.STUD_KIND: (120, 120, 120),
    cn.GEAR: (150, 50, 180),
    cn.BALL: (0, 150, 150),
    cn.SOCKET: (0, 150, 150),
    cn.RIM: (110, 80, 40),
    cn.TIRE: (110, 80, 40),
}
SHEET_VIEWS = ("iso", "front", "top")


def part_model(cat: Catalog, part: PartDef, colors: ColorTable):
    items = []
    main = lookup(colors, part.color or "light-bluish-gray") or 7
    for b in part.bodies:
        code = lookup(colors, b.color) if b.color is not None else main
        items.append((code if code is not None else main, b.matrix, b.ldraw))
    return from_placements(items, part.name + ".ldr", library=cat.library)


def project(view: View, pts: np.ndarray, size: tuple[int, int]) -> np.ndarray:
    """Pixel coordinates of scene points for an orthographic view."""
    fwd = view.forward
    right = np.cross(fwd, view.up)
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    rel = pts - view.target
    w, h = view.extent
    x = (rel @ right / w + 0.5) * size[0]
    y = (0.5 - rel @ up / h) * size[1]
    return np.stack([x, y], axis=1)


def _arrow_ends(c: cn.Connector) -> tuple[np.ndarray, np.ndarray]:
    if c.kind == cn.GEAR:
        tip = c.center + c.ref * c.radius
        return c.center, tip
    half = max(c.length / 2, 6.0)
    if c.gender == "F":
        return c.center, c.center + c.axis * (half + 10)
    return c.start, c.end + c.axis * 6


def connector_sheet(cat: Catalog, name: str, panel: tuple[int, int] = (520, 420)):
    """An RGB PIL image: three views of the part with connectors as labeled arrows."""
    from PIL import Image, ImageDraw, ImageFont

    from robotbench.render.offscreen import color_table, render_model

    part = cat.get(name)
    colors = ColorTable(cat.library.ldconfig)
    model = part_model(cat, part, colors)
    ends = [_arrow_ends(c) for c in part.connectors]
    pts_ld = np.array([p for e in ends for p in e]) if ends else np.zeros((0, 3))
    pts = pts_ld @ TO_SCENE[:3, :3].T if len(pts_ld) else pts_ld
    font = ImageFont.load_default(13)
    title_font = ImageFont.load_default(18)
    panels = []
    for v in SHEET_VIEWS:
        out: dict = {}
        img = render_model(
            model, view=v, size=panel, colors=color_table(model), view_out=out, points=pts
        )
        im = Image.fromarray(img[..., :3]).convert("RGB")
        # Fade the part so arrows and labels stay readable.
        im = Image.blend(im, Image.new("RGB", im.size, "white"), 0.35)
        d = ImageDraw.Draw(im)
        view = out["view"]
        placed: list[tuple[float, float]] = []
        for c, (a, b) in zip(part.connectors, ends, strict=True):
            p = project(view, np.array([a, b]) @ TO_SCENE[:3, :3].T, panel)
            col = ARROW.get(c.kind, (0, 0, 0))
            d.line([tuple(p[0]), tuple(p[1])], fill=col, width=2)
            d.ellipse([p[0][0] - 3, p[0][1] - 3, p[0][0] + 3, p[0][1] + 3], fill=col)
            d.ellipse([p[1][0] - 2, p[1][1] - 2, p[1][0] + 2, p[1][1] + 2], outline=col)
            tx, ty = p[1][0] + 3, p[1][1] - 7
            while any(abs(tx - x) < 30 and abs(ty - y) < 12 for x, y in placed):
                ty += 12
            placed.append((tx, ty))
            d.text((tx, ty), c.name, fill=col, font=font)
        d.text((8, 6), v, fill=(90, 90, 90), font=font)
        panels.append(im)
    w = panel[0] * len(panels)
    sheet = Image.new("RGB", (w, panel[1] + 60), "white")
    for i, im in enumerate(panels):
        sheet.paste(im, (i * panel[0], 60))
    d = ImageDraw.Draw(sheet)
    d.text(
        (10, 8), f"{part.name}  ({part.ldraw[:-4]})  {part.title}", fill=(0, 0, 0), font=title_font
    )
    kinds = sorted({c.kind for c in part.connectors})
    x = 10
    for k in kinds:
        d.rectangle([x, 38, x + 10, 48], fill=ARROW.get(k, (0, 0, 0)))
        d.text((x + 14, 35), k, fill=(60, 60, 60), font=font)
        x += 24 + int(d.textlength(k, font=font))
    d.text((x + 10, 35), f"{len(part.connectors)} connectors", fill=(60, 60, 60), font=font)
    return sheet


def write_sheets(cat: Catalog, out_dir: str | Path, names: list[str] | None = None) -> list[Path]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for name in names or cat.names():
        p = out / f"{name}.png"
        connector_sheet(cat, name).save(p)
        paths.append(p)
    return paths
