"""Palette images: one view of a part from its check sheet, with its connector arrows.

``GET /sheet/<catalog name>.png`` renders the image the first time and keeps it in the
cache. Without a GPU adapter the route answers 404, and the palette shows names only.
"""

from __future__ import annotations

import asyncio
import hashlib
import threading
from pathlib import Path

import numpy as np

from robotbench.paths import cache_root

SIZE = (160, 128)
_LOCK = threading.Lock()  # one offscreen render at a time


def sheet_folder(catalog) -> Path:
    stamp = getattr(catalog.library, "stamp", "") or "nolib"
    tag = hashlib.sha1(str(stamp).encode()).hexdigest()[:12]
    return cache_root() / "studio-sheets" / tag


def thumbnail(catalog, name: str, folder: Path | None = None) -> Path | None:
    """The palette image for a catalog part, rendered if needed. None if it can't be."""
    from robotbench.ldraw.colors import ColorTable
    from robotbench.parts.catalog import Catalog  # noqa: F401 - catalog type for readers

    if name not in catalog.entries:
        return None
    folder = Path(folder) if folder is not None else sheet_folder(catalog)
    target = folder / f"{name}.png"
    if target.exists():
        return target
    with _LOCK:
        if target.exists():
            return target
        try:
            from PIL import Image, ImageDraw

            from robotbench.render.offscreen import color_table, render_model
            from robotbench.render.scene import TO_SCENE
            from robotbench.render.sheets import ARROW, _arrow_ends, part_model, project

            part = catalog.get(name)
            model = part_model(catalog, part, ColorTable(catalog.library.ldconfig))
            ends = [_arrow_ends(c) for c in part.connectors]
            pts = np.array([p for e in ends for p in e]) if ends else np.zeros((0, 3))
            pts = pts @ TO_SCENE[:3, :3].T if len(pts) else pts
            out: dict = {}
            img = render_model(
                model, view="iso", size=SIZE, colors=color_table(model), view_out=out,
                points=pts, supersample=2.0,
            )
            im = Image.fromarray(img[..., :3]).convert("RGB")
            im = Image.blend(im, Image.new("RGB", im.size, "white"), 0.2)
            d = ImageDraw.Draw(im)
            for c, (a, b) in zip(part.connectors, ends, strict=True):
                p = project(out["view"], np.array([a, b]) @ TO_SCENE[:3, :3].T, SIZE)
                col = ARROW.get(c.kind, (0, 0, 0))
                d.line([tuple(p[0]), tuple(p[1])], fill=col, width=1)
                d.ellipse([p[0][0] - 1.5, p[0][1] - 1.5, p[0][0] + 1.5, p[0][1] + 1.5], fill=col)
            folder.mkdir(parents=True, exist_ok=True)
            tmp = target.with_suffix(".tmp.png")
            im.save(tmp)
            tmp.replace(target)
        except Exception:  # no GPU, or a part that doesn't render
            return None
    return target


def sheet_route(studio):
    """The Starlette endpoint for ``/sheet/<name>.png``."""
    from starlette.responses import FileResponse, Response

    async def sheet(request) -> Response:
        name = request.path_params["name"]
        path = await asyncio.to_thread(thumbnail, studio.catalog, name)
        if path is None:
            return Response(f"No image for {name}.", status_code=404)
        return FileResponse(path, media_type="image/png", headers={"Cache-Control": "max-age=86400"})

    return sheet
