"""Offscreen rendering to numpy arrays and PNG files with pygfx."""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.model import Model

_renderer_cache: dict[tuple[int, int, float], tuple] = {}


def _renderer(size: tuple[int, int], pixel_ratio: float):
    import pygfx as gfx
    from rendercanvas.offscreen import RenderCanvas

    key = (*size, pixel_ratio)
    if key not in _renderer_cache:
        canvas = RenderCanvas(size=size, pixel_ratio=1)
        renderer = gfx.renderers.WgpuRenderer(canvas, pixel_ratio=pixel_ratio)
        _renderer_cache[key] = (canvas, renderer)
    return _renderer_cache[key]


def color_table(model: Model) -> ColorTable:
    lib = model.resolver.library
    return ColorTable(lib.ldconfig if lib is not None else None)


def render_model(
    model: Model,
    view: str = "iso",
    size: tuple[int, int] = (1280, 960),
    edges: bool = True,
    perspective: bool = False,
    background: str = "#ffffff",
    supersample: float = 2.0,
    hidden: set[str] | None = None,
    colors: ColorTable | None = None,
    timing: dict | None = None,
    extra: list | None = None,
    view_out: dict | None = None,
    points: np.ndarray | None = None,
) -> np.ndarray:
    """Render a model and return an (H, W, 4) uint8 RGBA image.

    ``extra`` holds more pygfx objects to add to the scene. ``points`` (scene coordinates) are
    included when framing the camera. ``view_out`` receives the fitted View under "view".
    """
    import pygfx as gfx

    from robotbench.render.scene import Outlines, SceneBuilder, corner_points, fit_view, make_camera

    timing = timing if timing is not None else {}
    hidden = hidden or set()
    colors = colors or color_table(model)

    t = time.perf_counter()
    for inst in model.instances:  # load or flatten every mesh up front so timing is clear
        model.mesh(inst.part)
    timing["meshes"] = time.perf_counter() - t

    t = time.perf_counter()
    scene = gfx.Scene()
    scene.add(gfx.Background.from_color(background))
    builder = SceneBuilder(model, colors, hidden)
    scene.add(builder.build())
    pts = corner_points(model, hidden)
    if points is not None and len(points):
        pts = np.concatenate([pts, points])
    vw = fit_view(pts, view, size[0] / size[1], perspective)
    if view_out is not None:
        view_out["view"] = vw
    for obj in extra or []:
        scene.add(obj)
    radius = float(np.linalg.norm(pts.max(0) - pts.min(0)) / 2) or 1.0
    camera = make_camera(vw, radius)
    outlines = None
    if edges:
        outlines = Outlines(model, colors, hidden, thickness=1.3 * supersample / 2 + 0.3)
        scene.add(outlines.update(vw))
    scene.add(gfx.AmbientLight(intensity=0.75))
    key = gfx.DirectionalLight(intensity=2.2)
    # A key light from above and to the left of the camera, in camera space.
    key.local.position = (-0.6, 1.0, 0.8)
    camera.add(key)
    fill = gfx.DirectionalLight(intensity=0.6)
    fill.local.position = (0.8, -0.2, 0.5)
    camera.add(fill)
    scene.add(camera)
    timing["scene"] = time.perf_counter() - t

    t = time.perf_counter()
    canvas, renderer = _renderer(size, supersample)
    canvas.request_draw(lambda: renderer.render(scene, camera))
    img = np.asarray(canvas.draw()).copy()
    timing["gpu"] = time.perf_counter() - t
    timing["triangles"] = builder.triangles
    timing["lines"] = outlines.segment_count if outlines else 0
    return img


def save_png(img: np.ndarray, path: str | Path) -> None:
    from PIL import Image

    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img[..., :3]).save(path)


def render_file(model_path: str | Path, out: str | Path, cables: bool = False, **kwargs) -> dict:
    from robotbench.ldraw import model as ldmodel

    t0 = time.perf_counter()
    timing: dict = {}
    t = time.perf_counter()
    from robotbench.tdl.render import is_tdl

    if is_tdl(model_path):
        from robotbench.tdl.assemble import load as load_tdl
        from robotbench.tdl.render import to_model

        asm = load_tdl(model_path)
        m = to_model(asm, cables=cables)
    else:
        m = ldmodel.load(model_path, cables=cables)
    timing["load"] = time.perf_counter() - t
    if kwargs.get("view") == "sheet":
        kwargs.pop("view")
        kwargs.pop("perspective", None)
        img = render_views(m, title=m.name, **kwargs)
    else:
        img = render_model(m, timing=timing, **kwargs)
    t = time.perf_counter()
    save_png(img, out)
    timing["write"] = time.perf_counter() - t
    timing["total"] = time.perf_counter() - t0
    tris = timing.pop("triangles", 0)
    timing.pop("lines", None)
    return {
        "instances": len(m.instances),
        "triangles": tris,
        "missing": sorted(m.missing),
        "timing": timing,
    }


SHEET_VIEWS = ("iso", "iso-back", "front", "top")


def render_views(
    model: Model,
    views: tuple[str, ...] = SHEET_VIEWS,
    size: tuple[int, int] = (1600, 1200),
    title: str = "",
    **kwargs,
) -> np.ndarray:
    """Several views of one model tiled into one RGB image, two per row, each labeled."""
    from PIL import Image, ImageDraw, ImageFont

    cols = 2 if len(views) > 1 else 1
    rows = (len(views) + cols - 1) // cols
    top = 36 if title else 0
    cell = (size[0] // cols, (size[1] - top) // rows)
    sheet = Image.new("RGB", size, "white")
    d = ImageDraw.Draw(sheet)
    font = ImageFont.load_default(16)
    for k, v in enumerate(views):
        img = render_model(model, view=v, size=cell, **kwargs)
        x, y = (k % cols) * cell[0], top + (k // cols) * cell[1]
        sheet.paste(Image.fromarray(img[..., :3]), (x, y))
        d.text((x + 8, y + 6), v, fill=(110, 110, 110), font=font)
        d.rectangle([x, y, x + cell[0] - 1, y + cell[1] - 1], outline=(220, 220, 220))
    if title:
        d.text((10, 8), title, fill=(0, 0, 0), font=ImageFont.load_default(20))
    return np.asarray(sheet)
