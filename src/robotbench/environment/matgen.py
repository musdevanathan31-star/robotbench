"""Draw the training camp mat: plain colors and lines, no printed artwork.

The layout matches examples/environments/training-camp/environment.yaml. Run
``python -m robotbench.environment.matgen FOLDER`` to write mat.png into that folder.
"""

from __future__ import annotations

import sys
from pathlib import Path

from PIL import Image, ImageDraw

SIZE_MM = (2000, 1134)
PX_PER_MM = 2

WHITE = (250, 250, 246)
GRID = (214, 218, 222)
BLACK = (20, 20, 20)
HOME = {"left": (205, 40, 40), "right": (30, 90, 200)}
CRATE_ZONE = (40, 150, 70)
PARKING = (235, 185, 20)

# Areas in mat mm: (x0, y0, x1, y1).
AREAS = {
    "home-left": (0, 0, 380, 330),
    "launch-left": (20, 0, 360, 300),
    "home-right": (1620, 0, 2000, 330),
    "launch-right": (1640, 0, 1980, 300),
    "crate-zone": (850, 850, 1150, 1100),
    "parking": (900, 0, 1100, 250),
}
# The line the color sensor follows, 20 mm wide, as a polyline in mat mm.
LINE = [(380, 165), (700, 165), (700, 560), (1500, 560), (1500, 165), (1620, 165)]
LINE_MM = 20


def _px(x: float, y: float) -> tuple[float, float]:
    """Mat mm (origin bottom left, y up) to image pixels (origin top left, y down)."""
    return x * PX_PER_MM, (SIZE_MM[1] - y) * PX_PER_MM


def _rect(d: ImageDraw.ImageDraw, box, outline, fill=None, width_mm=10):
    x0, y0, x1, y1 = box
    a, b = _px(x0, y1), _px(x1, y0)
    d.rectangle([a, b], outline=outline, fill=fill, width=int(width_mm * PX_PER_MM))


def draw() -> Image.Image:
    w, h = SIZE_MM[0] * PX_PER_MM, SIZE_MM[1] * PX_PER_MM
    img = Image.new("RGB", (w, h), WHITE)
    d = ImageDraw.Draw(img)
    for x in range(100, SIZE_MM[0], 100):
        d.line([_px(x, 0), _px(x, SIZE_MM[1])], fill=GRID, width=2)
    for y in range(100, SIZE_MM[1], 100):
        d.line([_px(0, y), _px(SIZE_MM[0], y)], fill=GRID, width=2)
    for side in ("left", "right"):
        _rect(d, AREAS[f"home-{side}"], HOME[side], width_mm=12)
        _rect(d, AREAS[f"launch-{side}"], HOME[side], width_mm=4)
    _rect(d, AREAS["crate-zone"], CRATE_ZONE, width_mm=12)
    _rect(d, AREAS["parking"], PARKING, width_mm=12)
    pts = [_px(x, y) for x, y in LINE]
    d.line(pts, fill=BLACK, width=LINE_MM * PX_PER_MM, joint="curve")
    return img


def main(argv: list[str]) -> None:
    folder = Path(argv[0]) if argv else Path(".")
    out = folder / "mat.png"
    draw().save(out, optimize=True)
    print(out)


if __name__ == "__main__":
    main(sys.argv[1:])
