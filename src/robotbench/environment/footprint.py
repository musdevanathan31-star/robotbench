"""A mission model seen from above, for the field editor.

``footprint(path)`` gives one outline per part, in the model's own frame in mm: x along the
model's heading and y to its left, the same frame ``at: [x, y, heading]`` turns and moves
onto the mat. The outlines come from each part's box, so they need the LDraw library.
They're kept in the cache, keyed by the file's contents, because assembling a model takes
a second or two.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from robotbench.environment import boxes as bx
from robotbench.environment import geometry as geo

VERSION = 1


def _cache_dir() -> Path:
    from robotbench.paths import cache_root

    d = cache_root() / "field-footprints"
    d.mkdir(parents=True, exist_ok=True)
    return d


def _key(path: Path) -> str:
    h = hashlib.sha1(path.read_bytes())
    # A model that imports others changes when they do.
    for p in sorted(path.parent.glob("*.tdl.yaml")):
        if p != path and p.stem.split(".")[0] in path.read_text(encoding="utf-8"):
            h.update(p.read_bytes())
    return f"{VERSION}-{h.hexdigest()[:20]}"


def compute(path: Path) -> dict:
    from robotbench.tdl import assemble

    asm = assemble.load(path)
    parts = []
    pts_all = []
    for b in bx.local_boxes(asm):
        corners = b.corners()  # robot frame: x forward, y left, z up, mm
        hull = geo.convex_hull([(float(x), float(y)) for x, y, _ in corners])
        parts.append([[round(x, 1), round(y, 1)] for x, y in hull])
        pts_all += hull
    if not pts_all:
        return {"parts": [], "outline": [], "box": [0, 0, 0, 0]}
    outline = geo.convex_hull(pts_all)
    a = np.asarray(pts_all)
    return {
        "parts": parts,
        "outline": [[round(x, 1), round(y, 1)] for x, y in outline],
        "box": [round(float(v), 1) for v in (*a.min(0), *a.max(0))],
    }


def footprint(path: str | Path) -> dict:
    """{"parts": [outline, ...], "outline": hull, "box": [x0, y0, x1, y1]} in model mm."""
    path = Path(path)
    f = _cache_dir() / f"{_key(path)}.json"
    if f.exists():
        try:
            return json.loads(f.read_text(encoding="utf-8"))
        except ValueError:
            pass
    out = compute(path)
    f.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    return out


def on_mat(fp: dict, at: tuple[float, float, float]) -> list[list[tuple[float, float]]]:
    """The part outlines moved to a pose on the mat."""
    x, y, h = at
    c, s = np.cos(np.radians(h)), np.sin(np.radians(h))
    return [[(x + c * px - s * py, y + s * px + c * py) for px, py in part] for part in fp["parts"]]
