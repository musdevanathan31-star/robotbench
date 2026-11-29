"""Render one field model at its fitted pose and turned 180 degrees, from a given side, next to
a setup-guide photo.

Usage: photo_check.py OUT_PNG GUIDE_PNG AZ EL model_id [model_id ...]
AZ: 0 looks from the south (camera south of the model), 90 from the east, 180 from the north,
270 from the west. Models are drawn together (for example m12 with its post).
"""
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(r"D:\noscm\claude\lego-technik-render")
sys.path.insert(0, str(REPO / "examples/fll/bioglow/field"))
import make_field as mf  # noqa: E402
from technik.export.ldraw import to_mpd  # noqa: E402
from technik.ldraw.model import load_text  # noqa: E402
from technik.tdl.assemble import load  # noqa: E402


def centre(asm, pose):
    m = load_text(to_mpd(asm), name="m")
    lo, hi = m.bbox()
    cx, cz = (lo[0] + hi[0]) / 2 * mf.LDU, (lo[2] + hi[2]) / 2 * mf.LDU
    x, y, h = pose
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return x + c * cx - s * cz, y + s * cx + c * cz


def main():
    out, guide, az, el = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
    ids = sys.argv[5:]
    env = mf.read_env(mf.ENV)
    placed = [p for p in mf.placements(env, mf.ENV.parent) if p[0] in ids]
    models = {mid: load(path) for mid, path, _ in placed}
    # turn the group 180 degrees about the first model's centre
    cx, cy = centre(models[placed[0][0]], placed[0][2])
    turned = [(mid, path, [2 * cx - pose[0], 2 * cy - pose[1], (pose[2] + 180) % 360]) for mid, path, pose in placed]
    imgs = []
    with tempfile.TemporaryDirectory(dir=mf.HERE) as td:
        for name, pl in (("fitted", placed), ("turned", turned)):
            f = Path(td) / f"{name}.tdl.yaml"
            txt = mf.field_tdl(env, mf.ENV, pl, models)
            # paths in field_tdl are relative to HERE; the temp dir is one level down
            txt = txt.replace(": ../", ": ../../")
            f.write_text(txt, encoding="utf-8")
            png = Path(td) / f"{name}.png"
            subprocess.run(["uv", "run", "technik", "render", str(f), "--view", f"{az:g},{el:g}",
                            "--size", "560x420", "-o", str(png)], check=True, capture_output=True)
            imgs.append(Image.open(png).convert("RGB"))
    g = Image.open(guide).convert("RGB")
    g.thumbnail((700, 420))
    W = g.width + 560 * 2 + 20
    o = Image.new("RGB", (W, 420), "white")
    o.paste(g, (0, 0))
    o.paste(imgs[0], (g.width + 10, 0))
    o.paste(imgs[1], (g.width + 580, 0))
    o.save(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
