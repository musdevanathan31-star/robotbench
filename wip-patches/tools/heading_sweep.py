"""Render one model file at several headings about its own centre, from one side, as a contact sheet.

Usage: heading_sweep.py OUT_PNG MODEL_TDL AZ EL h0 h1 ... (headings in degrees, mat convention)
"""
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw

REPO = Path(r"D:\noscm\claude\lego-technik-render")
sys.path.insert(0, str(REPO / "examples/fll/bioglow/field"))
import make_field as mf  # noqa: E402
from technik.export.ldraw import to_mpd  # noqa: E402
from technik.ldraw.model import load_text  # noqa: E402
from technik.tdl.assemble import load  # noqa: E402


def main():
    out, model, az, el = Path(sys.argv[1]), Path(sys.argv[2]).resolve(), sys.argv[3], sys.argv[4]
    heads = [float(h) for h in sys.argv[5:]]
    asm = load(model)
    m = load_text(to_mpd(asm), name="m")
    lo, hi = m.bbox()
    cx, cz = (lo[0] + hi[0]) / 2, (lo[2] + hi[2]) / 2
    a = mf.anchor_of(asm)
    tiles = []
    with tempfile.TemporaryDirectory() as td:
        for h in heads:
            fm = mf.field_matrix([0, 0, h])
            # put the model centre at the origin before turning
            fm[:3, 3] = 0
            shift = fm[:3, :3] @ [-cx, 0, -cz]
            m4 = fm.copy()
            m4[:3, 3] = shift
            am = m4 @ asm.instances[a].matrix
            pos = [round(float(v) / mf.STUD, 4) for v in am[:3, 3]]
            rot = mf.euler(am[:3, :3])
            f = Path(td) / f"h{int(h)}.tdl.yaml"
            f.write_text(f"tdl: 0.1\nname: sweep\nimports:\n  thing: {model.as_posix()}\nparts: {{}}\nconnect:\n"
                         f"  - {{use: thing, as: thing, pose: {{pos: {pos}, rot: {rot}}}}}\n", encoding="utf-8")
            png = Path(td) / f"h{int(h)}.png"
            subprocess.run(["uv", "run", "technik", "render", str(f), "--view", f"{az},{el}", "--size", "360x300",
                            "-o", str(png)], check=True, capture_output=True)
            im = Image.open(png).convert("RGB")
            ImageDraw.Draw(im).text((8, 8), f"heading {h:g}", fill=(0, 0, 0))
            tiles.append(im)
    cols = 4
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (360 * cols, 300 * rows), "white")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % cols) * 360, (i // cols) * 300))
    sheet.save(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
