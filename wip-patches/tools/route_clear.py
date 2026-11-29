"""Sweep the robot body along every handout route and measure clearance to the real field models.

Models come from examples/fll/bioglow/field (environment.yaml poses, full top-view outline of parts
lower than 130 mm). Robot body: 116 mm ahead of the axle midpoint, 92 behind, 88 to each side.
"""
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from ruamel.yaml import YAML
from scipy import ndimage

REPO = Path(r"D:\noscm\claude\lego-technik-render")
sys.path.insert(0, str(REPO / "examples/fll/bioglow/field"))
import make_field as mf  # noqa: E402
from technik.tdl.assemble import load  # noqa: E402

F, B, S = 116, 92, 88
CELL = 2.0
W, H = 2000, 1143
OWN = {"m01": ["m01", "m01-stand"], "m02": ["m02"], "m03": ["m03"], "m04": ["m04"], "m05": ["m05"],
       "m06": ["m06-07"], "m07": ["m06-07"], "m08": ["m08-09"], "m09": ["m08-09"], "m11": ["m11"],
       "m12": ["m12", "m12-post"], "m13": ["m13"], "m14": ["m14"], "m15": ["m15"]}
DOCKS = {"mine": "m13", "farm": "m14", "city": "m15"}  # as in the team videos


def model_dists():
    env = mf.read_env(mf.HERE / "environment.yaml")
    out = {}
    for mid, path, pose in mf.placements(env, DOCKS):
        fm = mf.field_matrix(pose)
        canvas = Image.new("L", (int(W / CELL), int(H / CELL)), 0)
        dr = ImageDraw.Draw(canvas)
        for tri, _ in mf.triangles(load(path)):
            w = tri @ fm[:3, :3].T + fm[:3, 3]
            low = (-w[..., 1] * mf.LDU).min(1) < 130
            for t in w[low]:
                dr.polygon([(mf.LDU * x / CELL, (H - mf.LDU * z) / CELL) for x, z in zip(t[:, 0], t[:, 2])], fill=255)
        occ = np.asarray(canvas) > 0
        out[mid] = ndimage.distance_transform_edt(~occ) * CELL
        print("model", mid, flush=True)
    return out


def body_pts(x, y, h):
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    pts = []
    for u in np.arange(-B, F + 1, 6):
        for v in (-S, S):
            pts.append((u, v))
    for v in np.arange(-S, S + 1, 6):
        for u in (-B, F):
            pts.append((u, v))
    p = np.array(pts, float)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1)


def sweep(run):
    st = run["start"]
    x, y, h = float(st["x"]), float(st["y"]), float(st["heading"])
    poses = [(x, y, h, 0)]
    for i, step in enumerate(run["route"], 1):
        if "drive" in step:
            d = float(step["drive"]) * 10
            n = max(1, int(abs(d) / 10))
            for k in range(1, n + 1):
                poses.append((x + d * k / n * math.cos(math.radians(h)), y + d * k / n * math.sin(math.radians(h)), h, i))
            x += d * math.cos(math.radians(h))
            y += d * math.sin(math.radians(h))
        elif "turn" in step:
            t = float(step["turn"])
            n = max(1, int(abs(t) / 5))
            for k in range(1, n + 1):
                poses.append((x, y, h + t * k / n, i))
            h += t
    return poses


def main():
    data = YAML(typ="safe").load((REPO / "examples/fll/bioglow/handouts/missions.yaml").read_text(encoding="utf-8"))
    dists = model_dists()
    for key, m in data.items():
        if not key.startswith("m"):
            continue
        for ri, run in enumerate(m["runs"], 1):
            st = run["start"]
            cx = 0 if st["area"] == "red" else W
            p0 = body_pts(float(st["x"]), float(st["y"]), float(st["heading"]))
            outside = np.hypot(p0[:, 0] - cx, p0[:, 1]).max() - 483
            worst = {}
            wall = 1e9
            for x, y, h, i in sweep(run):
                p = body_pts(x, y, h)
                wall = min(wall, p[:, 1].min(), (H - p[:, 1]).min(), (p[:, 0] + 181).min(), (W + 181 - p[:, 0]).min())
                ix = np.clip((p[:, 0] / CELL).astype(int), 0, int(W / CELL) - 1)
                iy = np.clip(((H - p[:, 1]) / CELL).astype(int), 0, int(H / CELL) - 1)
                inside = (p[:, 0] >= 0) & (p[:, 0] < W) & (p[:, 1] >= 0) & (p[:, 1] < H)
                for mid, dt in dists.items():
                    if mid in OWN.get(key, []):
                        continue
                    d = dt[iy[inside], ix[inside]].min() if inside.any() else 1e9
                    if d < worst.get(mid, (1e9, 0))[0]:
                        worst[mid] = (d, i)
            hits = sorted((d, mid, i) for mid, (d, i) in worst.items() if d < 20)
            msg = ", ".join(f"{mid} {d:.0f} mm at move {i}" for d, mid, i in hits) or "clear"
            print(f"{key} run{ri}: start {'inside' if outside <= 0 else f'{outside:.0f} mm outside'} launch area; "
                  f"walls {wall:.0f} mm; other models within 20 mm: {msg}")


if __name__ == "__main__":
    main()
