"""M01: how far must the robot back up after the push so the left turns clear the pushed sled,
and does the turn still reach the LiDAR map stand?

The sled is taken to sit where the bar left it: its west face at the bar's east-most point at the
end of move 1, over the bar's height band. For each back-up distance the script turns the robot
left 180 degrees in 5 degree steps and reports the smallest gap between the robot and that face
(only robot points within the sled's north-south span and height), and the smallest gap to the
m01-stand model from the field layers.
"""
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
from ruamel.yaml import YAML

sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
import check_routes as cr  # noqa: E402


def main():
    data = YAML(typ="safe").load((cr.HERE / "missions.yaml").read_text(encoding="utf-8"))
    m = data["m01"]
    run = m["runs"][0]
    sub = {"attachments": [dict(file=f, **m["attachments"][f]) for f in run["uses"]], "pins_pushed_in": False}
    with tempfile.TemporaryDirectory() as td:
        clouds, _ = cr.robot_clouds(sub, Path(td), [0.0])
    q = clouds[min(clouds)]
    st = run["start"]
    x0, y0 = float(st["x"]), float(st["y"])
    push = float(run["route"][0]["drive"]) * 10
    xe = x0 + push
    # The bar: points ahead of the robot's front wheels on the right side.
    umax = q[:, 0].max()
    tip = q[q[:, 0] > umax - 30]
    print(f"bar tip: u {umax:.0f} mm ahead of the axle, v {tip[:, 1].min():.0f}..{tip[:, 1].max():.0f}, "
          f"z {tip[:, 2].min():.0f}..{tip[:, 2].max():.0f}")
    face_x = xe + umax
    ylo, yhi = y0 + tip[:, 1].min() - 20, y0 + tip[:, 1].max() + 20
    zlo, zhi = tip[:, 2].min() - 10, tip[:, 2].max() + 10
    print(f"sled west face at x {face_x:.0f}, y {ylo:.0f}..{yhi:.0f}")
    occ = cr.field_layers()
    stand = cr.distance_maps({"m01-stand": occ["m01-stand"]}, [])
    for back in [0, 1, 2, 3, 4, 5, 6, 8, 10]:
        x = xe - back * 10
        worst, sgap = 1e9, 1e9
        for k in range(0, 37):
            h = 5.0 * k
            p = cr.place(q, x, y0, h)
            sel = (p[:, 1] >= ylo) & (p[:, 1] <= yhi) & (p[:, 2] >= zlo) & (p[:, 2] <= zhi)
            if sel.any():
                worst = min(worst, face_x - p[sel, 0].max())
            if k <= 18:
                r = cr.check_run("m01", {"start": {"x": x, "y": y0, "heading": h, "area": "red"}, "route": []},
                                 {0.0: q}, stand)
                sgap = min(sgap, r["gap"])
        print(f"back up {back} cm: closest to the sled face {worst:.0f} mm, closest to m01-stand in the "
              f"first 90 degrees {sgap:.0f} mm")


if __name__ == "__main__":
    main()
