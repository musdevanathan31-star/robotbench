import sys, tempfile
from pathlib import Path
import numpy as np
from ruamel.yaml import YAML
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
import check_routes as cr
data = YAML(typ="safe").load((cr.HERE / "missions.yaml").read_text(encoding="utf-8"))
m = data["m01"]; run = m["runs"][0]
sub = {"attachments": [dict(file=f, **m["attachments"][f]) for f in run["uses"]], "pins_pushed_in": False}
with tempfile.TemporaryDirectory() as td:
    clouds, _ = cr.robot_clouds(sub, Path(td), [0.0])
q = clouds[min(clouds)]
np.save(r"C:/Users/SD4/AppData/Local/Temp/claude/065951f8ed6d1825/187cb650-dea0-4b26-9401-1819efa327f9/scratchpad/m01_cloud.npy", q)
for Y in (140, 145, 150):
    for lo, hi, what in ((35, 43, "south cable pin"), (39, 71, "marker plate"), (25, 41, "south axle")):
        s = q[(Y + q[:, 1] >= lo) & (Y + q[:, 1] <= hi) & (q[:, 2] < 25)]
        print(f"Y {Y}: {what} y {lo}..{hi}: front-most robot point u {s[:,0].max() if len(s) else None}")
    print(f"   bar outer edge y {Y + q[:,1].min():.0f}")
