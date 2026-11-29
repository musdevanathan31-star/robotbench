import sys
import numpy as np
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
import check_routes as cr
q = np.load(r"C:/Users/SD4/AppData/Local/Temp/claude/065951f8ed6d1825/187cb650-dea0-4b26-9401-1819efa327f9/scratchpad/m01_cloud.npy")
occ = cr.field_layers()
mp = cr.distance_maps({"s": occ["m01-stand"]}, [])
for d in range(59, 71, 2):
    x = 190 + d * 10
    r = cr.check_run("m01", {"start": {"x": x, "y": 142, "heading": 0, "area": "red"}, "route": []}, {0.0: q}, mp)
    print(f"push {d} cm: robot to stand {r['gap']:.0f} mm, frame front at x {x + 148}")
