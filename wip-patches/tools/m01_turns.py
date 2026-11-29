"""M01 with the bar on the wall side: for each push length and back-up, the smallest gap during
the two left turns to M01 (marker moved to where the frame leaves it) and to the LiDAR stand."""
import sys, math
import numpy as np
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\examples\fll\bioglow\handouts")
import check_routes as cr
q = np.load(r"C:/Users/SD4/AppData/Local/Temp/claude/065951f8ed6d1825/187cb650-dea0-4b26-9401-1819efa327f9/scratchpad/m01_cloud.npy")
occ = cr.field_layers()
Y0, X0 = float(sys.argv[1]) if len(sys.argv) > 1 else 142.0, 190.0
for push in (66,):
    xe = X0 + push * 10
    m01 = occ["m01"].copy()
    c = cr.CELL
    # Clear the marker's start box and put it where the frame front leaves it.
    def box(o, x0, x1, y0, y1, z1, val):
        o[: int(z1 // cr.LAYER) + 1, int((cr.H - y1) / c):int((cr.H - y0) / c) + 1, int(x0 / c):int(x1 / c) + 1] = val
    m01[:, :, : int((xe + 148 + 50) / c)] = False  # keep only the east end: the axles and drone move
    box(m01, 598, 654, 37, 73, 15, False)
    box(m01, xe + 148, xe + 148 + 48, 39, 71, 15, True)
    maps = {"m01": cr.distance_maps({"m01": m01}, []), "stand": cr.distance_maps({"s": occ["m01-stand"]}, [])}
    for back in (0, 3, 5, 6, 7, 8, 10, 12):
        x = xe - back * 10
        out = []
        for name, mp in maps.items():
            g = 1e9
            for k in range(0, 37):
                r = cr.check_run("m01", {"start": {"x": x, "y": Y0, "heading": 5.0 * k, "area": "red"}, "route": []}, {0.0: q}, mp)
                g = min(g, r["gap"])
            out.append(f"{name} {g:.0f} mm")
        print(f"push {push} cm, back {back} cm: " + ", ".join(out))
