import sys
import numpy as np
from PIL import Image
a = np.asarray(Image.open(sys.argv[1]).convert("RGB")).astype(int)
h, w, _ = a.shape
R, G, B = a[..., 0], a[..., 1], a[..., 2]
red = (R > 180) & (G < 90) & (B < 90)
blue = (B > 150) & (R < 90) & (G < 160)
dark = (R + G + B) < 120
y0, y1 = int(h * 0.35), int(h * 0.55)
rc = red[y0:y1].sum(0); bc = blue[y0:y1].sum(0)
print("red line cols", np.argsort(rc)[-5:], rc.max())
print("blue line cols", np.argsort(bc)[-5:], bc.max())
xm = int(w * 0.45)
d = dark[:, xm - 50:xm + 50].mean(1)
print("dark fraction by row (every 20px):")
print([(y, round(float(d[y]), 2)) for y in range(0, h, 40)])
