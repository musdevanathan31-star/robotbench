"""Crop the mat (between the red and blue edge lines) out of a rendered page and report its size."""
import sys
import numpy as np
from PIL import Image
im = Image.open(sys.argv[1]).convert("RGB")
a = np.asarray(im).astype(int)
h, w, _ = a.shape
R, G, B = a[..., 0], a[..., 1], a[..., 2]
red = (R > 180) & (G < 90) & (B < 90)
blue = (B > 150) & (R < 90) & (G < 160)
dark = (R + G + B) < 150
ys = slice(int(h * 0.3), int(h * 0.6))
x0 = int(np.argmax(red[ys].sum(0)))
x1 = int(np.argmax(blue[ys].sum(0)))
xm = (x0 + x1) // 2
dcol = dark[:, xm - 40:xm + 40].mean(1) > 0.9
# mat rows: the longest run of non-dark rows around the middle
mid = h // 2
y0 = mid
while y0 > 0 and not dcol[y0 - 1]:
    y0 -= 1
y1 = mid
while y1 < h - 1 and not dcol[y1 + 1]:
    y1 += 1
print("mat box", x0, y0, x1, y1, "size", x1 - x0, y1 - y0, "aspect", round((x1 - x0) / (y1 - y0), 3))
im.crop((x0, y0, x1 + 1, y1 + 1)).save(sys.argv[2])
