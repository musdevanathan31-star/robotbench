import sys, pypdfium2 as pdfium
import numpy as np
from PIL import Image
pdf = pdfium.PdfDocument(sys.argv[1])
im = pdf[1].render(scale=4).to_pil().convert("RGB")
a = np.asarray(im).astype(int)
h, w, _ = a.shape
# The mat is bright; the table border is near-black. Scan the middle row and column.
row = a[h // 2].sum(1); col = a[:, w // 2].sum(1)
def span(v, thr=200):
    idx = np.where(v > thr)[0]
    return idx
r = span(row); c = span(col)
print("size", w, h)
print("row bright runs", r[:5], r[-5:])
print("col bright runs", c[:5], c[-5:])
im.save(sys.argv[2])
