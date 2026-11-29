import sys, pypdfium2 as pdfium
pdf = pdfium.PdfDocument(sys.argv[1])
page = pdf[int(sys.argv[2]) - 1]
scale = float(sys.argv[3])
im = page.render(scale=scale).to_pil()
fx0, fy0, fx1, fy1 = (float(v) for v in sys.argv[4].split(","))
w, h = im.size
im.crop((int(fx0*w), int(fy0*h), int(fx1*w), int(fy1*h))).save(sys.argv[5])
print(im.size)
