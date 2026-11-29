import sys, pypdfium2 as pdfium
from PIL import Image, ImageDraw
pdf = pdfium.PdfDocument(sys.argv[1])
pages = [p.render(scale=0.55).to_pil().convert("RGB") for p in pdf]
w, h = pages[0].size
cols = int(sys.argv[3]) if len(sys.argv) > 3 else 4
rows = (len(pages) + cols - 1) // cols
g = Image.new("RGB", (cols * (w + 8), rows * (h + 8)), (120, 120, 120))
for i, p in enumerate(pages):
    g.paste(p, ((i % cols) * (w + 8), (i // cols) * (h + 8)))
g.save(sys.argv[2]); print(len(pages), "pages", w, h)
