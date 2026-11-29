import sys, pypdfium2 as pdfium
pdf = pdfium.PdfDocument(sys.argv[1])
print("pages", len(pdf))
for i, page in enumerate(pdf):
    page.render(scale=2.2).to_pil().save(f"{sys.argv[2]}/p{i+1:02d}.png")
