import sys, pypdfium2 as pdfium
src, out, tag, scale = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
pdf = pdfium.PdfDocument(src)
with open(f"{out}/{tag}.txt", "w", encoding="utf-8") as f:
    for i, page in enumerate(pdf):
        f.write(f"\n===== page {i+1}\n")
        f.write(page.get_textpage().get_text_range())
        page.render(scale=scale).to_pil().save(f"{out}/{tag}_p{i+1:02d}.png")
print(tag, len(pdf))
