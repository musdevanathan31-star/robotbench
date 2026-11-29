import sys, pypdfium2 as pdfium
pdf = pdfium.PdfDocument(sys.argv[1])
for i in range(len(pdf)):
    t = pdf[i].get_textpage().get_text_range()
    print(f"=== page {i+1} ===")
    print(t)
