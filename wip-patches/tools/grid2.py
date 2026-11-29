import sys
from PIL import Image
out, cols, width, files = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4:]
ims = []
for f in files:
    im = Image.open(f).convert("RGB")
    im = im.resize((width, int(im.height * width / im.width)))
    ims.append(im)
h = max(i.height for i in ims)
rows = (len(ims) + cols - 1) // cols
g = Image.new("RGB", (cols * width, rows * h), "white")
for k, im in enumerate(ims):
    g.paste(im, ((k % cols) * width, (k // cols) * h))
g.save(out)
