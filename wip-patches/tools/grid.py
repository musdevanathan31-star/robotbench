import sys
from PIL import Image, ImageDraw
out, files = sys.argv[1], sys.argv[2:]
ims = [Image.open(f).convert("RGB") for f in files]
w, h = ims[0].size
cols = 4
rows = (len(ims) + cols - 1) // cols
g = Image.new("RGB", (cols * w, rows * h), "white")
for i, (f, im) in enumerate(zip(files, ims)):
    x, y = (i % cols) * w, (i // cols) * h
    g.paste(im, (x, y))
    ImageDraw.Draw(g).text((x + 8, y + 8), f.split("/")[-1].split("\\")[-1][:-4], fill=(200, 0, 0))
g.save(out)
