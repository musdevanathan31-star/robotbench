import sys
from PIL import Image, ImageOps, ImageDraw
src, out, pages = sys.argv[1], sys.argv[2], [int(p) for p in sys.argv[3].split(",")]
ims = []
for p in pages:
    im = Image.open(f"{src}/p{p:02d}.png").convert("RGB")
    im = im.crop((0, 0, im.width, int(im.height * 0.93)))  # drop footer
    bbox = ImageOps.invert(im).getbbox()
    im = im.crop((max(0, bbox[0]-10), max(0, bbox[1]-10), bbox[2]+10, bbox[3]+10))
    ImageDraw.Draw(im).text((5, 5), f"p{p}", fill=(255, 0, 0))
    ims.append(im)
w = sum(i.width for i in ims) + 10 * (len(ims) - 1)
h = max(i.height for i in ims)
m = Image.new("RGB", (w, h), "white")
x = 0
for i in ims:
    m.paste(i, (x, 0)); x += i.width + 10
m.save(out)
print(m.size)
