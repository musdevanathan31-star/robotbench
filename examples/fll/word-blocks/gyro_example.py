"""Draw gyro_example.png: a test program for gyro straight, with the dragged-in inputs ringed.

Run: python gyro_example.py [output folder, default ./out]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import draw_blocks as B  # noqa: E402

_w, _h, _d = B.seg_w, B.seg_h, B.draw_seg


def seg_w(s):
    return _w(s[1]) if isinstance(s, tuple) and s[0] == "hl" else _w(s)


def seg_h(s):
    return _h(s[1]) if isinstance(s, tuple) and s[0] == "hl" else _h(s)


def draw_seg(s, x, cy, cat, out):
    if isinstance(s, tuple) and s[0] == "hl":
        w = _d(s[1], x, cy, cat, out)
        h = _h(s[1])
        out.append(f'<rect x="{x - 4:.1f}" y="{cy - h/2 - 4:.1f}" width="{w + 8:.1f}" height="{h + 8:.1f}" '
                   f'rx="{h/2 + 4:.1f}" fill="none" stroke="#FFE200" stroke-width="4"/>')
        return w
    return _d(s, x, cy, cat, out)


B.seg_w, B.seg_h, B.draw_seg = seg_w, seg_h, draw_seg

HL = lambda s: ("hl", s)
P = lambda n: HL(("param", n))
CORR = B.CORR
REL = B.REL

TEST = [
    ("events", ["when program starts"]),
    ("movement", ["set movement motors to", ("drop", "A+E")], "always first, the app's default pair is A+B"),
    ("movement", ["set movement stop to", ("drop", "brake")]),
    ("myblocks", ["gyro straight", HL(("num", "20")), "cm at", HL(("num", "-30")), "%"],
     "two number slots, filled with 20 and -30"),
]

DEFINE = [
    ("define", ["define gyro straight", P("distance"), "cm at", P("speed"), "%"],
     "distance and speed are number inputs"),
    ("sensors", ["set yaw angle to", ("num", "0")]),
    ("motors", [("port", "A"), "set relative position to", ("num", "0")]),
    ("C", "control", ["repeat until", ("cmp", ("fn", "abs", REL("A")), ">", ("op", P("distance"), "*", ("num", "13")))], [
        ("movement", ["start moving at", ("op", P("speed"), "-", CORR), "%",
                      ("op", P("speed"), "+", CORR), "% speed"]),
    ], "drag distance here from the define block"),
    ("movement", ["stop moving"]),
]

STEPS = [
    "Make the My Block with the Make a Block button in My Blocks. Add an input (number) and name it "
    "distance, add the label cm at, add an input (number) and name it speed, then add the label %.",
    "The red distance and speed ovals ringed in yellow are dragged out of the define block and dropped "
    "into the slots. Typing the word speed into a white slot gives 0, and the robot sits still.",
    "On the mat this program backs the robot up 20 cm. Use a positive speed to drive forward.",
]

CSS = """
body { font-family: Arial, Helvetica, sans-serif; color: #111; background: #fff; margin: 24px; font-size: 15px; line-height: 1.45; width: 1080px; }
h2 { font-size: 20px; margin: 18px 0 8px; }
ol { margin: 6px 0 0 20px; padding: 0; }
li { margin-bottom: 6px; }
"""

if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "out"
    out.mkdir(parents=True, exist_ok=True)
    page = out / "gyro_example.html"
    steps = "".join(f"<li>{B.esc(s)}</li>" for s in STEPS)
    page.write_text(
        f"<!doctype html><html><head><meta charset='utf-8'><title>Gyro straight example</title><style>{CSS}</style></head><body>"
        f"<h2>Test program</h2>{B.program(TEST)}"
        f"<h2>My Block gyro straight, in the same project</h2>{B.program(DEFINE)}"
        f"<ol>{steps}</ol></body></html>", encoding="utf-8")
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        b = p.chromium.launch()
        pg = b.new_page(viewport={"width": 1130, "height": 800}, device_scale_factor=2)
        pg.goto(page.resolve().as_uri())
        pg.screenshot(path=str(out / "gyro_example.png"), full_page=True)
        b.close()
    print(out / "gyro_example.png")
