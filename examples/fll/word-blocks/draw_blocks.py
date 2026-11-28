"""Draw SPIKE word-block programs as Scratch-style SVG (used by arm_drive_programs.py and gyro_example.py)."""
import html
from PIL import ImageFont

FONT = ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 15)
FS = 15

COL = {  # fill, border
    "events": ("#FFBF00", "#CC9900"),
    "motors": ("#0090F5", "#0073C4"),
    "movement": ("#FF4CCD", "#D63DAB"),
    "control": ("#FFAB19", "#CF8B17"),
    "operators": ("#59C059", "#389438"),
    "sensors": ("#2CB5E9", "#1E8FBA"),
    "myblocks": ("#FF6680", "#E0465F"),
}
TEXT_DARK = {"events", "control"}
REPORTER_CAT = {"rep": "motors", "sens": "sensors", "op": "operators", "fn": "operators", "param": "myblocks"}
GAP = 8


def esc(s):
    return html.escape(s, quote=False)


def tw(s):
    return FONT.getlength(s)


def seg_w(s):
    if isinstance(s, str):
        return tw(s)
    k = s[0]
    if k == "num":
        return max(tw(s[1]) + 20, 34)
    if k in ("drop", "port"):
        return tw(s[1]) + 34
    if k == "param":
        return tw(s[1]) + 24
    if k in ("rep", "sens"):
        return sum(seg_w(x) for x in s[1]) + GAP * (len(s[1]) - 1) + 28
    if k == "op":
        return seg_w(s[1]) + tw(s[2]) + seg_w(s[3]) + 2 * GAP + 24
    if k == "fn":
        return seg_w(("drop", s[1])) + tw("of") + seg_w(s[2]) + 2 * GAP + 24
    if k == "cmp":
        return seg_w(s[1]) + tw(s[2]) + seg_w(s[3]) + 2 * GAP + 40
    raise ValueError(k)


def seg_h(s):
    if isinstance(s, str):
        return 20
    k = s[0]
    if k in ("num", "drop", "port", "param"):
        return 26
    if k in ("rep", "sens"):
        return max(32, max(seg_h(x) for x in s[1]) + 6)
    if k == "op":
        return max(32, seg_h(s[1]) + 6, seg_h(s[3]) + 6)
    if k == "fn":
        return max(32, seg_h(s[2]) + 6)
    if k == "cmp":
        return max(40, seg_h(s[1]) + 8, seg_h(s[3]) + 8)
    raise ValueError(k)


def oval(x, cy, w, h, fill, edge, out):
    out.append(f'<rect x="{x:.1f}" y="{cy - h/2:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{h/2:.1f}" fill="{fill}" stroke="{edge}"/>')


def text(x, cy, s, fill, out, anchor=None):
    a = f' text-anchor="{anchor}"' if anchor else ""
    out.append(f'<text x="{x:.1f}" y="{cy + 5:.1f}" fill="{fill}"{a}>{esc(s)}</text>')


def draw_seg(s, x, cy, cat, out):
    fill, edge = COL[cat]
    txt = "#222" if cat in TEXT_DARK else "#fff"
    w = seg_w(s)
    if isinstance(s, str):
        text(x, cy, s, txt, out)
        return w
    k = s[0]
    if k == "num":
        oval(x, cy, w, 26, "#fff", edge, out)
        text(x + w / 2, cy, s[1], "#333", out, "middle")
    elif k in ("drop", "port"):
        h = 26
        rx = 13 if k == "drop" else 6
        bg = "#fff" if k == "drop" else edge
        fg = "#333" if k == "drop" else "#fff"
        out.append(f'<rect x="{x:.1f}" y="{cy - h/2:.1f}" width="{w:.1f}" height="{h}" rx="{rx}" fill="{bg}" stroke="{edge}"/>')
        text(x + 10, cy, s[1], fg, out)
        ax = x + w - 16
        out.append(f'<path d="M{ax - 4:.1f} {cy - 2:.1f} l4 4 l4 -4" fill="none" stroke="{fg}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/>')
    elif k == "param":
        f2, e2 = COL["myblocks"]
        oval(x, cy, w, 26, f2, e2, out)
        text(x + w / 2, cy, s[1], "#fff", out, "middle")
    elif k in ("rep", "sens", "op", "fn"):
        rc = REPORTER_CAT[k]
        f2, e2 = COL[rc]
        h = seg_h(s)
        oval(x, cy, w, h, f2, e2, out)
        xx = x + 12 if k in ("op", "fn") else x + 14
        if k in ("rep", "sens"):
            for sub in s[1]:
                xx += draw_seg(sub, xx, cy, rc, out) + GAP
        elif k == "op":
            xx += draw_seg(s[1], xx, cy, rc, out) + GAP
            xx += draw_seg(s[2], xx, cy, rc, out) + GAP
            draw_seg(s[3], xx, cy, rc, out)
        else:
            xx += draw_seg(("drop", s[1]), xx, cy, rc, out) + GAP
            xx += draw_seg("of", xx, cy, rc, out) + GAP
            draw_seg(s[2], xx, cy, rc, out)
    elif k == "cmp":
        h = seg_h(s)
        of, oe = COL["operators"]
        p = h / 2
        out.append(
            f'<path d="M{x:.1f} {cy:.1f} L{x + p:.1f} {cy - p:.1f} H{x + w - p:.1f} L{x + w:.1f} {cy:.1f} '
            f'L{x + w - p:.1f} {cy + p:.1f} H{x + p:.1f} Z" fill="{of}" stroke="{oe}"/>')
        xx = x + 20
        xx += draw_seg(s[1], xx, cy, "operators", out) + GAP
        xx += draw_seg(s[2], xx, cy, "operators", out) + GAP
        draw_seg(s[3], xx, cy, "operators", out)
    return w


NOTCH = "c2 0 3 1 4 2 l4 4 c1 1 2 2 4 2 h12 c2 0 3 -1 4 -2 l4 -4 c1 -1 2 -2 4 -2"
NOTCH_BACK = "c-2 0 -3 1 -4 2 l-4 4 c-1 1 -2 2 -4 2 h-12 c-2 0 -3 -1 -4 -2 l-4 -4 c-1 -1 -2 -2 -4 -2"
R = 4
ARM = 16


def top_edge(x, y, w, kind):
    if kind == "hat":
        return f"M{x} {y} c25 -22 71 -29 110 -20 c20 5 30 12 40 20 H{x + w - R} a{R} {R} 0 0 1 {R} {R}"
    if kind == "define":
        return f"M{x} {y + 20} a20 20 0 0 1 20 -20 H{x + w - 20} a20 20 0 0 1 20 20"
    return f"M{x} {y + R} a{R} {R} 0 0 1 {R} -{R} H{x + 12} {NOTCH} H{x + w - R} a{R} {R} 0 0 1 {R} {R}"


def bottom_edge(x, y, w, h):
    return (f" V{y + h - R} a{R} {R} 0 0 1 -{R} {R} H{x + 48} {NOTCH_BACK} "
            f"H{x + R} a{R} {R} 0 0 1 -{R} -{R} Z")


def row_h(segs, minimum=48):
    return max(minimum, max(seg_h(s) for s in segs) + 16)


def row_w(segs, minimum=80):
    return max(minimum, 16 + sum(seg_w(s) for s in segs) + GAP * (len(segs) - 1) + 16)


def draw_row(segs, x0, cy, cat, out):
    x = x0 + 16
    for s in segs:
        x += draw_seg(s, x, cy, cat, out) + GAP


def draw_note(note, x, cy, out):
    out.append(f'<text x="{x:.1f}" y="{cy + 5:.1f}" fill="#555" font-weight="normal" font-size="14">{esc(note)}</text>')
    return tw(note)


def draw_stack(blocks, x0, y, out):
    maxx = x0
    for b in blocks:
        kind = b[0]
        if kind in ("C", "CE"):
            cat, segs = b[1], b[2]
            mouths = [b[3]] + ([b[4]] if kind == "CE" else [])
            note = b[5] if kind == "CE" else (b[4] if len(b) > 4 else None)
            fill, edge = COL[cat]
            w = row_w(segs, 160)
            inner_out = []
            hh = row_h(segs)
            arm_ys = [(y, hh, segs)]
            yy = y + hh
            mouth_spans = []
            for i, m in enumerate(mouths):
                ystart = yy
                yend, mx = draw_stack(m, x0 + ARM, yy, inner_out) if m else (yy + 24, x0)
                maxx = max(maxx, mx)
                yy = max(yend, ystart + 24)
                mouth_spans.append((ystart, yy))
                if i + 1 < len(mouths):
                    arm_ys.append((yy, 40, ["else"]))
                    yy += 40
            p = top_edge(x0, y, w, "stack")
            for (ma, mb) in mouth_spans:
                p += (f" V{ma - R} a{R} {R} 0 0 1 -{R} {R} H{x0 + ARM + 48} {NOTCH_BACK} H{x0 + ARM} "
                      f"V{mb} H{x0 + ARM + 12} {NOTCH} H{x0 + w - R} a{R} {R} 0 0 1 {R} {R}")
            p += bottom_edge(x0, yy, w, 24)
            out.append(f'<path d="{p}" fill="{fill}" stroke="{edge}" stroke-width="1"/>')
            for ay, ah, asegs in arm_ys:
                draw_row(asegs, x0, ay + ah / 2, cat, out)
            out.extend(inner_out)
            right = x0 + w
            if note:
                right += 18 + draw_note(note, x0 + w + 18, y + hh / 2, out)
            maxx = max(maxx, right)
            y = yy + 24
        else:
            shape = "hat" if kind == "events" else ("define" if kind == "define" else "stack")
            cat = "myblocks" if kind == "define" else kind
            segs = b[1]
            note = b[2] if len(b) > 2 else None
            fill, edge = COL[cat]
            h = row_h(segs, 64 if shape == "define" else 48)
            w = row_w(segs, 170 if shape == "hat" else 80)
            p = top_edge(x0, y, w, shape) + bottom_edge(x0, y, w, h)
            out.append(f'<path d="{p}" fill="{fill}" stroke="{edge}" stroke-width="1"/>')
            cy = y + h / 2 + (4 if shape == "define" else 0)
            draw_row(segs, x0, cy, cat, out)
            right = x0 + w
            if note:
                right += 18 + draw_note(note, x0 + w + 18, cy, out)
            maxx = max(maxx, right)
            y += h
    return y, maxx


def program(blocks):
    out = []
    yend, maxx = draw_stack(blocks, 10, 34, out)
    W, H = maxx + 20, yend + 20
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}" viewBox="0 0 {W:.0f} {H:.0f}" '
            f'font-family="Arial, Helvetica, sans-serif" font-weight="bold" font-size="{FS}">'
            + "".join(out) + "</svg>")


YAW = ("sens", [("drop", "yaw"), "angle"])
REL = lambda p: ("rep", [("port", p), "relative position"])
CORR = ("op", YAW, "*", ("num", "2"))
