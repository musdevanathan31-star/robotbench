"""Build-step pages, a parts list, selection coloring and a PDF of the instructions.

A part belongs to the build step of the first statement that connects it. Each step page
shows the model so far, with earlier parts faded so the new ones stand out, and a callout
with the new parts and their counts. The last page is the full parts list.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.model import from_placements
from robotbench.tdl.assemble import Assembly

PAGE = (1600, 1200)
CALLOUT_W = 380
THUMB = (170, 130)


def _rgb(table: ColorTable, code: int) -> tuple[float, float, float]:
    return table.get(code).rgb


def _direct(rgb) -> int:
    r, g, b = (int(round(max(0.0, min(1.0, c)) * 255)) for c in rgb)
    return 0x2000000 | (r << 16) | (g << 8) | b


def faded(table: ColorTable, code: int, amount: float = 0.6) -> int:
    rgb = np.array(_rgb(table, code))
    return _direct(rgb + (1 - rgb) * amount)


def part_steps(asm: Assembly) -> dict[str, int]:
    """Build step of each placed part: the step of the first statement that connects it."""
    step: dict[str, int] = {}
    # Parts of a top-level subassembly ('use') arrive in the step of the use statement,
    # whatever step numbers they had in their own file.
    for prefix in asm.units:
        for iid, inst in asm.instances.items():
            if iid.startswith(prefix):
                step[iid] = inst.step
    marked = any(c.step for c in asm.connections)
    order: dict[str, int] = {}
    for c in asm.connections:
        # Without step markers, every statement is its own step.
        k = c.step if marked else order.setdefault(c.path, len(order))
        for iid in (c.male, c.female):
            step.setdefault(iid, k)
    for inst in asm.placed():
        # A part held only by a 'place' statement arrives in that statement's step.
        step.setdefault(inst.id, inst.place_step or inst.step)
    return step


def _bodies(asm: Assembly, iid: str, color: int | None = None):
    inst = asm.instances[iid]
    table = ColorTable(asm.catalog.library.ldconfig)
    from robotbench.ldraw.colors import lookup

    for b in inst.part.bodies:
        code = inst.color if color is None else color
        if b.color is not None and color is None:
            code = lookup(table, b.color) or code
        yield code, inst.matrix @ b.matrix, b.ldraw


def selection_model(asm: Assembly, selected: set[str], others: str = "#d4d4d4"):
    """A Model with selected parts in their colors and every other part in light gray."""
    gray = 0x2000000 | int(others[1:], 16)
    items = []
    for inst in asm.placed():
        if inst.hidden:
            continue
        items.extend(_bodies(asm, inst.id, None if inst.id in selected else gray))
    return from_placements(items, "selection.ldr", asm.catalog.library)


def step_model(asm: Assembly, upto: int, steps: dict[str, int], fade: bool = True):
    table = ColorTable(asm.catalog.library.ldconfig)
    items = []
    for inst in asm.placed():
        s = steps.get(inst.id, 0)
        if inst.hidden or s > upto:
            continue
        color = None
        if fade and s < upto:
            color = faded(table, inst.color)
        items.extend(_bodies(asm, inst.id, color))
    return from_placements(items, f"step{upto}.ldr", asm.catalog.library)


class Thumbs:
    """Small renders of single parts, cached by (part, color)."""

    def __init__(self, asm: Assembly):
        self.asm = asm
        self.cache: dict[tuple[str, int], object] = {}

    def get(self, part_name: str, color: int):
        from PIL import Image

        from robotbench.render.offscreen import render_model

        key = (part_name, color)
        if key not in self.cache:
            part = self.asm.catalog.get(part_name)
            items = [(color, b.matrix, b.ldraw) for b in part.bodies]
            m = from_placements(items, part_name + ".ldr", self.asm.catalog.library)
            img = render_model(m, view="iso", size=THUMB, supersample=2.0)
            self.cache[key] = Image.fromarray(img[..., :3])
        return self.cache[key]


def _new_parts(asm: Assembly, steps: dict[str, int], k: int) -> Counter:
    return Counter(
        (asm.instances[i].part.name, asm.instances[i].color)
        for i, s in steps.items()
        if s == k and not asm.instances[i].hidden and asm.instances[i].matrix is not None
    )


def step_page(asm: Assembly, k: int, steps: dict[str, int], thumbs: Thumbs, view: str = "iso"):
    from PIL import Image, ImageDraw, ImageFont

    from robotbench.render.offscreen import render_model

    page = Image.new("RGB", PAGE, "white")
    d = ImageDraw.Draw(page)
    big = ImageFont.load_default(72)
    font = ImageFont.load_default(22)
    small = ImageFont.load_default(16)
    d.text((30, 20), str(k + 1), fill=(0, 0, 0), font=big)
    # Callout with the new parts.
    new = _new_parts(asm, steps, k)
    x0, y0 = 20, 130
    d.rounded_rectangle(
        [x0, y0, x0 + CALLOUT_W - 30, PAGE[1] - 30],
        radius=18,
        fill=(236, 240, 244),
        outline=(200, 205, 210),
        width=2,
    )
    y = y0 + 15
    for (name, color), n in sorted(new.items()):
        if y + THUMB[1] > PAGE[1] - 50:
            d.text((x0 + 20, y), "...", fill=(0, 0, 0), font=font)
            break
        th = thumbs.get(name, color)
        page.paste(th, (x0 + 15, y))
        d.text((x0 + 15 + THUMB[0] + 8, y + 40), f"{n}x", fill=(0, 0, 0), font=font)
        d.text((x0 + 15 + THUMB[0] + 8, y + 72), name, fill=(80, 80, 80), font=small)
        y += THUMB[1] + 10
    model = step_model(asm, k, steps)
    img = render_model(model, view=view, size=(PAGE[0] - CALLOUT_W - 20, PAGE[1] - 60))
    page.paste(Image.fromarray(img[..., :3]), (CALLOUT_W, 40))
    return page


def bom_page(asm: Assembly, thumbs: Thumbs, title: str = "Parts"):
    from PIL import Image, ImageDraw, ImageFont

    page = Image.new("RGB", PAGE, "white")
    d = ImageDraw.Draw(page)
    d.text((30, 20), title, fill=(0, 0, 0), font=ImageFont.load_default(40))
    font = ImageFont.load_default(18)
    small = ImageFont.load_default(14)
    counts = Counter((i.part.name, i.color) for i in asm.instances.values() if not i.hidden)
    cols = PAGE[0] // (THUMB[0] + 40)
    for n, ((name, color), cnt) in enumerate(sorted(counts.items())):
        r, c = divmod(n, cols)
        x, y = 20 + c * (THUMB[0] + 40), 90 + r * (THUMB[1] + 50)
        if y + THUMB[1] > PAGE[1]:
            break
        page.paste(thumbs.get(name, color), (x, y))
        d.text((x + 4, y + THUMB[1] + 2), f"{cnt}x", fill=(0, 0, 0), font=font)
        d.text((x + 40, y + THUMB[1] + 5), name, fill=(80, 80, 80), font=small)
    return page


def build_pdf(asm: Assembly, out: str | Path, view: str = "iso") -> Path:
    """Write every build step and the parts list as pages of one PDF."""
    steps = part_steps(asm)
    thumbs = Thumbs(asm)
    pages = [step_page(asm, k, steps, thumbs, view) for k in sorted(set(steps.values()))]
    pages.append(bom_page(asm, thumbs))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    pages[0].save(out, save_all=True, append_images=pages[1:], resolution=150)
    return out
