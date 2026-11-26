"""Export an assembled TDL model as an LDraw .mpd file.

Each body of each part becomes one type 1 line, so SPIKE motors appear as a housing and an
output hub. Parts are written in statement order with ``0 STEP`` between build steps, and
a comment names the TDL part id above each part.
"""

from __future__ import annotations

from pathlib import Path

from robotbench.ldraw.model import ldraw_line
from robotbench.tdl.assemble import Assembly


def to_mpd(asm: Assembly) -> str:
    name = (asm.name or "model").replace("\n", " ")
    file = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in name).strip("_") or "model"
    lines = [
        f"0 FILE {file}.ldr",
        f"0 {name}",
        f"0 Name: {file}.ldr",
        "0 Author: robotbench",
        "0 !LICENSE Licensed under CC BY 4.0 : see CAreadme.txt",
        "",
    ]
    insts = sorted(asm.placed(), key=lambda i: (i.step, _order(asm, i.id)))
    step = insts[0].step if insts else 0
    for inst in insts:
        if inst.step != step:
            lines.append("0 STEP")
            step = inst.step
        lines.append(f"0 // {inst.id} ({inst.part.name})")
        for color, m, file_ in _bodies(asm, inst):
            lines.append(ldraw_line(color, m, file_))
    lines.append("0 STEP")
    lines.append("0 NOFILE")
    return "\n".join(lines) + "\n"


def _order(asm: Assembly, iid: str) -> int:
    for k, key in enumerate(asm.instances):
        if key == iid:
            return k
    return 0


def _bodies(asm: Assembly, inst):
    from robotbench.ldraw.colors import ColorTable, lookup

    cols = ColorTable(asm.catalog.library.ldconfig) if asm.catalog else None
    for b in inst.part.bodies:
        color = inst.color
        if b.color is not None and cols is not None:
            color = lookup(cols, b.color) or color
        yield color, inst.matrix @ b.matrix, b.ldraw


def write_mpd(asm: Assembly, path: str | Path) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(to_mpd(asm), encoding="utf-8")
    return p
