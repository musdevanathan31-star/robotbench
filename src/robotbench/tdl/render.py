"""Render and export assembled TDL models."""

from __future__ import annotations

from pathlib import Path

from robotbench.ldraw.model import Model, from_placements
from robotbench.tdl.assemble import Assembly


def to_model(asm: Assembly, cables: bool = False) -> Model:
    lib = asm.catalog.library if asm.catalog else None
    return from_placements(asm.placements(), (asm.name or "model") + ".ldr", lib, cables)


def is_tdl(path: str | Path) -> bool:
    name = str(path).lower()
    return name.endswith((".tdl.yaml", ".tdl.yml", ".tdl"))
