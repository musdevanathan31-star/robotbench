"""Run a word-block program from a file: .llsp3 (word blocks or Python) or the text form."""

from __future__ import annotations

from pathlib import Path

from robotbench.spike.blocks.interp import run_program
from robotbench.spike.blocks.model import Program, python_source, read_llsp3
from robotbench.spike.blocks.text import parse
from robotbench.spike.hub import VirtualHub


def load_program(path: str | Path) -> Program | str:
    """A word-block Program, or the source text of a SPIKE Python project."""
    p = Path(path)
    if p.suffix.lower() in (".llsp3", ".llsp"):
        src = python_source(p)
        if src is not None:
            return src
        return read_llsp3(p)
    return parse(p.read_text(encoding="utf-8"), p.stem)


def run_blocks_file(path: str | Path, hub: VirtualHub, seconds: float = 60.0) -> VirtualHub:
    prog = load_program(path)
    if isinstance(prog, str):
        from robotbench.spike.runner import run_program as run_python

        return run_python(prog, hub, str(path), seconds)
    run_program(prog, hub, seconds)
    return hub
