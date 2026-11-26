"""Place a TDL document and describe the result as a scene for the browser.

A scene is a list of instances. Each instance is one body of one placed part, with the
mesh key from ``meshes.mesh_key`` and a 4x4 matrix in glTF axes and meters, written
column-major as 16 numbers, the order three.js ``Matrix4.fromArray`` reads.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.export.gltf import gltf_matrix
from robotbench.ldraw.colors import ColorTable, lookup
from robotbench.studio.meshes import MeshStore
from robotbench.tdl.diagnostics import Diagnostic

# Placement shares the catalog's caches and the loop solver's saved solutions, so one
# placement runs at a time in the process.
PLACE_LOCK = threading.Lock()


@dataclass
class Placement:
    instances: list[dict] = field(default_factory=list)
    diagnostics: list[dict] = field(default_factory=list)
    errors: int = 0
    warnings: int = 0
    seconds: float = 0.0
    parts: int = 0
    name: str = ""
    # The placed Assembly, for the builder's checks and connector lists. Not sent.
    assembly: object = field(default=None, repr=False, compare=False)

    @property
    def ok(self) -> bool:
        return self.errors == 0

    def matrices(self) -> dict[str, list[float]]:
        return {i["id"]: i["m"] for i in self.instances}

    def layout(self) -> dict[str, str]:
        """Instance id to mesh key. Two placements with the same layout differ only in
        their matrices, so the browser needs transforms and nothing else."""
        return {i["id"]: i["mesh"] for i in self.instances}


def _diag(d: Diagnostic) -> dict:
    out = d.to_dict()
    out["severity"] = d.severity
    return out


def place_text(text: str, source: Path, catalog, meshes: MeshStore) -> Placement:
    """Parse and place ``text`` as if it were the file ``source``. Imports resolve from
    ``source``'s folder."""
    from robotbench.tdl.assemble import build
    from robotbench.tdl.parse import parse_text

    t0 = time.perf_counter()
    with PLACE_LOCK:
        doc, diags = parse_text(text, str(source))
        asm = build(doc, catalog, diags)
    res = Placement(name=asm.name or source.stem, assembly=asm)
    res.diagnostics = [_diag(d) for d in asm.diagnostics]
    res.errors = sum(d.severity == "error" for d in asm.diagnostics)
    res.warnings = len(asm.diagnostics) - res.errors
    table = ColorTable(catalog.library.ldconfig)
    placed = asm.placed()
    res.parts = len(placed)
    for inst in placed:
        if inst.hidden:
            continue
        for body in inst.part.bodies:
            color = inst.color
            if body.color is not None:
                color = lookup(table, body.color) or color
            m = gltf_matrix(inst.matrix @ body.matrix)
            res.instances.append(
                {
                    "id": inst.id if body.name == "main" else f"{inst.id}.{body.name}",
                    "part": inst.part.name,
                    "ldraw": body.ldraw,
                    "color": int(color),
                    "mesh": meshes.register(body.ldraw, color),
                    "m": _round(m),
                }
            )
    res.seconds = time.perf_counter() - t0
    return res


def _round(m: np.ndarray) -> list[float]:
    # Column-major, 6 decimals: a micrometer in meters, well under what the eye sees.
    return [round(float(v), 6) for v in m.T.ravel()]
