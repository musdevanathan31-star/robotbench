"""Load an LDraw model (.ldr or .mpd) as a flat list of part instances.

Submodels are expanded until a reference reaches a part, which becomes one instance with a
world transform and a resolved color. Primitives or subparts referenced straight from a
model are treated as parts. Loose geometry written directly in a model file becomes a
synthetic part named ``<file>#geometry``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import DEFAULT_MAIN, EDGE, MAIN
from robotbench.ldraw.flatten import CABLE_SUBFILES, MeshCache, PartMesh, Resolver
from robotbench.ldraw.library import Kind, Library, decode, default_library, normalize
from robotbench.ldraw.parser import split_mpd


@dataclass
class Instance:
    part: str  # normalized part file name
    color: int
    matrix: np.ndarray  # 4x4, part coordinates to model coordinates (LDU, -Y up)
    step: int  # top-level build step
    path: tuple[str, ...] = ()  # submodel chain from the root


@dataclass
class Model:
    name: str
    instances: list[Instance]
    resolver: Resolver
    meshes: MeshCache
    missing: set[str] = field(default_factory=set)

    def mesh(self, part: str) -> PartMesh:
        return self.meshes.get(part)

    def bbox(self) -> np.ndarray:
        """Axis-aligned bounds of all instances in model coordinates, shape (2, 3)."""
        lo = np.full(3, np.inf)
        hi = np.full(3, -np.inf)
        corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)])
        for inst in self.instances:
            b = self.mesh(inst.part).bbox
            pts = b[0] + corners * (b[1] - b[0])
            w = pts @ inst.matrix[:3, :3].T + inst.matrix[:3, 3]
            lo = np.minimum(lo, w.min(0))
            hi = np.maximum(hi, w.max(0))
        if not np.isfinite(lo).all():
            return np.zeros((2, 3))
        return np.stack([lo, hi])


def _child_color(ref_color: int, parent: int) -> int:
    if ref_color == MAIN:
        return parent
    if ref_color == EDGE:
        return parent  # an edge-colored submodel is drawn in the parent color
    return ref_color


def load_text(
    text: str,
    name: str = "model",
    library: Library | None = None,
    use_disk_cache: bool = True,
    cables: bool = False,
) -> Model:
    files = split_mpd(text)
    root_name = normalize(files[0][0] or name)
    local = {(n or root_name): t for n, t in files}
    lib = library if library is not None else _maybe_default_library()
    resolver = Resolver(lib, local, skip=frozenset() if cables else CABLE_SUBFILES)
    meshes = MeshCache(resolver, use_disk=use_disk_cache)
    instances: list[Instance] = []

    def walk(
        fname: str, m: np.ndarray, color: int, step: int | None, path: tuple[str, ...]
    ) -> None:
        f = resolver.get(fname)
        if f is None:
            return
        if f.tris.size or f.edges.size or f.conds.size:
            geo_name = f"{fname}#geometry"
            if geo_name not in resolver.local:
                resolver.local[geo_name] = "\n".join(
                    line
                    for line in (resolver.text(fname) or "").splitlines()
                    if line.split()[:1] != ["1"]
                )
            instances.append(Instance(geo_name, color, m, step or 0, path))
        for ref in f.refs:
            if normalize(ref.name) in resolver.skip:
                continue
            kind = resolver.kind(ref.name)
            if kind is None:
                resolver.missing.add(ref.name)
                continue
            cm = m @ ref.matrix
            cc = _child_color(ref.color, color)
            st = ref.step if step is None else step
            if kind is Kind.MODEL and ref.name not in path:
                walk(ref.name, cm, cc, st, (*path, ref.name))
            elif kind is not Kind.MODEL:
                instances.append(Instance(ref.name, cc, cm, st, path))

    walk(root_name, np.eye(4), DEFAULT_MAIN, None, ())
    return Model(root_name, instances, resolver, meshes, resolver.missing)


def load(
    path: str | Path,
    library: Library | None = None,
    use_disk_cache: bool = True,
    cables: bool = False,
) -> Model:
    p = Path(path)
    return load_text(decode(p.read_bytes()), p.name, library, use_disk_cache, cables)


def _maybe_default_library() -> Library | None:
    try:
        return default_library()
    except FileNotFoundError:
        return None


def ldraw_line(color: int, matrix: np.ndarray, file: str) -> str:
    """A type 1 LDraw line placing ``file`` with a 4x4 matrix."""
    m = np.where(np.abs(matrix) < 1e-9, 0.0, matrix)
    nums = [m[0, 3], m[1, 3], m[2, 3], *m[0, :3], *m[1, :3], *m[2, :3]]
    text = " ".join(f"{v:.6f}".rstrip("0").rstrip(".") for v in nums)
    return f"1 {color} {text} {file}"


def from_placements(
    items: list[tuple[int, np.ndarray, str]],
    name: str = "model.ldr",
    library: Library | None = None,
    cables: bool = False,
) -> Model:
    """A Model from (color, matrix, LDraw file) triples."""
    text = "\n".join(ldraw_line(c, m, f) for c, m, f in items)
    return load_text(text, name, library=library, cables=cables)
