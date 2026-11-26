"""Flatten LDraw parts into single meshes, and cache them as .npz files.

A part is flattened in its own coordinates with color 16 kept as a slot, so one cached mesh
serves every color of the part. Faces are oriented by the BFC rules: a face is wound
counter-clockwise when seen from outside if every file on its path is certified, and is
marked two-sided otherwise.

Color codes in a flattened mesh: 16 is the main color, 24 is the edge color of the main
color, ``-(c + 1)`` is the edge color of fixed color c, and any other value is a fixed color.
"""

from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass, field

import numpy as np

from robotbench.ldraw.colors import EDGE, MAIN
from robotbench.ldraw.library import Kind, Library, normalize
from robotbench.ldraw.parser import LDrawFile, parse
from robotbench.paths import mesh_cache_dir

MESH_VERSION = 3
SMOOTH_ANGLE_DEG = 30.0
WELD_TOLERANCE = 1e-3  # LDU
# Cables on Powered Up and SPIKE electronics: the coiled cable, and the ribbon segment that
# Studio and other editors repeat hundreds of times to draw a routed cable. Hidden until
# cable routing exists.
CABLE_SUBFILES = frozenset({"u9218c01.dat", "u9218.dat"})


@dataclass
class Geom:
    """Raw flattened geometry, before welding."""

    tris: np.ndarray  # (T, 3, 3) float64
    tri_colors: np.ndarray  # (T,) int32
    two_sided: np.ndarray  # (T,) bool
    edges: np.ndarray  # (E, 2, 3)
    edge_colors: np.ndarray
    conds: np.ndarray  # (C, 4, 3)
    cond_colors: np.ndarray

    @staticmethod
    def empty() -> Geom:
        return Geom(
            np.zeros((0, 3, 3)),
            np.zeros(0, np.int32),
            np.zeros(0, bool),
            np.zeros((0, 2, 3)),
            np.zeros(0, np.int32),
            np.zeros((0, 4, 3)),
            np.zeros(0, np.int32),
        )

    @staticmethod
    def concat(items: list[Geom]) -> Geom:
        if not items:
            return Geom.empty()
        if len(items) == 1:
            return items[0]
        return Geom(
            *(
                np.concatenate([getattr(g, f) for g in items])
                for f in (
                    "tris",
                    "tri_colors",
                    "two_sided",
                    "edges",
                    "edge_colors",
                    "conds",
                    "cond_colors",
                )
            )
        )


def _sub_color(codes: np.ndarray, color: int) -> np.ndarray:
    """Replace slots 16 and 24 in codes with what they mean under a reference of ``color``."""
    if color == MAIN or codes.size == 0:
        return codes
    # A subfile drawn in an edge color uses that edge color for both its 16 and its 24.
    edge = color if color == EDGE or color < 0 else -(color + 1)
    out = np.where(codes == MAIN, color, codes)
    return np.where(codes == EDGE, edge, out).astype(np.int32)


def _transform(g: Geom, m: np.ndarray, color: int, invert: bool, parent_certified: bool) -> Geom:
    rot, trans = m[:3, :3], m[:3, 3]
    tris = g.tris @ rot.T + trans
    if invert:
        tris = tris[:, ::-1]
    two_sided = g.two_sided if parent_certified else np.ones_like(g.two_sided)
    return Geom(
        tris,
        _sub_color(g.tri_colors, color),
        two_sided,
        g.edges @ rot.T + trans,
        _sub_color(g.edge_colors, color),
        g.conds @ rot.T + trans,
        _sub_color(g.cond_colors, color),
    )


class Resolver:
    """Finds and parses LDraw files, with in-file (.mpd) definitions taking priority."""

    def __init__(
        self,
        library: Library | None,
        local: dict[str, str] | None = None,
        skip: frozenset[str] = CABLE_SUBFILES,
    ):
        self.library = library
        self.skip = frozenset(normalize(n) for n in skip)
        self.local = {normalize(k): v for k, v in (local or {}).items()}
        self._parsed: dict[str, LDrawFile | None] = {}
        self._kinds: dict[str, Kind | None] = {}
        self._geom: dict[str, Geom] = {}
        self.missing: set[str] = set()

    def kind(self, name: str) -> Kind | None:
        name = normalize(name)
        if name not in self._kinds:
            lib_entry = self.library.find(name) if self.library is not None else None
            if name in self.local and lib_entry is not None and lib_entry.kind is not Kind.MODEL:
                # A bundle that embeds copies of library parts and primitives: trust the
                # library's kind, since the copies often lose their headers.
                self._kinds[name] = lib_entry.kind
            elif name in self.local:
                f = self.get(name)
                self._kinds[name] = Kind.PART if self._local_is_part(f) else Kind.MODEL
            elif lib_entry is not None:
                self._kinds[name] = lib_entry.kind
            else:
                self._kinds[name] = None
        return self._kinds[name]

    def _local_is_part(self, f: LDrawFile | None) -> bool:
        """Whether a file embedded in an MPD is a part definition rather than a submodel.

        OMR files mark embedded parts with an !LDRAW_ORG Part header. Studio and LDCad
        exports often leave the header out, so a file that draws with primitives or
        subparts directly, or has its own triangles and references no library part, also
        counts as a part. Submodels reference parts and other submodels only.
        """
        if f is None:
            return False
        if f.is_part:
            return True
        lib_kinds = set()
        for ref in f.refs:
            rn = normalize(ref.name)
            if rn in self.local:
                continue
            if self.library is not None and (e := self.library.find(rn)) is not None:
                lib_kinds.add(e.kind)
        if lib_kinds & {Kind.PRIMITIVE, Kind.SUBPART}:
            return True
        return bool(f.tris.size) and Kind.PART not in lib_kinds and not any(
            normalize(r.name) in self.local for r in f.refs
        )

    def text(self, name: str) -> str | None:
        name = normalize(name)
        if name in self.local:
            return self.local[name]
        if self.library is not None and (e := self.library.find(name)) is not None:
            return self.library.read(e)
        return None

    def get(self, name: str) -> LDrawFile | None:
        name = normalize(name)
        if name not in self._parsed:
            text = self.text(name)
            self._parsed[name] = parse(text, name) if text is not None else None
            if text is None:
                self.missing.add(name)
        return self._parsed[name]

    def is_local(self, name: str) -> bool:
        return normalize(name) in self.local

    def geom(self, name: str, _stack: frozenset[str] = frozenset()) -> Geom:
        """Flattened geometry of a file in its own coordinates, color slots kept."""
        name = normalize(name)
        if name in self._geom:
            return self._geom[name]
        f = self.get(name)
        if f is None or name in _stack:
            return Geom.empty()
        tris = f.tris.copy()
        cw = ~f.tri_ccw
        tris[cw] = tris[cw][:, ::-1]
        pieces = [
            Geom(
                tris,
                f.tri_colors,
                np.full(len(tris), not f.certified),
                f.edges,
                f.edge_colors,
                f.conds,
                f.cond_colors,
            )
        ]
        stack = _stack | {name}
        for ref in f.refs:
            if ref.name in self.skip:
                continue
            child = self.geom(ref.name, stack)
            if child.tris.size == 0 and child.edges.size == 0 and child.conds.size == 0:
                continue
            invert = (np.linalg.det(ref.matrix[:3, :3]) < 0) ^ ref.invert
            pieces.append(_transform(child, ref.matrix, ref.color, bool(invert), f.certified))
        g = Geom.concat(pieces)
        # Keep primitives and subparts in memory, since many parts share them.
        if self.kind(name) in (Kind.PRIMITIVE, Kind.SUBPART):
            self._geom[name] = g
        return g


@dataclass
class PartMesh:
    """A welded, smoothed part mesh ready for rendering, sorted by color code."""

    name: str
    positions: np.ndarray  # (V, 3) float32
    normals: np.ndarray  # (V, 3) float32
    indices: np.ndarray  # (T, 3) uint32, grouped by color
    groups: list[tuple[int, int, int, bool]]  # (color code, first tri, tri count, two-sided)
    edges: np.ndarray  # (E, 2, 3) float32
    edge_colors: np.ndarray
    conds: np.ndarray  # (C, 4, 3) float32
    cond_colors: np.ndarray
    bbox: np.ndarray = field(default_factory=lambda: np.zeros((2, 3)))

    @property
    def triangle_count(self) -> int:
        return len(self.indices)


def smooth_normals(tris: np.ndarray, angle_deg: float = SMOOTH_ANGLE_DEG):
    """Weld corners by position and average normals of faces that meet within angle_deg.

    Returns per-corner normals (T, 3, 3) and the welded vertex id of each corner (T, 3).
    """
    t = len(tris)
    if t == 0:
        return np.zeros((0, 3, 3)), np.zeros((0, 3), np.int64)
    fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])  # area-weighted
    length = np.linalg.norm(fn, axis=1, keepdims=True)
    unit = np.divide(fn, length, out=np.zeros_like(fn), where=length > 1e-12)

    keys = np.round(tris.reshape(-1, 3) / WELD_TOLERANCE).astype(np.int64)
    _, vid = np.unique(keys, axis=0, return_inverse=True)
    vid = vid.ravel()
    order = np.argsort(vid, kind="stable")
    sorted_vid = vid[order]
    starts = np.flatnonzero(np.r_[True, sorted_vid[1:] != sorted_vid[:-1]])
    sizes = np.diff(np.r_[starts, len(order)])
    corner_face = order // 3
    # All pairs (i, j) of corners that share a welded vertex.
    size_per = np.repeat(sizes, sizes)
    start_per = np.repeat(starts, sizes)
    pair_i = np.repeat(np.arange(len(order)), size_per)
    offs = np.arange(len(pair_i)) - np.repeat(np.cumsum(size_per) - size_per, size_per)
    pair_j = np.repeat(start_per, size_per) + offs
    fi, fj = corner_face[pair_i], corner_face[pair_j]
    ok = np.einsum("ij,ij->i", unit[fi], unit[fj]) >= np.cos(np.radians(angle_deg))
    acc = np.zeros((len(order), 3))
    np.add.at(acc, pair_i[ok], fn[fj[ok]])
    normals = np.zeros((t * 3, 3))
    normals[order] = acc
    n = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, n, out=np.repeat(unit, 3, axis=0), where=n > 1e-12)
    return normals.reshape(t, 3, 3), vid.reshape(t, 3)


def build_mesh(name: str, g: Geom) -> PartMesh:
    tris = g.tris
    keep = np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1) > 1e-9
    tris, colors, two = tris[keep], g.tri_colors[keep], g.two_sided[keep]
    order = np.lexsort((two, colors))
    tris, colors, two = tris[order], colors[order], two[order]
    normals, _ = smooth_normals(tris)
    # Deduplicate (position, normal) pairs into an indexed mesh.
    corners = np.concatenate([tris.reshape(-1, 3), normals.reshape(-1, 3)], axis=1)
    q = np.round(corners * np.array([1e3] * 3 + [1e4] * 3)).astype(np.int64)
    _, first, inverse = np.unique(q, axis=0, return_index=True, return_inverse=True)
    positions = corners[first, :3].astype(np.float32)
    nrm = corners[first, 3:].astype(np.float32)
    indices = inverse.ravel().reshape(-1, 3).astype(np.uint32)
    groups: list[tuple[int, int, int, bool]] = []
    if len(colors):
        key = colors.astype(np.int64) * 2 + two
        cut = np.flatnonzero(np.r_[True, key[1:] != key[:-1]])
        counts = np.diff(np.r_[cut, len(key)])
        groups = [
            (int(colors[s]), int(s), int(c), bool(two[s])) for s, c in zip(cut, counts, strict=True)
        ]
    allpts = np.concatenate([tris.reshape(-1, 3), g.edges.reshape(-1, 3)])
    bbox = np.stack([allpts.min(0), allpts.max(0)]) if len(allpts) else np.zeros((2, 3))
    return PartMesh(
        name,
        positions,
        nrm,
        indices,
        groups,
        g.edges.astype(np.float32),
        g.edge_colors,
        g.conds.astype(np.float32),
        g.cond_colors,
        bbox,
    )


def _cache_path(name: str, stamp: str, skip: frozenset[str]) -> str:
    key = f"{MESH_VERSION}|{stamp}|{name}|{','.join(sorted(skip))}"
    h = hashlib.sha1(key.encode()).hexdigest()[:16]
    safe = "".join(ch if ch.isalnum() or ch in "-_." else "_" for ch in name)[:60]
    return str(mesh_cache_dir() / f"{safe}-{h}.npz")


def save_mesh(path: str, m: PartMesh) -> None:
    # Write to a temporary file and rename it, so parallel processes never read half a file.
    g = np.array([list(x) for x in m.groups], np.int64).reshape(-1, 4)
    tmp = f"{path}.{os.getpid()}.tmp.npz"
    np.savez_compressed(
        tmp,
        positions=m.positions,
        normals=m.normals,
        indices=m.indices,
        groups=g,
        edges=m.edges,
        edge_colors=m.edge_colors,
        conds=m.conds,
        cond_colors=m.cond_colors,
        bbox=m.bbox,
    )
    os.replace(tmp, path)


def load_mesh(path: str, name: str) -> PartMesh:
    with np.load(path) as d:
        groups = [(int(a), int(b), int(c), bool(e)) for a, b, c, e in d["groups"]]
        return PartMesh(
            name,
            d["positions"],
            d["normals"],
            d["indices"],
            groups,
            d["edges"],
            d["edge_colors"],
            d["conds"],
            d["cond_colors"],
            d["bbox"],
        )


class MeshCache:
    """Part meshes by name, from memory, then the .npz cache, then flattening."""

    def __init__(self, resolver: Resolver, use_disk: bool = True):
        self.resolver = resolver
        self.use_disk = use_disk
        self.meshes: dict[str, PartMesh] = {}
        self.flattened = 0
        self.loaded = 0

    def _disk_path(self, name: str) -> str | None:
        # Parts defined inside an .mpd file may pull in other local subfiles, so only
        # library parts go to the disk cache.
        lib = self.resolver.library
        if not self.use_disk or lib is None or self.resolver.is_local(name):
            return None
        return _cache_path(name, lib.stamp, self.resolver.skip)

    def get(self, name: str) -> PartMesh:
        name = normalize(name)
        m = self.meshes.get(name)
        if m is not None:
            return m
        path = self._disk_path(name)
        try:
            if path and os.path.exists(path):
                m = load_mesh(path, name)
                self.loaded += 1
        except (OSError, ValueError, KeyError):
            m = None
        if m is None:
            m = build_mesh(name, self.resolver.geom(name))
            self.flattened += 1
            if path:
                save_mesh(path, m)
        self.meshes[name] = m
        return m
