"""Collision shapes for rigid bodies: several convex hulls per body where one hull would fill
an opening, and contact pairs between a robot's arms and its chassis.

One convex hull around a body is cheap, but an attachment's hull is mostly empty space. The
lift arm's arm body has 11 parts, its hull is 274 cm³ and its parts add up to 46 cm³, so a
loose piece can't sit in a basket whose opening is solid. ``body_pieces`` gives a body
several hulls, split by LEGO part, which needs no new library and gives the same result on
every build:

1. A beam or frame is split along its holes: each mesh vertex goes to its nearest hole, and
   neighboring cells merge while the merged hull stays within ``MERGE_RATIO`` times the
   volume of the cells in it. A straight beam merges back into one hull, a 5x7 frame
   becomes its 4 sides and an L-beam its 2 legs. ``part_pieces`` keeps the result per
   catalog part, in memory and in the cache folder.
2. A body is split only when its parts fill less than ``SPLIT_FILL`` of its hull. The
   pieces of its parts then merge the same way, and a body keeps at most ``MAX_PIECES``
   hulls: past that, the pair that wastes the least volume merges first.
3. A ``<model>.collision.yaml`` file next to a TDL file, or a ``collision:`` block in an
   environment's ``physics.yaml``, can name shapes by hand. ``read_collision`` documents
   the format.

``arm_pairs`` finds the geom pairs between each motor-driven arm and the rest of the robot.
MuJoCo skips contacts between a body and its parent, and every moving robot body hangs from
the chassis, so only explicit contact pairs let an arm stop on the chassis.
"""

from __future__ import annotations

import fnmatch
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MERGE_RATIO = 1.15  # a merged hull may hold this much more volume than its pieces
SPLIT_FILL = 0.30  # a body whose parts fill less of its hull than this is split
# The robot is what drives into things, so its bodies are split at a higher fill. A chassis
# with an attachment bolted on is one rigid body about 40% full, and its single hull reached
# past the robot's real shape far enough to catch the M01 survey stand in a turn.
ROBOT_SPLIT_FILL = 0.90
# The robot gets finer hulls too: 16 merged hulls over a 104-part chassis filled open space
# that the lift arm's stop pin swings through, and stopped the arm at 62 degrees up when
# the build reaches 90. With 32 it reaches 88, at no measurable cost in speed.
ROBOT_MAX_PIECES = 32
MAX_PIECES = 16  # hulls per body at most
SPLIT_KINDS = ("beam", "frame")  # part kinds that split along their holes
HOLE_KINDS = ("pin_hole", "axle_hole")
CACHE_VERSION = 1
SWEEP_STEP_DEG = 5.0
SWEEP_NEAR_M = 0.005  # an arm part this close to the chassis at some angle gets a pair


def _volume(pts: np.ndarray) -> float:
    from scipy.spatial import ConvexHull

    try:
        return float(ConvexHull(pts).volume)
    except Exception:
        ext = pts.max(0) - pts.min(0) if len(pts) else np.zeros(3)
        return float(np.prod(np.maximum(ext, 1e-9)))


def _hull_vertices(pts: np.ndarray) -> np.ndarray:
    from scipy.spatial import ConvexHull

    try:
        return pts[ConvexHull(pts).vertices]
    except Exception:
        return pts


@dataclass
class _Piece:
    pts: np.ndarray  # hull vertices
    vol: float  # volume of the hull of pts
    base: float  # summed volume of the original pieces in it
    lo: np.ndarray = field(init=False)
    hi: np.ndarray = field(init=False)

    def __post_init__(self):
        self.lo, self.hi = self.pts.min(0), self.pts.max(0)


def merge_pieces(
    pieces: list[np.ndarray],
    ratio: float = MERGE_RATIO,
    cap: int | None = None,
    touch: float = 0.0,
) -> list[np.ndarray]:
    """Merge convex pieces greedily, the pair with the smallest merged-to-original volume
    ratio first, while that ratio is at most ``ratio``. Only pieces whose boxes come within
    ``touch`` of each other are tried. With ``cap``, merging goes on past the ratio until at
    most ``cap`` pieces are left, the pair that adds the least empty volume first, and pieces
    that don't touch are tried once no touching pair is left."""
    items: dict[int, _Piece] = {}
    for k, p in enumerate(pieces):
        v = _volume(p)
        items[k] = _Piece(_hull_vertices(p), v, v)
    nxt = len(items)
    # Merged hull and volume of every pair of touching pieces, kept up to date as pieces
    # merge, so each step only computes the pairs of the new piece.
    pairs: dict[tuple[int, int], tuple[np.ndarray, float]] = {}

    def near(a: _Piece, b: _Piece) -> bool:
        return bool(np.all(a.lo <= b.hi + touch) and np.all(b.lo <= a.hi + touch))

    def join(i: int, j: int) -> tuple[np.ndarray, float]:
        pts = _hull_vertices(np.vstack([items[i].pts, items[j].pts]))
        return pts, _volume(pts)

    keys = sorted(items)
    for a, i in enumerate(keys):
        for j in keys[a + 1 :]:
            if near(items[i], items[j]):
                pairs[(i, j)] = join(i, j)

    def pick(score, table):
        out = None
        for (i, j), (pts, v) in table.items():
            s = score(i, j, v)
            if s is not None and (out is None or (s, i, j) < out[:3]):
                out = (s, i, j, pts, v)
        return out

    def ratio_score(i, j, v):
        r = v / max(items[i].base + items[j].base, 1e-30)
        return r if r <= ratio else None

    def waste_score(i, j, v):
        return v - items[i].vol - items[j].vol

    while len(items) > 1:
        best = pick(ratio_score, pairs)
        if best is None and cap is not None and len(items) > cap:
            best = pick(waste_score, pairs)
            if best is None:
                ks = sorted(items)
                far = {(i, j): join(i, j) for a, i in enumerate(ks) for j in ks[a + 1 :]}
                best = pick(waste_score, far)
        if best is None:
            break
        _s, i, j, pts, v = best
        base = items[i].base + items[j].base
        del items[i], items[j]
        pairs = {k: c for k, c in pairs.items() if i not in k and j not in k}
        items[nxt] = _Piece(pts, v, base)
        for k in sorted(items):
            if k != nxt and near(items[k], items[nxt]):
                pairs[(k, nxt)] = join(k, nxt)
        nxt += 1
    return [items[k].pts for k in sorted(items)]


# --- one catalog part ---------------------------------------------------------------------

_PART_PIECES: dict[tuple, list[np.ndarray]] = {}


def _cache_file(key: tuple) -> Path | None:
    try:
        from robotbench.paths import cache_root

        folder = cache_root() / "collision"
        folder.mkdir(parents=True, exist_ok=True)
    except Exception:
        return None
    name = "-".join(str(k).replace("/", "_").replace(":", "_") for k in key)
    return folder / f"v{CACHE_VERSION}-{name}.npz"


def split_along_holes(pts: np.ndarray, holes: list) -> list[np.ndarray]:
    """Mesh vertices (LDU, part frame) cut into one cell per hole, by nearest hole axis, then
    merged with ``merge_pieces``. ``holes`` are connectors with center, axis and length."""
    if len(holes) < 2 or len(pts) < 8:
        return [pts]
    d = np.empty((len(pts), len(holes)))
    for k, c in enumerate(holes):
        rel = pts - c.center
        t = np.clip(rel @ c.axis, -c.length / 2, c.length / 2)
        d[:, k] = np.linalg.norm(rel - np.outer(t, c.axis), axis=1)
    owner = np.argmin(d, axis=1)
    cells = [pts[owner == k] for k in range(len(holes))]
    cells = [c for c in cells if len(c) >= 4 and np.ptp(c, axis=0).min() > 1e-6]
    if len(cells) < 2:
        return [pts]
    return merge_pieces(cells, touch=1.0)


def part_pieces(part, bname: str, catalog) -> list[np.ndarray]:
    """Convex pieces of one body of a catalog part, as hull vertices in LDU in the part's
    frame. A beam or frame is split along its holes; every other part is one piece."""
    body = part.body(bname)
    mesh = catalog.meshes.get(body.ldraw)
    if mesh is None or not len(mesh.positions):
        return []
    key = (body.ldraw, bname, len(mesh.positions))
    got = _PART_PIECES.get(key)
    if got is not None:
        return got
    pts = np.unique(np.round(mesh.positions.astype(float), 3), axis=0)
    holes = [c for c in part.connectors if c.kind in HOLE_KINDS and c.body == bname]
    if part.kind not in SPLIT_KINDS or len(holes) < 2:
        got = [_hull_vertices(pts)]
        _PART_PIECES[key] = got
        return got
    f = _cache_file(key)
    if f is not None and f.exists():
        try:
            with np.load(f) as z:
                n = int(z["n"])
                got = [z[f"p{k}"] for k in range(n)]
        except Exception:
            got = None
    if got is None:
        # Points in the body frame, where the connectors are given in part coordinates.
        got = split_along_holes(pts, holes)
        if f is not None:
            try:
                tmp = f.with_suffix(".tmp.npz")
                np.savez(tmp, n=len(got), **{f"p{k}": p for k, p in enumerate(got)})
                tmp.replace(f)
            except Exception:
                pass
    _PART_PIECES[key] = got
    return got


# --- hand-named shapes ----------------------------------------------------------------------


@dataclass
class Shape:
    """A hand-named collision shape for one part: ``kind`` is "hull", "split" or "none",
    or a primitive, "box", "capsule" or "sphere", placed by the part's connectors.
    Sizes are in millimeters."""

    kind: str
    at: list[str] = field(default_factory=list)  # connector names
    radius_mm: float = 4.0
    width_mm: float = 8.0
    height_mm: float = 8.0


PRIMITIVES = ("box", "capsule", "sphere")


def _shape(spec) -> Shape:
    if isinstance(spec, str):
        if spec not in ("hull", "split", "none"):
            raise ValueError(f"'{spec}' isn't a collision shape. Use hull, split or none.")
        return Shape(spec)
    if not isinstance(spec, dict):
        raise ValueError(f"A collision shape is a word or a map, not {spec!r}.")
    kind = next((k for k in PRIMITIVES if k in spec), None)
    if kind is None:
        raise ValueError(f"A collision shape map needs one of {', '.join(PRIMITIVES)}.")
    at = spec[kind]
    at = [at] if isinstance(at, str) else [str(a) for a in at]
    need = 1 if kind == "sphere" else 2
    if len(at) != need:
        raise ValueError(f"A {kind} is placed by {need} connector(s), and {at} has {len(at)}.")
    return Shape(
        kind,
        at,
        float(spec.get("radius_mm", 4.0)),
        float(spec.get("width_mm", 8.0)),
        float(spec.get("height_mm", 8.0)),
    )


def read_collision(data: dict | None) -> dict[str, Shape]:
    """Part shapes from a ``<model>.collision.yaml`` file or an environment's ``collision:``
    block for one model. The file holds a ``parts`` map from part id to shape:

    ```yaml
    parts:
      basket_floor: split            # split along holes, and split the body
      front_beam: hull               # one hull, never split
      cable_clip: none               # no collision
      "arm/*": split                 # a pattern matches several part ids
      bumper: {capsule: [hole[1], hole[15]], radius_mm: 4}
      plate: {box: [hole[1], hole[5]], width_mm: 8, height_mm: 8}
      knob: {sphere: hole[1], radius_mm: 6}
    ```

    A box runs between two connectors and reaches ``width_mm / 2`` past each, with its
    height along the first connector's axis. A capsule runs between two connectors, and a
    sphere sits on one.
    """
    if not data:
        return {}
    parts = data.get("parts", data) if isinstance(data, dict) else {}
    return {str(k): _shape(v) for k, v in (parts or {}).items()}


def _sidecar(path: Path) -> Path:
    name = path.name
    for ext in (".tdl.yaml", ".tdl.yml", ".yaml", ".yml"):
        if name.endswith(ext):
            return path.with_name(name[: -len(ext)] + ".collision.yaml")
    return path.with_name(name + ".collision.yaml")


# A connector name such as hole[3], or a part's connector such as arm.hole[3]. Inside YAML
# flow collections the brackets would end the scalar, so they get quoted first, as the TDL
# parser does.
_REF = re.compile(r"(?<![\"'\w/.-])([A-Za-z_][\w/-]*(?:\.[A-Za-z_]\w*)?\[\d+\])")


def read_yaml_text(text: str) -> dict:
    """YAML text with bare connector references, as in ``.collision.yaml`` and
    ``physics.yaml`` files."""
    from ruamel.yaml import YAML

    out = []
    for line in text.splitlines(keepends=True):
        code, hash_, comment = line.partition(" #")
        out.append(_REF.sub(lambda m: f'"{m.group(1)}"', code) + hash_ + comment)
    return YAML(typ="safe").load("".join(out)) or {}


def _read_yaml(path: Path) -> dict:
    return read_yaml_text(path.read_text(encoding="utf-8"))


def assembly_shapes(asm) -> dict[str, Shape]:
    """Hand-named shapes from the ``.collision.yaml`` files next to an assembly's TDL file
    and the files it imports, keyed by part id or pattern as the main file names them. A
    file's own shapes win over the shapes of the files it imports."""
    doc = getattr(asm, "document", None)
    src = getattr(doc, "source", "") if doc is not None else ""
    if not src:
        return {}
    out: dict[str, Shape] = {}

    def walk(statements, prefix: str, scopes: list, depth: int) -> None:
        # A 'use' looks its name up in the file that holds the statement first, then in the
        # files around it, as the assembler does.
        if depth > 8:
            return
        for st in statements:
            if st.kind != "use":
                continue
            name = str(st.data.get("use"))
            sub = next((sc[name] for sc in reversed(scopes) if name in sc), None)
            if sub is None:
                continue
            inner = prefix + str(st.data.get("as") or name) + "/"
            inner_scopes = scopes + [sub.scope] if getattr(sub, "scope", None) else scopes
            walk(sub.statements, inner, inner_scopes, depth + 1)
            # An import's SubDef.path is its place in the YAML ("imports.arm"); the file it
            # was read from is SubDef.file.
            f = _sidecar(Path(sub.file)) if getattr(sub, "file", "") else None
            if f is not None and f.exists():
                for k, s in read_collision(_read_yaml(f)).items():
                    out[inner + k] = s

    walk(doc.statements, "", [doc.subassemblies], 0)
    f = _sidecar(Path(src))
    if f.exists():
        out.update(read_collision(_read_yaml(f)))
    return out


def shape_for(shapes: dict[str, Shape], iid: str) -> Shape | None:
    """The shape named for part ``iid``: an exact key first, then the last matching
    pattern."""
    if iid in shapes:
        return shapes[iid]
    hit = None
    for k, s in shapes.items():
        if any(c in k for c in "*?[") and fnmatch.fnmatchcase(iid, k):
            hit = s
    return hit


# --- one rigid body -----------------------------------------------------------------------


@dataclass
class Primitive:
    """A box, capsule or sphere geom in MuJoCo axes and meters, model as built."""

    kind: str
    pos: np.ndarray
    size: np.ndarray  # MuJoCo size: box half sizes, capsule (radius, half length), sphere (r)
    quat: np.ndarray = field(default_factory=lambda: np.array([1.0, 0, 0, 0]))
    fromto: np.ndarray | None = None

    def xml(self) -> str:
        def f(v):
            return " ".join(f"{float(x):.6f}" for x in v)

        if self.kind == "capsule":
            return f'type="capsule" size="{self.size[0]:.6f}" fromto="{f(self.fromto)}"'
        if self.kind == "sphere":
            return f'type="sphere" size="{self.size[0]:.6f}" pos="{f(self.pos)}"'
        return f'type="box" size="{f(self.size)}" pos="{f(self.pos)}" quat="{f(self.quat)}"'

    def points(self) -> np.ndarray:
        """Corner points around the shape, for outlines and the lowest point."""
        if self.kind == "box":
            from itertools import product

            r = _quat_mat(self.quat)
            c = np.array(list(product((-1, 1), repeat=3)), float) * self.size
            return c @ r.T + self.pos
        r = self.size[0]
        ends = [self.pos] if self.fromto is None else [self.fromto[:3], self.fromto[3:]]
        c = np.array([[sx, sy, sz] for sx in (-r, r) for sy in (-r, r) for sz in (-r, r)], float)
        return np.vstack([c + e for e in ends])


def _quat_mat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def _mat_quat(r: np.ndarray) -> np.ndarray:
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
        q = [0.0] * 4
        q[0] = (r[k, j] - r[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (r[j, i] + r[i, j]) / s
        q[1 + k] = (r[k, i] + r[i, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)


def primitive(asm, iid: str, shape: Shape) -> Primitive:
    """The MuJoCo geom of a hand-named box, capsule or sphere on part ``iid``."""
    from robotbench.physics.world import LDU, TO_MJ

    inst = asm.instances[iid]
    m = inst.matrix
    conns = []
    for name in shape.at:
        c = inst.part.connector(name)
        if c is None:
            raise ValueError(f"Part '{iid}' ({inst.part.name}) has no connector '{name}'.")
        conns.append(c)

    def world(p):
        return (TO_MJ @ (m[:3, :3] @ p + m[:3, 3])) * LDU

    def axis(a):
        v = TO_MJ @ (m[:3, :3] @ a)
        return v / np.linalg.norm(v)

    if shape.kind == "sphere":
        return Primitive("sphere", world(conns[0].center), np.array([shape.radius_mm / 1000]))
    a, b = world(conns[0].center), world(conns[1].center)
    if shape.kind == "capsule":
        return Primitive(
            "capsule",
            (a + b) / 2,
            np.array([shape.radius_mm / 1000, np.linalg.norm(b - a) / 2]),
            fromto=np.concatenate([a, b]),
        )
    x = b - a
    length = float(np.linalg.norm(x))
    x = x / max(length, 1e-12)
    z = axis(conns[0].axis)
    z = z - x * float(z @ x)
    if np.linalg.norm(z) < 1e-6:
        z = np.cross(x, [0, 0, 1.0]) if abs(x[2]) < 0.9 else np.cross(x, [1.0, 0, 0])
    z = z / np.linalg.norm(z)
    y = np.cross(z, x)
    half = np.array(
        [length / 2 + shape.width_mm / 2000, shape.width_mm / 2000, shape.height_mm / 2000]
    )
    return Primitive("box", (a + b) / 2, half, _mat_quat(np.column_stack([x, y, z])))


def _part_points(asm, iid: str, bname: str, pieces: list[np.ndarray]) -> list[np.ndarray]:
    from robotbench.physics.world import LDU, TO_MJ

    inst = asm.instances[iid]
    m = inst.matrix @ inst.part.body(bname).matrix
    return [(p @ m[:3, :3].T + m[:3, 3]) @ TO_MJ.T * LDU for p in pieces]


@dataclass
class BodyShapes:
    """The collision shapes of one rigid body: convex hulls (vertices in meters, MuJoCo
    axes, model as built) and primitives."""

    hulls: list[np.ndarray] = field(default_factory=list)
    primitives: list[Primitive] = field(default_factory=list)
    fill: float = 1.0  # how much of the one-hull volume its parts fill
    # Every part with geometry is named "none", so the body has no collision shape at all.
    none: bool = False

    def points(self) -> np.ndarray:
        pts = list(self.hulls) + [p.points() for p in self.primitives]
        return np.vstack(pts) if pts else np.zeros((0, 3))


def body_shapes(
    asm,
    mech,
    g: int,
    skip: tuple[str, ...] = (),
    shapes: dict[str, Shape] | None = None,
    split: bool = True,
    split_fill: float | None = None,
    max_pieces: int | None = None,
) -> BodyShapes:
    """The collision shapes of body group g: one hull, or several when the body's parts
    fill less than ``SPLIT_FILL`` of that hull or a part is named ``split``. Parts of the
    kinds in ``skip`` are left out, as are parts named ``none``."""
    from robotbench.physics.world import hull_points

    shapes = shapes or {}
    out = BodyShapes()
    whole, items = [], []  # (points of the whole part), (iid, part pieces in meters)
    force = False
    named_none = False
    for iid, bname in mech.bodies[g]:
        inst = asm.instances[iid]
        if inst.part.kind in skip or inst.hidden or inst.matrix is None:
            continue
        s = shape_for(shapes, iid)
        if s is not None and s.kind == "none":
            named_none = True
            continue
        if s is not None and s.kind in PRIMITIVES:
            out.primitives.append(primitive(asm, iid, s))
            force = True
            continue
        pieces = part_pieces(inst.part, bname, asm.catalog)
        if not pieces:
            continue
        world = _part_points(asm, iid, bname, pieces)
        whole.append(np.vstack(world))
        if s is not None and s.kind == "hull":
            world = [np.vstack(world)]
        elif s is not None and s.kind == "split":
            force = True
        items.append(world)
    if not whole:
        out.none = named_none and not out.primitives
        return out
    body = hull_points(np.vstack(whole))
    if body is None:
        return out
    vb = _volume(body)
    part_hulls = [_hull_vertices(p) for p in whole]
    parts = sum(_volume(p) for p in _drop_contained(part_hulls))
    out.fill = min(1.0, parts / max(vb, 1e-30))
    limit = SPLIT_FILL if split_fill is None else split_fill
    if not split or (out.fill >= limit and not force):
        out.hulls = [body]
        return out
    pieces = _drop_contained([p for it in items for p in it])
    cap = max(1, (max_pieces or MAX_PIECES) - len(out.primitives))
    merged = merge_pieces(pieces, cap=cap, touch=0.0005)
    for p in merged:
        h = hull_points(p)
        if h is not None:
            out.hulls.append(h)
    return out


def _drop_contained(pieces: list[np.ndarray], tol: float = 2e-4) -> list[np.ndarray]:
    """Pieces that don't lie inside another piece. Of two equal pieces, the first stays."""
    from scipy.spatial import ConvexHull

    keep = list(range(len(pieces)))
    lo = [p.min(0) for p in pieces]
    hi = [p.max(0) for p in pieces]
    vols = [_volume(p) for p in pieces]
    eqs: dict[int, np.ndarray | None] = {}
    out = []
    for i in keep:
        inside = False
        for j in keep:
            if i == j or np.any(lo[i] < lo[j] - tol) or np.any(hi[i] > hi[j] + tol):
                continue
            if vols[j] < vols[i] or (vols[j] == vols[i] and j > i):
                continue
            if j not in eqs:
                try:
                    eqs[j] = ConvexHull(pieces[j]).equations
                except Exception:
                    eqs[j] = None
            e = eqs[j]
            if e is not None and np.all(pieces[i] @ e[:, :3].T + e[:, 3] <= tol):
                inside = True
                break
        if not inside:
            out.append(pieces[i])
    return out


# --- a detached body resting on the rest --------------------------------------------------

REST_OVERLAP_M = 2e-5  # a cut piece keeps this much overlap, so it touches from the start
MIN_THICK_M = 5e-4  # a cut piece thinner than this along the cut is dropped


def _reduce(v: np.ndarray, max_verts: int) -> np.ndarray:
    """At most max_verts of the hull vertices v, farthest first, as ``hull_points`` keeps
    them, without rounding, so the result stays inside the hull."""
    if len(v) <= max_verts:
        return v
    c = v.mean(0)
    keep = [int(np.argmax(np.linalg.norm(v - c, axis=1)))]
    d = np.linalg.norm(v - v[keep[0]], axis=1)
    while len(keep) < max_verts:
        k = int(np.argmax(d))
        keep.append(k)
        d = np.minimum(d, np.linalg.norm(v - v[k], axis=1))
    return v[keep]


def _equations(pts: np.ndarray) -> np.ndarray | None:
    from scipy.spatial import ConvexHull

    try:
        return ConvexHull(pts).equations
    except Exception:
        return None


def clip_apart(
    a: np.ndarray, b: np.ndarray, keep: float = REST_OVERLAP_M
) -> tuple[np.ndarray | None, float]:
    """Convex piece ``a`` (hull vertices, m) cut so it no longer overlaps convex piece ``b``,
    and the depth cut off (m), 0 when the pieces don't overlap. The cut is the plane,
    among the face planes of both pieces, that removes the least depth of ``a``, moved
    ``keep`` into ``b``. A piece thinner than ``MIN_THICK_M`` after the cut is dropped, and
    None comes back."""
    from robotbench.physics.world import MAX_HULL_VERTS

    ea, eb = _equations(a), _equations(b)
    if ea is None or eb is None:
        return a, 0.0
    # Keep the side {u . x >= c}. Outside a face of b: u = n, c = -offset. Away from b
    # behind a face of a: u = -m, c = -(min of m . b).
    cands = [(eb[:, :3], -eb[:, 3])]
    cands.append((-ea[:, :3], -(b @ ea[:, :3].T).min(0)))
    us = np.vstack([u for u, _ in cands])
    cs = np.concatenate([c for _, c in cands])
    depth = cs - (a @ us.T).min(0)
    k = int(np.argmin(depth))
    if depth[k] <= 0:
        return a, 0.0  # a face plane separates them
    cut_depth = float(depth[k])
    u, c = us[k], cs[k] - keep
    s = a @ u - c
    inside = s >= 0
    if inside.sum() == 0:
        return None, cut_depth
    out = [a[inside]]
    i, j = np.flatnonzero(inside), np.flatnonzero(~inside)
    if len(j):
        si, sj = s[i][:, None], s[j][None, :]
        t = si / (si - sj)
        cut = a[i][:, None, :] + t[..., None] * (a[j][None, :, :] - a[i][:, None, :])
        out.append(cut.reshape(-1, 3))
    pts = np.vstack(out)
    if float((pts @ u).max() - (pts @ u).min()) < MIN_THICK_M:
        return None, cut_depth
    v = _hull_vertices(pts)
    if len(v) < 4 or _equations(v) is None:
        return None, cut_depth
    return _reduce(v, MAX_HULL_VERTS), cut_depth


def separate(
    pieces: dict, detached: list[list[int]], overlap: list[float] | None = None
) -> list[int | None]:
    """Cut the hulls of each detached body where they overlap the hulls of the rest of the
    mechanism, or of a detached body before it, in place, and return, for each detached
    body, the group of the rest it overlapped most, or None. ``pieces`` maps a body group
    to (hull vertex arrays, primitives), as in ``mechanism_xml``.

    Hulls of parts that sit on each other overlap: a tile's hull fills the space its stud
    goes into, and a pin's hull lies inside its beam's. A detached body that starts
    overlapping the body under it would be pushed off at the first step, so each of its
    hulls is cut back to the face plane that takes the least off it, keeping
    ``REST_OVERLAP_M`` of overlap, or the body's entry in ``overlap``, so the two touch
    from the start. A body held where it is by a weld gets 0, because any overlap would
    push against the weld for as long as it holds. A hull that would end up
    thinner than ``MIN_THICK_M`` is dropped, as a pin inside a hole is."""
    det = {g for gs in detached for g in gs}
    fixed: list[tuple[int, np.ndarray]] = []
    for g, (vs, prims) in pieces.items():
        if g in det:
            continue
        fixed += [(g, v) for v in vs] + [(g, p.points()) for p in prims]
    rests: list[int | None] = []
    for n, gs in enumerate(detached):
        keep = REST_OVERLAP_M if overlap is None else overlap[n]
        box = [(fg, f, f.min(0), f.max(0)) for fg, f in fixed]
        mine = []
        cut: dict[int, float] = {}
        for g in gs:
            if g not in pieces:
                continue
            vs, prims = pieces[g]
            out = []
            for v in vs:
                for fg, f, lo, hi in box:
                    if v is None:
                        break
                    if np.any(v.min(0) > hi) or np.any(v.max(0) < lo):
                        continue
                    v, depth = clip_apart(v, f, keep)
                    if depth > 0:
                        cut[fg] = cut.get(fg, 0.0) + depth
                if v is not None:
                    out.append(v)
            pieces[g] = (out, prims)
            mine += [(g, v) for v in out] + [(g, p.points()) for p in prims]
        rests.append(max(cut, key=lambda k: (cut[k], -k)) if cut else None)
        fixed += mine
    return rests


# --- arms against the chassis ---------------------------------------------------------------


def arm_pairs(
    model,
    motor_joints: list[str],
    couplings: list[tuple[str, str]],
    geoms: list[int],
    wheels: list[int] = (),
    step_deg: float = SWEEP_STEP_DEG,
    near: float = SWEEP_NEAR_M,
) -> list[tuple[int, int]]:
    """Geom pairs between each motor-driven arm and the rest of the robot that need an
    explicit contact pair.

    A joint is motor-driven when it is a motor joint or a gear mesh couples it to one
    (``couplings`` lists the joint name pairs of the meshes). A joint that turns a wheel,
    one of the geoms in ``wheels``, isn't an arm. Each other such hinge is turned on
    its own through 360 degrees in ``step_deg`` steps, every other joint held as built. The
    pairs of a geom that moves with it and a geom that doesn't, which come within ``near``
    meters of each other at some angle and don't overlap as built, are returned.
    """
    import mujoco

    m = model
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    driven = set(motor_joints)
    grew = True
    while grew:
        grew = False
        for a, b in couplings:
            if (a in driven) != (b in driven):
                driven |= {a, b}
                grew = True
    geoms = sorted(set(int(x) for x in geoms))
    body_of = {gid: int(m.geom_bodyid[gid]) for gid in geoms}

    def subtree(b: int) -> set[int]:
        out = {b}
        for k in range(m.nbody):
            p = k
            while p > 0 and p not in out:
                p = int(m.body_parentid[p])
            if p in out:
                out.add(k)
        return out

    fromto = np.zeros(6)
    pairs: set[tuple[int, int]] = set()
    for jn in sorted(driven):
        try:
            j = m.joint(jn).id
        except KeyError:
            continue
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        moving = subtree(int(m.jnt_bodyid[j]))
        if any(int(m.geom_bodyid[w]) in moving for w in wheels):
            continue
        arm = [g for g in geoms if body_of[g] in moving]
        rest = [g for g in geoms if body_of[g] not in moving]
        if not arm or not rest:
            continue
        qa = int(m.jnt_qposadr[j])
        q0 = float(d.qpos[qa])
        built: dict[tuple[int, int], float] = {}
        close: set[tuple[int, int]] = set()
        steps = int(round(360.0 / step_deg))
        for k in range(steps):
            d.qpos[qa] = q0 + math.radians(k * step_deg)
            mujoco.mj_kinematics(m, d)
            for ga in arm:
                pa = d.geom_xpos[ga]
                for gb in rest:
                    if (
                        np.linalg.norm(d.geom_xpos[gb] - pa)
                        > m.geom_rbound[ga] + m.geom_rbound[gb] + near
                    ):
                        continue
                    dist = mujoco.mj_geomDistance(m, d, ga, gb, near, fromto)
                    key = (ga, gb)
                    if k == 0:
                        built[key] = dist
                    if dist < near:
                        close.add(key)
        d.qpos[qa] = q0
        mujoco.mj_kinematics(m, d)
        for key in close:
            if built.get(key, near) > 0:
                pairs.add(key)
    return sorted(pairs)
