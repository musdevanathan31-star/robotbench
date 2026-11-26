"""Find parts that overlap.

LDraw meshes are rarely watertight, so the test uses the generalized winding number,
which still gives about 1 inside a mostly closed surface and about 0 outside. For each pair
of parts whose bounding boxes overlap, points sampled on part A and pushed ``DEPTH`` LDU
inward along their normals are tested against part B's triangles. Parts that touch face to
face don't count, because the sample points sit inside A. Pairs joined directly by a
connection and pairs of meshing gears are skipped, since pins sit in holes and gear teeth
interleave by design.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from robotbench.tdl.assemble import Assembly

DEPTH = 1.5  # LDU
SAMPLES = 300
MIN_HITS = 4
WINDING = 0.75


@dataclass
class Overlap:
    a: str
    b: str
    points: int
    where: np.ndarray


def _world_mesh(asm: Assembly, iid: str):
    inst = asm.instances[iid]
    out = []
    for b in inst.part.bodies:
        mesh = asm.catalog.meshes.get(b.ldraw)
        m = inst.matrix @ b.matrix
        pos = mesh.positions.astype(np.float64) @ m[:3, :3].T + m[:3, 3]
        nrm = mesh.normals.astype(np.float64) @ m[:3, :3].T
        out.append((pos, nrm, mesh.indices.astype(np.int64)))
    pos = np.concatenate([p for p, _, _ in out])
    nrm = np.concatenate([n for _, n, _ in out])
    offs = np.cumsum([0] + [len(p) for p, _, _ in out[:-1]])
    idx = np.concatenate([i + o for (_, _, i), o in zip(out, offs, strict=True)])
    return pos, nrm, idx


def winding(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """Generalized winding number of each point with respect to a triangle soup."""
    if len(points) == 0 or len(tris) == 0:
        return np.zeros(len(points))
    total = np.zeros(len(points))
    for start in range(0, len(tris), 4000):
        t = tris[start : start + 4000]
        a = t[None, :, 0] - points[:, None]
        b = t[None, :, 1] - points[:, None]
        c = t[None, :, 2] - points[:, None]
        la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        det = np.einsum("pti,pti->pt", a, np.cross(b, c))
        den = (
            la * lb * lc
            + np.einsum("pti,pti->pt", a, b) * lc
            + np.einsum("pti,pti->pt", b, c) * la
            + np.einsum("pti,pti->pt", c, a) * lb
        )
        total += 2 * np.arctan2(det, den).sum(axis=1)
    return total / (4 * np.pi)


def find_overlaps(asm: Assembly, skip_pairs: set[frozenset] | None = None) -> list[Overlap]:
    placed = [i for i in asm.placed() if not i.hidden]
    skip = set(skip_pairs or ())
    for c in asm.connections:
        skip.add(frozenset((c.male, c.female)))
    meshes = {i.id: _world_mesh(asm, i.id) for i in placed}
    # A part with no triangles can't overlap anything.
    meshes = {k: v for k, v in meshes.items() if len(v[2])}
    boxes = {k: (v[0].min(0), v[0].max(0)) for k, v in meshes.items()}
    rng = np.random.default_rng(0)
    out: list[Overlap] = []
    ids = [i.id for i in placed if i.id in meshes]
    for x, y in _box_pairs([boxes[k] for k in ids]):
        a, b = ids[x], ids[y]
        if frozenset((a, b)) in skip:
            continue
        lo = np.maximum(boxes[a][0], boxes[b][0]) + DEPTH
        hi = np.minimum(boxes[a][1], boxes[b][1]) - DEPTH
        if np.any(lo >= hi):
            continue
        hits = 0
        where = []
        for p, q in ((a, b), (b, a)):
            pos, nrm, idx = meshes[p]
            # Triangle centers pushed inward along the triangle's own direction. Vertices
            # on a rim would slide along the face and stay on a contact plane, where the
            # winding number of a touching part isn't defined.
            cen = pos[idx].mean(axis=1)
            fn = nrm[idx].sum(axis=1)
            fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-9)
            inner = cen - fn * DEPTH
            inside_box = np.all((inner > lo) & (inner < hi), axis=1)
            pts = inner[inside_box]
            if len(pts) == 0:
                continue
            if len(pts) > SAMPLES:
                pts = pts[rng.choice(len(pts), SAMPLES, replace=False)]
            qpos, _, qidx = meshes[q]
            tris = qpos[qidx]
            # Only triangles near the overlap matter for points deep inside it, but the
            # winding number needs the whole surface, so keep all of B's triangles.
            w = winding(pts, tris)
            inside = np.abs(w) > WINDING
            hits += int(inside.sum())
            if inside.any():
                where.append(pts[inside].mean(0))
        if hits >= MIN_HITS:
            out.append(Overlap(a, b, hits, np.mean(where, axis=0)))
    return out


def _box_pairs(boxes: list[tuple[np.ndarray, np.ndarray]]) -> list[tuple[int, int]]:
    """Index pairs (x, y), x < y, whose boxes overlap by more than 2 * DEPTH along x, in the
    order a loop over all pairs would visit them. A sweep over boxes sorted by their low x
    finds them without testing every pair, and keeping the loop's order keeps the random
    samples, and so the reported overlap points, the same."""
    if not boxes:
        return []
    lo = np.array([b[0][0] for b in boxes]) + DEPTH
    hi = np.array([b[1][0] for b in boxes]) - DEPTH
    order = np.argsort(lo, kind="stable")
    pairs = []
    for n, x in enumerate(order):
        for y in order[n + 1 :]:
            if lo[y] >= hi[x]:
                break
            if lo[y] < hi[y]:
                pairs.append((min(int(x), int(y)), max(int(x), int(y))))
    pairs.sort()
    return pairs
