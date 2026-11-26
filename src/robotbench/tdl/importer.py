"""Import an LDraw model (.ldr or .mpd) as TDL by matching connectors that coincide.

The import is lossy. It names connections, picks an anchor and adds ``flip``, ``angle``
and ``spin`` where the placement needs them, but it can't tell which pin type a designer
meant for an empty hole, and parts it can't connect become ``place`` statements.
"""

from __future__ import annotations

import math
import re
from collections import defaultdict, deque
from dataclasses import dataclass

import numpy as np

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.library import normalize
from robotbench.ldraw.model import Model
from robotbench.parts import connectors as cn
from robotbench.parts.catalog import Catalog, default_catalog
from robotbench.tdl.assemble import JOINTS

AXIS_TOL = 0.999
# 1.0 and 1.5 LDU were tried on 181 library models: they join a few more parts in
# hand-placed models but leave more loops the solver can't close, so 0.6 stays.
POS_TOL = 0.6
STATION_TOL = 0.05  # studs; 0.1 joined pins that sat 2 LDU short and left loops open

# Flexible parts that editors draw as hundreds of short segments: hoses, strings, chains
# and cables. Each segment would become a loose part, so the import leaves them out.
_SEGMENT = re.compile(r"(^|[ /-])(ldc\w*seg|\w+k0\d)\.(dat|ldr)$|^(932|u9218)\.dat$")

# Whole-motor LDraw files (housing and hub in one file, no cable) that match a catalog
# motor whose main body sits at the file's origin.
_WHOLE_MOTORS = {
    "54696p01.dat": "spike-medium-motor",
    "54696.dat": "spike-medium-motor",
    "54675.dat": "spike-large-motor",
}


def is_segment(name: str) -> bool:
    """Whether an LDraw file name is one segment of a flexible hose, string or cable."""
    return bool(_SEGMENT.search(normalize(name)))


@dataclass
class Piece:
    id: str
    part: str  # catalog name or ldraw:<n>
    color: int
    matrix: np.ndarray  # part frame (for a multi-body part, the main body's frame)


@dataclass
class Link:
    male: str
    male_conn: str
    station: float
    female: str
    female_conn: str
    sigma: int
    theta: float
    joint: str


def _body_index(cat: Catalog) -> dict[str, tuple[str, str]]:
    """LDraw file -> (catalog name, body name) for bodies of multi-body parts."""
    out = {}
    for name in cat.names():
        ov = cat.overrides.get(name, {})
        for bname, b in (ov.get("bodies") or {}).items():
            out.setdefault(normalize(str(b["ldraw"]) + ".dat"), (name, bname))
    return out


def pieces_from_model(model: Model, cat: Catalog) -> list[Piece]:
    bodies = _body_index(cat)
    out: list[Piece] = []
    used_outputs: set[int] = set()
    counters: dict[str, int] = defaultdict(int)

    def new_id(part: str) -> str:
        base = re.sub(r"[^A-Za-z0-9]+", "_", part.replace("ldraw:", "p")).strip("_")
        counters[base] += 1
        return f"{base}_{counters[base]}"

    insts = model.instances
    for k, inst in enumerate(insts):
        if k in used_outputs:
            continue
        f = normalize(inst.part)
        if is_segment(f):
            continue
        name = cat.by_ldraw.get(f) or _WHOLE_MOTORS.get(f.rsplit("/", 1)[-1])
        if name is None and f in bodies:
            cname, bname = bodies[f]
            if bname != "main":
                continue  # outputs are picked up with their housing below
            part = cat.get(cname)
            out_body = next(b for b in part.bodies if b.name != "main")
            want = inst.matrix @ out_body.matrix
            for j, other in enumerate(insts):
                same = j != k and normalize(other.part) == out_body.ldraw
                if same and np.linalg.norm(other.matrix[:3, 3] - want[:3, 3]) < 1:
                    used_outputs.add(j)
                    break
            name = cname
        if name is None:
            name = "ldraw:" + f[:-4]
        out.append(Piece(new_id(name), name, inst.color, inst.matrix))
    return out


def _world_connectors(cat: Catalog, pieces: list[Piece]):
    out = []
    for p in pieces:
        try:
            part = cat.get(p.part)
        except KeyError:
            continue
        for c in part.connectors:
            if c.kind == cn.GEAR:
                continue
            w = p.matrix @ c.frame()
            out.append((p, c, w[:3, 3], w[:3, 2], w[:3, 0]))
    return out


def find_links(cat: Catalog, pieces: list[Piece]) -> list[Link]:
    conns = _world_connectors(cat, pieces)
    males = [x for x in conns if x[1].gender == "M"]
    females = [x for x in conns if x[1].gender == "F"]
    links: list[Link] = []
    taken: set[tuple[str, str]] = set()
    cands = []
    if not males or not females:
        return links
    f_cen = np.array([x[2] for x in females])
    f_ax = np.array([x[3] for x in females])
    for mp, mc, mcen, max_, mref in males:
        start = mcen - max_ * mc.length / 2
        # Cheap vectorized prefilter on distance before the per-pair checks below.
        rel_all = f_cen - start
        along_all = rel_all @ max_
        if mc.kind == cn.BALL:
            near = np.linalg.norm(f_cen - mcen, axis=1) <= POS_TOL
        else:
            off_all = np.linalg.norm(rel_all - np.outer(along_all, max_), axis=1)
            dots = np.abs(f_ax @ max_)
            span = mc.studs * cn.STUD
            near = (off_all <= POS_TOL) & (dots >= AXIS_TOL)
            slack = STATION_TOL * cn.STUD
            near &= (along_all >= -slack) & (along_all <= span + slack)
        for i in np.flatnonzero(near):
            fp, fc, fcen, fax, fref = females[i]
            if fp is mp:
                continue
            joint = JOINTS.get((mc.kind, fc.kind))
            if joint is None:
                continue
            dot = float(max_ @ fax)
            if abs(dot) < AXIS_TOL and mc.kind not in (cn.BALL,):
                continue
            rel = fcen - start
            along = float(rel @ max_)
            off = float(np.linalg.norm(rel - max_ * along))
            if mc.kind == cn.BALL:
                along, off = mc.length / 2, float(np.linalg.norm(fcen - mcen))
            if off > POS_TOL:
                continue
            s = along / cn.STUD
            if s < -STATION_TOL or s > mc.studs + STATION_TOL:
                continue
            s = round(s * 2) / 2 if abs(s * 2 - round(s * 2)) < STATION_TOL else round(s, 3)
            s = min(max(s, 0.0), float(mc.studs))
            sigma = 1 if dot >= 0 else -1
            # Angle of the male reference about the female axis, after the flip.
            m_ref = mref if sigma > 0 else mref  # x stays under the flip about x
            y = np.cross(fax, fref)
            theta = math.degrees(math.atan2(float(m_ref @ y), float(m_ref @ fref)))
            theta = round(theta, 3) % 360
            cands.append((off, Link(mp.id, mc.name, s, fp.id, fc.name, sigma, theta, joint)))
    cands.sort(key=lambda x: x[0])
    used_male: dict[tuple[str, str], list[float]] = defaultdict(list)
    for _, ln in cands:
        key = (ln.female, ln.female_conn)
        if key in taken:
            continue
        if any(abs(ln.station - s) < 0.5 for s in used_male[(ln.male, ln.male_conn)]):
            continue
        taken.add(key)
        used_male[(ln.male, ln.male_conn)].append(ln.station)
        links.append(ln)
    return links


def _fmt(v: float) -> str:
    return f"{v:g}"


def to_tdl(
    pieces: list[Piece], links: list[Link], cat: Catalog, name: str = "Imported model"
) -> str:
    colors = ColorTable(cat.library.ldconfig)
    from robotbench.ldraw.colors import color_key

    by_id = {p.id: p for p in pieces}
    adj = defaultdict(list)
    for ln in links:
        adj[ln.male].append(ln)
        adj[ln.female].append(ln)
    anchor = max(pieces, key=lambda p: len(adj[p.id])).id if pieces else None
    order: list[Link] = []
    seen = {anchor}
    q = deque([anchor])
    while q:
        cur = q.popleft()
        for ln in adj[cur]:
            if ln in order:
                continue
            order.append(ln)
            other = ln.female if ln.male == cur else ln.male
            if other not in seen:
                seen.add(other)
                q.append(other)
    lines = ["tdl: 0.1", f"name: {name}", "", "parts:"]
    for p in pieces:
        c = colors.colors.get(p.color)
        if c is None:
            # Editor-specific codes (Studio's negative ones, for example) aren't LDraw
            # colors, so the part keeps its catalog default.
            lines.append(f"  {p.id}: {{part: {p.part}}}")
        else:
            lines.append(f"  {p.id}: {{part: {p.part}, color: {color_key(c.name)}}}")
    lines += ["", f"anchor: {anchor}", "", "connect:"]
    for ln in order:
        opts = [f"at: {_fmt(ln.station)}", f"flip: {'true' if ln.sigma < 0 else 'false'}"]
        if ln.theta and abs(ln.theta - 360) > 1e-6:
            opts.append(f"{'spin' if ln.joint == 'fixed' else 'angle'}: {_fmt(ln.theta)}")
        lines.append(
            f"  - {{insert: {ln.male}.{ln.male_conn}, into: {ln.female}.{ln.female_conn}, "
            + ", ".join(opts)
            + "}"
        )
    for p in pieces:
        if p.id not in seen:
            pos = (p.matrix[:3, 3] / cn.STUD).round(3)
            rot = _euler_deg(p.matrix[:3, :3])
            lines.append(
                f"  - {{place: {p.id}, pose: {{pos: [{', '.join(map(_fmt, pos))}], "
                f"rot: [{', '.join(map(_fmt, rot))}]}}}}"
            )
    if anchor is not None and np.abs(by_id[anchor].matrix - np.eye(4)).max() > 1e-6:
        m = by_id[anchor].matrix
        pos = (m[:3, 3] / cn.STUD).round(3)
        rot = _euler_deg(m[:3, :3])
        lines.append(
            f"  - {{place: {anchor}, pose: {{pos: [{', '.join(map(_fmt, pos))}], "
            f"rot: [{', '.join(map(_fmt, rot))}]}}}}"
        )
    return "\n".join(lines) + "\n"


def _euler_deg(r: np.ndarray) -> list[float]:
    """Angles (x, y, z) with r = Rz @ Ry @ Rx, matching tdl.assemble._euler."""
    sy = -r[2, 0]
    ry = math.asin(max(-1.0, min(1.0, sy)))
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(r[2, 1], r[2, 2])
        rz = math.atan2(r[1, 0], r[0, 0])
    else:
        rx = math.atan2(-r[1, 2], r[1, 1])
        rz = 0.0
    return [round(math.degrees(a), 4) for a in (rx, ry, rz)]


def import_model(model: Model, catalog: Catalog | None = None, name: str = "") -> str:
    cat = catalog or default_catalog()
    pieces = pieces_from_model(model, cat)
    links = find_links(cat, pieces)
    return to_tdl(pieces, links, cat, name or model.name)
