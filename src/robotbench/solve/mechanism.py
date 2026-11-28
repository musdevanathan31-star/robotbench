"""Rigid bodies, joints, gear meshes, degrees of freedom and speeds of an assembled model.

Bodies start as (part id, body name) pairs. Fixed joints merge bodies with union-find. Two
bodies held by two or more revolute joints whose axes aren't collinear can't move against
each other, so they merge too.

Mobility comes from velocity constraints at the current pose. Each rigid body has a twist
(angular velocity w, velocity v of the point at the origin). A joint between bodies i and j
constrains their relative twist:

- fixed: w_j - w_i = 0 and the relative velocity at the joint point is 0
- revolute: w_j - w_i is along the axis, and the relative velocity at the joint point is 0
- prismatic: w_j - w_i = 0, and the relative velocity is along the axis
- spherical: the relative velocity at the joint point is 0
- gear mesh: the two gears' velocities at the contact point match along the tooth direction

The anchor body is held still. The degrees of freedom are 6 * bodies minus the rank of the
constraint matrix. Speeds come from solving the same equations with each motor's output
turning at its set speed.

Most bodies of a large robot are idle pins and axles, and its constraint matrix is mostly
zeros. ``Constraints`` folds each idle body into the neighbor its idle row locks it to,
splits what's left into groups of bodies joined by joints and gear meshes, and factors each
group's small matrix once. BLAS runs on one thread here, because 24 OpenBLAS threads on
matrices this size spend their time waiting on each other.
"""

from __future__ import annotations

import functools
import math
from contextlib import contextmanager
from dataclasses import dataclass, field

import numpy as np

from robotbench.parts import connectors as cn
from robotbench.tdl.assemble import Assembly, Connection

BodyKey = tuple[str, str]  # (instance id, body name)

MESH_TOL = 0.75  # LDU, center distance tolerance for parallel gears
PLANE_TOL = 4.5  # LDU, offset between gear mid-planes along the axis
RANK_TOL = 1e-7  # singular values at or below this count as zero
# A pinion's center may sit this far (LDU) from one pitch radius off a rack's pitch line. The
# pitch line comes from one reading of the LDraw rack meshes, so the band is an estimate.
RACK_TOL = 1.5
RACK_SIDE_TOL = 10.0  # LDU, pinion mid-plane from the rack's center plane: half its width

_blas = None
_blas_depth = 0


@contextmanager
def one_blas_thread():
    """Run BLAS on one thread inside the block. Nested blocks cost nothing."""
    global _blas, _blas_depth
    if _blas_depth:
        _blas_depth += 1
        try:
            yield
        finally:
            _blas_depth -= 1
        return
    if _blas is None:
        import scipy.linalg  # noqa: F401  loads SciPy's own BLAS so the controller finds it
        from threadpoolctl import ThreadpoolController

        _blas = ThreadpoolController()
    _blas_depth += 1
    try:
        with _blas.limit(limits=1, user_api="blas"):
            yield
    finally:
        _blas_depth -= 1


def single_blas_thread(fn):
    """Decorator form of ``one_blas_thread``."""

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        with one_blas_thread():
            return fn(*args, **kwargs)

    return wrapper


@dataclass
class Joint:
    kind: str  # fixed, revolute, prismatic, spherical, motor
    a: BodyKey
    b: BodyKey
    point: np.ndarray
    axis: np.ndarray
    connection: Connection | None = None
    label: str = ""
    # A slide that also tilts (``physics.yaml`` slides): the hinge's point and axis in the
    # model's LDraw frame, and the parts on the slide's parent that the sliding part rests
    # on or slides under, which MuJoCo would otherwise not collide with their child.
    tilt: Tilt | None = None


@dataclass
class Tilt:
    point: np.ndarray
    axis: np.ndarray
    touch: tuple[str, ...] = ()


@dataclass
class GearMesh:
    a: str  # instance ids of the two gears
    b: str
    contact: np.ndarray
    tangent: np.ndarray
    ratio: float  # teeth_b / teeth_a: turns of a per turn of b
    kind: str  # spur, bevel, worm
    teeth: tuple[int, int] = (0, 0)


@dataclass
class Mechanism:
    asm: Assembly
    bodies: list[list[BodyKey]] = field(default_factory=list)  # merged groups
    group_of: dict[BodyKey, int] = field(default_factory=dict)
    joints: list[Joint] = field(default_factory=list)  # between different groups
    meshes: list[GearMesh] = field(default_factory=list)
    near_misses: list[tuple[str, str, float, float]] = field(default_factory=list)
    dof: int = 0
    dof_total: int = 0  # including idle spins
    idle: list[int] = field(default_factory=list)  # bodies that only spin in place
    drives: list[tuple[str, int]] = field(default_factory=list)  # (motor id, joint index)
    ground: int = 0

    def group(self, iid: str, body: str = "main") -> int:
        return self.group_of[(iid, body)]

    def group_name(self, g: int) -> str:
        """A readable name for a rigid body: the most telling part id in it."""
        keys = self.bodies[g]
        order = {"axle": 0, "wheel": 1, "gear": 2, "beam": 3, "frame": 4}
        best = min(
            keys,
            key=lambda k: (
                k[0].startswith("_"),
                order.get(self.asm.instances[k[0]].part.kind, 9),
                k[0],
            ),
        )
        return best[0] if best[1] == "main" else f"{best[0]}.{best[1]}"


class _UF:
    def __init__(self, items):
        self.p = {x: x for x in items}

    def find(self, x):
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[max(ra, rb)] = min(ra, rb)


def _world(asm: Assembly, iid: str, conn: str, station: float | None = None) -> np.ndarray:
    inst = asm.instances[iid]
    return inst.world(inst.part.connector(conn), station)


def raw_joints(asm: Assembly) -> list[Joint]:
    out: list[Joint] = []
    for inst in asm.placed():
        if inst.part.kind == "motor" and len(inst.part.bodies) > 1:
            out_body = inst.part.body("output")
            m = inst.matrix @ out_body.matrix
            out.append(
                Joint(
                    "motor",
                    (inst.id, "main"),
                    (inst.id, "output"),
                    m[:3, 3],
                    -m[:3, 1],
                    None,
                    f"{inst.id} motor",
                )
            )
    for c in asm.connections:
        m, f = asm.instances[c.male], asm.instances[c.female]
        if m.matrix is None or f.matrix is None:
            continue
        mc, fc = m.part.connector(c.male_conn), f.part.connector(c.female_conn)
        fw = f.world(fc)
        kind = c.joint or "fixed"
        out.append(
            Joint(
                kind,
                (c.female, fc.body),
                (c.male, mc.body),
                fw[:3, 3],
                fw[:3, 2],
                c,
                f"{c.male}.{c.male_conn} in {c.female}.{c.female_conn}",
            )
        )
    return out


def _collinear(j1: Joint, j2: Joint) -> bool:
    if abs(float(j1.axis @ j2.axis)) < 0.9999:
        return False
    d = j2.point - j1.point
    off = d - j1.axis * float(d @ j1.axis)
    return float(np.linalg.norm(off)) < 0.5


@single_blas_thread
def analyze(asm: Assembly, merge_rigid: bool = True) -> Mechanism:
    """Group parts into rigid bodies and find joints, gear meshes and mobility.

    With merge_rigid, a second pass merges every pair of joined bodies that can't move
    against each other in any motion the mechanism allows, such as a motor housing pinned
    to a frame through two pins.
    """
    mech, cons = _analyze(asm, [])
    if not merge_rigid or not mech.bodies:
        return mech
    idle = set(mech.idle)
    # Candidate pairs: bodies joined directly, and bodies joined through an idle pin or
    # axle. Idle bodies themselves never merge, so describe still lists them.
    cands = []
    for j in mech.joints:
        gi, gk = mech.group_of[j.a], mech.group_of[j.b]
        if gi not in idle and gk not in idle:
            cands.append((j.a, j.b, gi, gk))
    for g in idle:
        near = []
        for j in mech.joints:
            gi, gk = mech.group_of[j.a], mech.group_of[j.b]
            if g in (gi, gk):
                near.append((j.b, gk) if gi == g else (j.a, gi))
        for x in range(len(near)):
            for y in range(x + 1, len(near)):
                (ka, ga), (kb, gb) = near[x], near[y]
                if ga != gb and ga not in idle and gb not in idle:
                    cands.append((ka, kb, ga, gb))
    pairs = [(ka, kb) for ka, kb, gi, gk in cands if cons.relative_motion(gi, gk) < RANK_TOL]
    if not pairs:
        return mech
    return _analyze(asm, pairs)[0]


def _analyze(asm: Assembly, extra: list[tuple]) -> tuple[Mechanism, Constraints]:
    keys = [(i.id, b.name) for i in asm.placed() for b in i.part.bodies]
    mech = Mechanism(asm)
    joints = raw_joints(asm)
    uf = _UF(keys)
    for j in joints:
        if j.kind == "fixed" and j.a in uf.p and j.b in uf.p:
            uf.union(j.a, j.b)
    for a, b in extra:
        if a in uf.p and b in uf.p:
            uf.union(a, b)
    # Two non-collinear turning joints between the same pair of bodies lock them together.
    changed = True
    while changed:
        changed = False
        pairs: dict[tuple, list[Joint]] = {}
        for j in joints:
            if j.kind not in ("revolute", "motor"):
                continue
            if j.a not in uf.p or j.b not in uf.p:
                continue
            ra, rb = uf.find(j.a), uf.find(j.b)
            if ra == rb:
                continue
            pairs.setdefault(tuple(sorted((ra, rb))), []).append(j)
        for (ra, rb), js in pairs.items():
            if any(not _collinear(js[0], j) for j in js[1:]):
                uf.union(ra, rb)
                changed = True
    roots: dict = {}
    for k in keys:
        roots.setdefault(uf.find(k), []).append(k)
    mech.bodies = list(roots.values())
    for g, ks in enumerate(mech.bodies):
        for k in ks:
            mech.group_of[k] = g
    for j in joints:
        ok = j.a in mech.group_of and j.b in mech.group_of
        if ok and mech.group_of[j.a] != mech.group_of[j.b]:
            mech.joints.append(j)
    anchor = asm.anchor
    if anchor is not None and (anchor, "main") in mech.group_of:
        mech.ground = mech.group_of[(anchor, "main")]
    find_meshes(mech)
    mech.idle = idle_bodies(mech)
    cons = Constraints(mech)
    mech.dof = cons.dof()
    # Each idle body adds one spin about its own axis.
    mech.dof_total = mech.dof + len(mech.idle)
    return mech, cons


def idle_bodies(mech: Mechanism) -> list[int]:
    """Bodies whose only motion is spinning about one axis without moving anything else:
    pins, axles and bushes held only by revolute joints on a single line, with no gear,
    wheel or beam on them and no drive joint."""
    geared = {mech.group_of[(gm.a, mech.asm.instances[gm.a].part.gear.body)] for gm in mech.meshes}
    geared |= {mech.group_of[(gm.b, mech.asm.instances[gm.b].part.gear.body)] for gm in mech.meshes}
    out = []
    plain = {"pin", "axle", "axle_pin", "bush"}
    driven = set()
    for j in mech.joints:
        if j.connection is not None and j.connection.drive:
            driven |= {mech.group_of[j.a], mech.group_of[j.b]}
    touching = _joints_of(mech)
    for g in range(len(mech.bodies)):
        if g == mech.ground or g in geared or g in driven:
            continue
        kinds = {mech.asm.instances[iid].part.kind for iid, _ in mech.bodies[g]}
        if not kinds <= plain:
            continue
        js = [mech.joints[k] for k in touching[g]]
        if not js or any(j.kind != "revolute" for j in js):
            continue
        if all(_collinear(js[0], j) for j in js[1:]):
            out.append(g)
    return out


def _joints_of(mech: Mechanism) -> list[list[int]]:
    """Indices into mech.joints of the joints that touch each body, in joint order."""
    out: list[list[int]] = [[] for _ in mech.bodies]
    for k, j in enumerate(mech.joints):
        out[mech.group_of[j.a]].append(k)
        out[mech.group_of[j.b]].append(k)
    return out


# --- gears -------------------------------------------------------------------------------


def _gears(asm: Assembly):
    for inst in asm.placed():
        g = inst.part.gear
        if g is None:
            continue
        w = inst.matrix @ g.frame()
        yield inst, g, w[:3, 3], w[:3, 2], w[:3, 0]


def find_meshes(mech: Mechanism) -> None:
    asm = mech.asm
    gears = list(_gears(asm))
    for i in range(len(gears)):
        for j in range(i + 1, len(gears)):
            ia, ga, ca, ua, ra = gears[i]
            ib, gb, cb, ub, rb = gears[j]
            if mech.group_of.get((ia.id, ga.body)) == mech.group_of.get((ib.id, gb.body)):
                continue
            m = _mesh(ga, ca, ua, gb, cb, ub, ra, rb)
            if m is not None:
                kind, contact, tangent = m
                mech.meshes.append(
                    GearMesh(
                        ia.id,
                        ib.id,
                        contact,
                        tangent,
                        gb.teeth / max(ga.teeth, 1),
                        kind,
                        (ga.teeth, gb.teeth),
                    )
                )
                continue
            # Near miss: parallel gears in one plane, a little too far apart or too close.
            if "rack" not in (ga.gear_type, gb.gear_type) and abs(float(ua @ ub)) > 0.999:
                d = cb - ca
                along = float(d @ ua)
                dist = float(np.linalg.norm(d - ua * along))
                need = ga.radius + gb.radius
                if abs(along) < PLANE_TOL and MESH_TOL < abs(dist - need) < 12:
                    mech.near_misses.append((ia.id, ib.id, dist, need))


def _mesh(ga, ca, ua, gb, cb, ub, ra=None, rb=None):
    """(kind, contact point, tangent) if two gears mesh, else None.

    c is a gear's center and u its axis in world space. A rack also needs r, the world
    direction out of its toothed face; its center lies on the pitch line and its axis
    points along the travel."""
    types = {ga.gear_type, gb.gear_type}
    if "rack" in types:
        if ga.gear_type == "rack":
            return _rack_mesh(ga, ca, ua, ra, gb, cb, ub)
        return _rack_mesh(gb, cb, ub, rb, ga, ca, ua)
    d = cb - ca
    dot = float(ua @ ub)
    if "worm" in types:
        worm, wc, wu, gear, gc, gu = (
            (ga, ca, ua, gb, cb, ub) if ga.gear_type == "worm" else (gb, cb, ub, ga, ca, ua)
        )
        if abs(float(wu @ gu)) > 0.05:
            return None
        rel = wc - gc
        if abs(float(rel @ gu)) > PLANE_TOL:
            return None
        n = np.cross(wu, gu)
        dist = abs(float(rel @ n))
        if abs(dist - (worm.radius + gear.radius)) > MESH_TOL + 1:
            return None
        contact = gc + n * np.sign(float(rel @ n)) * gear.radius
        return "worm", contact, wu
    if abs(dot) > 0.999:
        along = float(d @ ua)
        radial = d - ua * along
        dist = float(np.linalg.norm(radial))
        if abs(along) > PLANE_TOL or abs(dist - (ga.radius + gb.radius)) > MESH_TOL:
            return None
        if "bevel" in types:
            return None  # single bevel gears only mesh at right angles
        rhat = radial / dist
        contact = ca + rhat * ga.radius
        return "spur", contact, np.cross(ua, rhat)
    if abs(dot) < 0.02 and types <= {"bevel", "double_bevel"}:
        # Perpendicular bevel gears: axes cross, and each gear sits one pitch radius of the
        # other gear away from the crossing point.
        n = np.cross(ua, ub)
        if abs(float(d @ n)) / np.linalg.norm(n) > 1.5:
            return None
        # Crossing point x = ca + s ua = cb + t ub
        a = np.stack([ua, -ub], axis=1)
        st, *_ = np.linalg.lstsq(a, d, rcond=None)
        x = ca + ua * st[0]
        da = float(np.linalg.norm(x - ca))
        db = float(np.linalg.norm(x - cb))
        tol = 6.0
        if abs(da - gb.radius) > tol or abs(db - ga.radius) > tol:
            return None
        # The pitch point lies on the line where the pitch cones touch: gb.radius out from
        # the crossing toward gear a and ga.radius out toward gear b. It is ga.radius from
        # a's axis and gb.radius from b's, so the ratio is ga.radius / gb.radius however far
        # each gear sits from the crossing. Taking it in gear a's plane made b's lever arm
        # a's distance from the crossing: a 12:20 pair on the lift arm turned at 0.75, not 0.6.
        ea = ca - x
        eb = cb - x
        ea = ea / np.linalg.norm(ea) if np.linalg.norm(ea) > 1e-9 else -ub
        eb = eb / np.linalg.norm(eb) if np.linalg.norm(eb) > 1e-9 else -ua
        contact = x + ea * gb.radius + eb * ga.radius
        t = np.cross(ua, contact - ca)
        t /= np.linalg.norm(t)
        return "bevel", contact, t
    return None


def _rack_mesh(rack, rc, rt, rf, gear, gc, gu):
    """A pinion on a rack: its axis lies across the rack and parallel to the toothed face,
    its center sits one pitch radius out from the pitch line, within the row of teeth and
    within the rack's width. The contact is the pinion's pitch point on the pitch line, and
    the pinion's turn there matches the rack's travel."""
    if rf is None or gear.gear_type not in ("spur", "double_bevel"):
        return None
    if abs(float(gu @ rt)) > 0.02 or abs(float(gu @ rf)) > 0.02:
        return None
    rel = gc - rc
    if abs(float(rel @ rt)) > rack.length / 2 or abs(float(rel @ gu)) > RACK_SIDE_TOL:
        return None
    if abs(float(rel @ rf) - gear.radius) > RACK_TOL:
        return None
    return "rack", gc - rf * gear.radius, rt


# --- velocity constraints ------------------------------------------------------------------


def _skew(p: np.ndarray) -> np.ndarray:
    return np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]], float)


def _cross3(a, b) -> np.ndarray:
    """a x b for 3-vectors, without np.cross's per-call overhead."""
    return np.array(
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    )


def _perp(u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    a = np.array([1.0, 0, 0]) if abs(u[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = _cross3(u, a)
    e1 /= np.linalg.norm(e1)
    return e1, _cross3(u, e1)


Term = tuple[int, np.ndarray]  # (body group, 6 coefficients on its twist)


def _rows(mech: Mechanism, motors_locked: bool = False) -> list[tuple[tuple, list[Term]]]:
    """Every velocity constraint row as (label, terms). A row touches one or two bodies."""
    out: list[tuple[tuple, list[Term]]] = []
    scale = 1.0 / cn.STUD  # keep angular and linear terms of similar size

    def rel_ang(i, k, e) -> list[Term]:
        c = np.concatenate([e, np.zeros(3)])
        return [(k, c), (i, -c)]

    def rel_lin(i, k, p, e) -> list[Term]:
        # Velocity of body k at point p along e: e.v_k + e.(w_k x p) = e.v_k + w_k.(p x e)
        # A plain 3-vector cross: np.cross costs about 40 us a call, and the rows of a robot
        # take tens of thousands of these each time the kinematic world steps.
        c = np.array(
            [
                (p[1] * e[2] - p[2] * e[1]) * scale,
                (p[2] * e[0] - p[0] * e[2]) * scale,
                (p[0] * e[1] - p[1] * e[0]) * scale,
                e[0] * scale,
                e[1] * scale,
                e[2] * scale,
            ]
        )
        return [(k, c), (i, -c)]

    # The ground body doesn't move.
    for k in range(6):
        out.append((("ground", None), [(mech.ground, np.eye(6)[k])]))
    basis = np.eye(3)
    for ji, j in enumerate(mech.joints):
        i, k = mech.group_of[j.a], mech.group_of[j.b]
        p = j.point
        kind = j.kind
        if kind == "motor" and motors_locked:
            kind = "fixed"
        if kind == "motor":
            kind = "revolute"
        rows: list[list[Term]] = []
        if kind == "fixed":
            for e in basis:
                rows.append(rel_ang(i, k, e))
                rows.append(rel_lin(i, k, p, e))
        elif kind == "revolute":
            e1, e2 = _perp(j.axis)
            rows += [rel_ang(i, k, e1), rel_ang(i, k, e2)]
            rows += [rel_lin(i, k, p, e) for e in basis]
        elif kind == "prismatic":
            e1, e2 = _perp(j.axis)
            rows += [rel_ang(i, k, e) for e in basis]
            rows += [rel_lin(i, k, p, e1), rel_lin(i, k, p, e2)]
        elif kind == "spherical":
            rows += [rel_lin(i, k, p, e) for e in basis]
        out += [(("joint", ji), r) for r in rows]
    for mi, gm in enumerate(mech.meshes):
        ia = mech.asm.instances[gm.a]
        ib = mech.asm.instances[gm.b]
        i = mech.group_of[(gm.a, ia.part.gear.body)]
        k = mech.group_of[(gm.b, ib.part.gear.body)]
        out.append((("mesh", mi), rel_lin(i, k, gm.contact, gm.tangent)))
    return out


def _dense(terms_list: list[list[Term]], n: int) -> np.ndarray:
    a = np.zeros((len(terms_list), 6 * n))
    for r, terms in enumerate(terms_list):
        for g, c in terms:
            a[r, 6 * g : 6 * g + 6] += c
    return a


def constraint_rows(mech: Mechanism, motors_locked: bool = False) -> tuple[np.ndarray, list]:
    """Rows of the velocity constraint matrix and a label for each joint's block."""
    rows = _rows(mech, motors_locked)
    a = _dense([t for _, t in rows], len(mech.bodies))
    return a, [label for label, _ in rows]


def _idle_lock(mech: Mechanism, g: int, touching: list[list[int]] | None = None) -> Term:
    """The idle row of body g: its spin about its axis relative to the body on its first
    joint. Returns (other body, axis)."""
    if touching is None:
        j = next(j for j in mech.joints if g in (mech.group_of[j.a], mech.group_of[j.b]))
    else:
        j = mech.joints[touching[g][0]]
    other = mech.group_of[j.b] if mech.group_of[j.a] == g else mech.group_of[j.a]
    return other, j.axis


def _idle_rows(mech: Mechanism) -> np.ndarray:
    rows = []
    touching = _joints_of(mech)
    for g in mech.idle:
        other, axis = _idle_lock(mech, g, touching)
        c = np.concatenate([axis, np.zeros(3)])
        rows.append([(g, c), (other, -c)])
    return _dense(rows, len(mech.bodies))


def turn_row(mech: Mechanism, j: Joint) -> list[Term]:
    """Terms of the row that measures how fast joint j turns: body b's spin about the axis
    minus body a's."""
    c = np.concatenate([j.axis, np.zeros(3)])
    return [(mech.group_of[j.b], c), (mech.group_of[j.a], -c)]


def hold_rows(g: int) -> list[list[Term]]:
    """Six rows that hold body g still."""
    return [[(g, np.eye(6)[k])] for k in range(6)]


def _svd(a: np.ndarray):
    """(u, s, vt, rank). The null space is vt[rank:]."""
    r, c = a.shape
    if r == 0:
        return np.zeros((0, 0)), np.zeros(0), np.eye(c), 0
    u, s, vt = np.linalg.svd(a, full_matrices=r < c)
    return u, s, vt, int((s > RANK_TOL).sum())


class Constraints:
    """The velocity constraints with idle bodies locked, ready to factor group by group.

    Each idle body is folded into the body its idle row locks it to, so the two share one
    twist and the matrix loses six columns per idle body. The bodies left are split into
    connected groups, joined by joints and gear meshes, and each group's rows form a small
    dense matrix of their own. A group with no rows, such as a loose part, is free in all
    six directions without any factoring.
    """

    def __init__(self, mech: Mechanism):
        n = len(mech.bodies)
        self.mech = mech
        touching = _joints_of(mech)
        parent = list(range(n))

        def find(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        for g in mech.idle:
            other, _ = _idle_lock(mech, g, touching)
            ra, rb = find(g), find(other)
            if ra != rb:
                parent[ra] = rb
        # One class per set of bodies that share a twist. At most one body in a class isn't
        # idle, because only idle bodies lock onto others.
        cls_of_root: dict[int, int] = {}
        self.cls = np.zeros(n, int)
        for g in range(n):
            self.cls[g] = cls_of_root.setdefault(find(g), len(cls_of_root))
        m = len(cls_of_root)
        rows = []
        for _, terms in _rows(mech):
            row = self._fold(terms)
            if row:
                rows.append(row)
        # Connected groups of classes.
        cp = list(range(m))

        def cfind(x: int) -> int:
            while cp[x] != x:
                cp[x] = cp[cp[x]]
                x = cp[x]
            return x

        for row in rows:
            cs = list(row)
            for c in cs[1:]:
                ra, rb = cfind(cs[0]), cfind(c)
                if ra != rb:
                    cp[ra] = rb
        comp_of_root: dict[int, int] = {}
        self.comp = np.zeros(m, int)  # group of each class
        self.local = np.zeros(m, int)  # index of the class within its group
        self.members: list[list[int]] = []
        for c in range(m):
            k = comp_of_root.setdefault(cfind(c), len(comp_of_root))
            if k == len(self.members):
                self.members.append([])
            self.comp[c] = k
            self.local[c] = len(self.members[k])
            self.members[k].append(c)
        self.rows: list[list[dict[int, np.ndarray]]] = [[] for _ in self.members]
        for row in rows:
            self.rows[self.comp[next(iter(row))]].append(row)
        self._factors: dict[int, tuple] = {}

    def _fold(self, terms: list[Term]) -> dict[int, np.ndarray]:
        """A row's terms keyed by class, with terms that cancel inside a class dropped."""
        row: dict[int, np.ndarray] = {}
        for g, c in terms:
            k = int(self.cls[g])
            row[k] = row[k] + c if k in row else c
        return {k: c for k, c in row.items() if np.any(c)}

    def _matrix(self, k: int, extra: list[dict[int, np.ndarray]] = ()) -> np.ndarray:
        rows = self.rows[k] + list(extra)
        a = np.zeros((len(rows), 6 * len(self.members[k])))
        for r, row in enumerate(rows):
            for c, coef in row.items():
                i = 6 * int(self.local[c])
                a[r, i : i + 6] += coef
        return a

    def _factor(self, k: int) -> tuple[int, np.ndarray]:
        """(rank, null space basis as columns) of group k's rows."""
        if k not in self._factors:
            a = self._matrix(k)
            if not len(a):
                self._factors[k] = (0, np.eye(a.shape[1]))
            else:
                _, _, vt, rank = _svd(a)
                self._factors[k] = (rank, vt[rank:].T)
        return self._factors[k]

    def dof(self) -> int:
        """Degrees of freedom with idle bodies locked."""
        total = 0
        for k, cs in enumerate(self.members):
            total += 6 * len(cs) - (self._factor(k)[0] if self.rows[k] else 0)
        return total

    def relative_motion(self, gi: int, gk: int) -> float:
        """Largest entry of the difference between the twists of bodies gi and gk over a
        basis of the motions the constraints allow. Zero means the two move as one."""
        ci, ck = int(self.cls[gi]), int(self.cls[gk])
        if ci == ck:
            return 0.0
        ki, kk = int(self.comp[ci]), int(self.comp[ck])
        ni, nk = self._factor(ki)[1], self._factor(kk)[1]
        bi = ni[6 * self.local[ci] : 6 * self.local[ci] + 6]
        bk = nk[6 * self.local[ck] : 6 * self.local[ck] + 6]
        if ki == kk:
            return float(np.abs(bk - bi).max()) if bi.size else 0.0
        return max(float(np.abs(b).max()) if b.size else 0.0 for b in (bi, bk))

    def _extra(self, rows: list[list[Term]]) -> dict[int, list[dict[int, np.ndarray]]]:
        out: dict[int, list] = {}
        for terms in rows:
            row = self._fold(terms)
            if row:
                out.setdefault(int(self.comp[next(iter(row))]), []).append(row)
        return out

    def adds(self, row: list[Term], extra: list[list[Term]] = ()) -> bool:
        """Whether a row constrains the mechanism further once the extra rows hold."""
        base = self._extra(list(extra))
        with_row = self._extra([*extra, row])
        for k, rows in with_row.items():
            if _svd(self._matrix(k, rows))[3] > _svd(self._matrix(k, base.get(k, [])))[3]:
                return True
        return False

    def solve(
        self, rows: list[list[Term]], rhs: list[float]
    ) -> tuple[np.ndarray, np.ndarray] | None:
        """Twists of every body with the extra rows set to rhs and the constraints to zero.

        Returns (twists, free): an (n, 6) array, and for each body whether its turning is
        left free by the rows. Returns None when the rows can't all hold at once."""
        extra: dict[int, list] = {}
        values: dict[int, list[float]] = {}
        for terms, v in zip(rows, rhs, strict=True):
            row = self._fold(terms)
            if not row:
                if abs(v) > 1e-6:
                    return None
                continue
            k = int(self.comp[next(iter(row))])
            extra.setdefault(k, []).append(row)
            values.setdefault(k, []).append(v)
        m = len(self.comp)
        x = np.zeros((m, 6))
        free = np.zeros(m, bool)
        sq = 0.0
        for k, cs in enumerate(self.members):
            idx = np.array([6 * int(self.local[c]) for c in cs])
            if k in extra:
                a = self._matrix(k, extra[k])
                b = np.zeros(len(a))
                b[len(self.rows[k]) :] = values[k]
                u, s, vt, rank = _svd(a)
                y = vt[:rank].T @ ((u[:, :rank].T @ b) / s[:rank])
                sq += float(np.sum((a @ y - b) ** 2))
                null = vt[rank:].T
            else:
                y = np.zeros(6 * len(cs))
                null = self._factor(k)[1]
            for c, i in zip(cs, idx, strict=True):
                x[c] = y[i : i + 6]
                free[c] = bool(null.size) and float(np.linalg.norm(null[i : i + 3])) > 1e-6
        if math.sqrt(sq) > 1e-6:
            return None  # the rows fight each other or the mechanism is locked
        return x[self.cls], free[self.cls]


@single_blas_thread
def dof(mech: Mechanism, lock_idle: bool = True) -> int:
    if not mech.bodies:
        return 0
    d = Constraints(mech).dof()
    return d if lock_idle else d + len(mech.idle)


@single_blas_thread
def body_speeds(
    mech: Mechanism, inputs: dict[str, float], held: set[int] | None = None
) -> dict[int, np.ndarray | None] | None:
    """Angular velocity (deg/s, world axes) of every body with each motor in ``inputs``
    turning its output at the given deg/s.

    A body whose motion the inputs don't fix maps to None. A motor housing that isn't held
    by anything but its own output is treated as held still, and its group is added to
    ``held`` so callers can say so. Returns None if the inputs fight each other.
    """
    held = held if held is not None else set()
    cons = Constraints(mech)
    out = _speeds(cons, inputs, held)
    if out is None:
        return None
    for j in mech.joints:
        if j.kind == "motor" and j.a[0] in inputs:
            g = mech.group_of[j.a]
            if out.get(g) is None and g not in held:
                held.add(g)
    if held:
        out = _speeds(cons, inputs, held)
    return out


def _speeds(cons: Constraints, inputs: dict[str, float], held: set[int]):
    mech = cons.mech
    rows: list[list[Term]] = []
    rhs: list[float] = []
    for g in held:
        rows += hold_rows(g)
        rhs += [0.0] * 6
    for j in mech.joints:
        if j.kind == "motor" and j.a[0] in inputs:
            rows.append(turn_row(mech, j))
            rhs.append(math.radians(inputs[j.a[0]]))
    got = cons.solve(rows, rhs)
    if got is None:
        return None
    x, free = got
    return {g: None if free[g] else np.degrees(x[g, :3]) for g in range(len(mech.bodies))}
