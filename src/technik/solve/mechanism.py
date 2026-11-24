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
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from technik.parts import connectors as cn
from technik.tdl.assemble import Assembly, Connection

BodyKey = tuple[str, str]  # (instance id, body name)

MESH_TOL = 0.75  # LDU, center distance tolerance for parallel gears
PLANE_TOL = 4.5  # LDU, offset between gear mid-planes along the axis


@dataclass
class Joint:
    kind: str  # fixed, revolute, prismatic, spherical, motor
    a: BodyKey
    b: BodyKey
    point: np.ndarray
    axis: np.ndarray
    connection: Connection | None = None
    label: str = ""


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


def analyze(asm: Assembly, merge_rigid: bool = True) -> Mechanism:
    """Group parts into rigid bodies and find joints, gear meshes and mobility.

    With merge_rigid, a second pass merges every pair of joined bodies that can't move
    against each other in any motion the mechanism allows, such as a motor housing pinned
    to a frame through two pins.
    """
    mech = _analyze(asm, [])
    if not merge_rigid or not mech.bodies:
        return mech
    a, _ = constraint_rows(mech)
    if mech.idle:
        a = np.concatenate([a, _idle_rows(mech)])
    null = _nullspace(a)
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
    pairs = []
    for ka, kb, gi, gk in cands:
        if null.size == 0:
            rel = 0.0
        else:
            rel = float(np.abs(null[6 * gk : 6 * gk + 6] - null[6 * gi : 6 * gi + 6]).max())
        if rel < 1e-7:
            pairs.append((ka, kb))
    if not pairs:
        return mech
    return _analyze(asm, pairs)


def _analyze(asm: Assembly, extra: list[tuple]) -> Mechanism:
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
    mech.dof_total = dof(mech, lock_idle=False)
    mech.dof = dof(mech)
    return mech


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
    for g in range(len(mech.bodies)):
        if g == mech.ground or g in geared or g in driven:
            continue
        kinds = {mech.asm.instances[iid].part.kind for iid, _ in mech.bodies[g]}
        if not kinds <= plain:
            continue
        js = [j for j in mech.joints if g in (mech.group_of[j.a], mech.group_of[j.b])]
        if not js or any(j.kind != "revolute" for j in js):
            continue
        if all(_collinear(js[0], j) for j in js[1:]):
            out.append(g)
    return out


# --- gears -------------------------------------------------------------------------------


def _gears(asm: Assembly):
    for inst in asm.placed():
        g = inst.part.gear
        if g is None:
            continue
        w = inst.matrix @ g.frame()
        yield inst, g, w[:3, 3], w[:3, 2]


def find_meshes(mech: Mechanism) -> None:
    asm = mech.asm
    gears = list(_gears(asm))
    for i in range(len(gears)):
        for j in range(i + 1, len(gears)):
            ia, ga, ca, ua = gears[i]
            ib, gb, cb, ub = gears[j]
            if mech.group_of.get((ia.id, ga.body)) == mech.group_of.get((ib.id, gb.body)):
                continue
            m = _mesh(ga, ca, ua, gb, cb, ub)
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
            if abs(float(ua @ ub)) > 0.999:
                d = cb - ca
                along = float(d @ ua)
                dist = float(np.linalg.norm(d - ua * along))
                need = ga.radius + gb.radius
                if abs(along) < PLANE_TOL and MESH_TOL < abs(dist - need) < 12:
                    mech.near_misses.append((ia.id, ib.id, dist, need))


def _mesh(ga, ca, ua, gb, cb, ub):
    """(kind, contact point, tangent) if two gears mesh, else None."""
    types = {ga.gear_type, gb.gear_type}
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
        toward = (cb - ca) - ua * float((cb - ca) @ ua)
        contact = ca + toward / np.linalg.norm(toward) * ga.radius
        t = np.cross(ua, contact - ca)
        t /= np.linalg.norm(t)
        return "bevel", contact, t
    return None


# --- velocity constraints ------------------------------------------------------------------


def _skew(p: np.ndarray) -> np.ndarray:
    return np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]], float)


def _perp(u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    a = np.array([1.0, 0, 0]) if abs(u[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(u, a)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(u, e1)


def constraint_rows(mech: Mechanism, motors_locked: bool = False) -> tuple[np.ndarray, list]:
    """Rows of the velocity constraint matrix and a label for each joint's block."""
    n = len(mech.bodies)
    rows: list[np.ndarray] = []
    labels: list = []
    scale = 1.0 / cn.STUD  # keep angular and linear terms of similar size

    def blank():
        return np.zeros(6 * n)

    def rel_ang(i, j, e):
        r = blank()
        r[6 * j : 6 * j + 3] += e
        r[6 * i : 6 * i + 3] -= e
        return r

    def rel_lin(i, j, p, e):
        # Velocity of body k at point p along e: e.v_k + e.(w_k x p) = e.v_k + w_k.(p x e)
        r = blank()
        pe = np.cross(p, e) * scale
        r[6 * j : 6 * j + 3] += pe
        r[6 * j + 3 : 6 * j + 6] += e * scale
        r[6 * i : 6 * i + 3] -= pe
        r[6 * i + 3 : 6 * i + 6] -= e * scale
        return r

    # The ground body doesn't move.
    for k in range(6):
        r = blank()
        r[6 * mech.ground + k] = 1.0
        rows.append(r)
        labels.append(("ground", None))
    basis = np.eye(3)
    for ji, j in enumerate(mech.joints):
        i, k = mech.group_of[j.a], mech.group_of[j.b]
        p = j.point
        kind = j.kind
        if kind == "motor" and motors_locked:
            kind = "fixed"
        if kind == "motor":
            kind = "revolute"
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
        labels += [("joint", ji)] * (len(rows) - len(labels))
    for mi, gm in enumerate(mech.meshes):
        ia = mech.asm.instances[gm.a]
        ib = mech.asm.instances[gm.b]
        i = mech.group_of[(gm.a, ia.part.gear.body)]
        k = mech.group_of[(gm.b, ib.part.gear.body)]
        rows.append(rel_lin(i, k, gm.contact, gm.tangent))
        labels.append(("mesh", mi))
    return np.array(rows), labels


def _idle_rows(mech: Mechanism) -> np.ndarray:
    rows = []
    for g in mech.idle:
        j = next(j for j in mech.joints if g in (mech.group_of[j.a], mech.group_of[j.b]))
        other = mech.group_of[j.b] if mech.group_of[j.a] == g else mech.group_of[j.a]
        r = np.zeros(6 * len(mech.bodies))
        r[6 * g : 6 * g + 3] += j.axis
        r[6 * other : 6 * other + 3] -= j.axis
        rows.append(r)
    return np.array(rows).reshape(-1, 6 * len(mech.bodies))


def dof(mech: Mechanism, lock_idle: bool = True) -> int:
    if not mech.bodies:
        return 0
    a, _ = constraint_rows(mech)
    if lock_idle and mech.idle:
        a = np.concatenate([a, _idle_rows(mech)])
    rank = np.linalg.matrix_rank(a, tol=1e-7) if len(a) else 0
    return 6 * len(mech.bodies) - int(rank)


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
    out = _speeds(mech, inputs, held)
    if out is None:
        return None
    for j in mech.joints:
        if j.kind == "motor" and j.a[0] in inputs:
            g = mech.group_of[j.a]
            if out.get(g) is None and g not in held:
                held.add(g)
    if held:
        out = _speeds(mech, inputs, held)
    return out


def _speeds(mech: Mechanism, inputs: dict[str, float], held: set[int]):
    a, labels = constraint_rows(mech)
    if mech.idle:
        a = np.concatenate([a, _idle_rows(mech)])
    rows = [a]
    rhs = [np.zeros(len(a))]
    for g in held:
        r = np.zeros((6, 6 * len(mech.bodies)))
        r[:, 6 * g : 6 * g + 6] = np.eye(6)
        rows.append(r)
        rhs.append(np.zeros(6))
    for j in mech.joints:
        if j.kind != "motor":
            continue
        motor = j.a[0]
        if motor not in inputs:
            continue
        i, k = mech.group_of[j.a], mech.group_of[j.b]
        r = np.zeros(6 * len(mech.bodies))
        r[6 * k : 6 * k + 3] += j.axis
        r[6 * i : 6 * i + 3] -= j.axis
        rows.append(r[None])
        rhs.append(np.array([math.radians(inputs[motor])]))
    m = np.concatenate(rows)
    b = np.concatenate(rhs)
    x, *_ = np.linalg.lstsq(m, b, rcond=None)
    if np.linalg.norm(m @ x - b) > 1e-6:
        return None  # the inputs fight each other or the mechanism is locked
    null = _nullspace(m)
    out = {}
    for g in range(len(mech.bodies)):
        w = x[6 * g : 6 * g + 3]
        if null.size and np.linalg.norm(null[6 * g : 6 * g + 3]) > 1e-6:
            out[g] = None  # not determined by the inputs
        else:
            out[g] = np.degrees(w)
    return out


def _nullspace(m: np.ndarray) -> np.ndarray:
    u, s, vt = np.linalg.svd(m)
    rank = int((s > 1e-7).sum())
    return vt[rank:].T
