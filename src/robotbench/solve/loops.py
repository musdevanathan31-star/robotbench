"""Close kinematic loops by solving free joint angles.

Placement walks a spanning tree of the connection graph. A connection outside the tree
that doesn't line up is a loop that didn't close. The unknowns are the angles of the
revolute joints on the tree path between the two ends of that connection, apart from
angles the author wrote. ``scipy.optimize.least_squares`` moves them, starting from the
current values, until the closing connections line up. A four-bar linkage closes this way.
"""

from __future__ import annotations

import numpy as np

from robotbench.parts import connectors as cn
from robotbench.solve.mechanism import one_blas_thread
from robotbench.tdl.assemble import Assembly, Connection, Placer

TOL = 0.05  # LDU
# Residual evaluations one close_loops call may spend, finite-difference Jacobian columns
# included, before it reports the best result so far. A count rather than a time limit, so
# the verdict is the same on a busy machine and an idle one. Across the 51 example files
# with loops, the most any call needed to close was 2001 (four-bar), then 1254
# (break-dance) and 812 (driving-base-tools stand), measured November 25, 2026.
MAX_EVALS = 4000

# Solutions of loops that closed, keyed by the connections on the loop. An app that places
# the same model again after a small edit reuses the angles, after checking that they still
# close every loop. A miss or a failed check runs the full solve.
_SOLVED: dict[tuple, tuple[np.ndarray, tuple[int, ...]]] = {}
_SOLVED_MAX = 64


def _signature(asm: Assembly, conns: list[Connection]) -> tuple:
    inst = asm.instances
    return tuple(
        (
            c.male,
            inst[c.male].part.name,
            c.male_conn,
            c.female,
            inst[c.female].part.name,
            c.female_conn,
            round(c.station, 6),
            round(c.theta, 6),
            c.sigma,
            c.side,
            c.joint,
            c.theta_given,
            c.side_given,
        )
        for c in conns
    )


def _path(parent: dict[str, tuple[Connection, str]], a: str, b: str) -> list[Connection]:
    def up(x):
        out = [x]
        while x in parent:
            x = parent[x][1]
            out.append(x)
        return out

    pa, pb = up(a), up(b)
    common = next((x for x in pa if x in set(pb)), None)
    edges = []
    for chain in (pa, pb):
        for x in chain:
            # Stop at the shared ancestor, or at a root when the two ends were placed from
            # different seeds (a `place` statement) and share none.
            if x == common or x not in parent:
                break
            edges.append(parent[x][0])
    return edges


def _residual(asm: Assembly, placer: Placer, c: Connection) -> np.ndarray:
    m, f = asm.instances[c.male], asm.instances[c.female]
    mw = m.world(m.part.connector(c.male_conn), c.station)
    fw = f.world(f.part.connector(c.female_conn))
    del placer
    if c.joint in ("revolute", "prismatic", "spherical"):
        d = mw[:3, 3] - fw[:3, 3]
        if c.joint == "prismatic":
            d = d - fw[:3, 2] * float(d @ fw[:3, 2])
        if c.joint == "spherical":
            return d
        return np.concatenate([d, np.cross(mw[:3, 2], fw[:3, 2]) * cn.STUD])
    d = mw[:3, 3] - fw[:3, 3]
    axis = np.cross(mw[:3, 2], fw[:3, 2]) * cn.STUD
    # A cross axle fits its hole at any quarter turn.
    cos = float(mw[:3, 0] @ fw[:3, 0])
    sin = float(np.cross(fw[:3, 0], mw[:3, 0]) @ fw[:3, 2])
    turn = np.radians(np.degrees(np.arctan2(sin, cos)) % 90.0)
    off = min(turn, np.pi / 2 - turn)
    return np.concatenate([d, axis, [off * cn.STUD]])


def _replace(asm: Assembly, placer: Placer) -> None:
    for c, known in placer.order:
        other = c.other(known)
        m = placer.place_from(c, known)
        asm.instances[other].matrix = m
        for member, rel in placer.attach.get(other, []):
            asm.instances[member].matrix = m @ rel


def close_loops(asm: Assembly, placer: Placer, max_evals: int = MAX_EVALS) -> None:
    with one_blas_thread():
        _close_loops(asm, placer, max_evals)


def _close_loops(asm: Assembly, placer: Placer, max_evals: int) -> None:
    from scipy.optimize import least_squares

    parent: dict[str, tuple[Connection, str]] = {}
    for c, known in placer.order:
        parent[c.other(known)] = (c, known)
    failing = [c for c, _ in placer.failed]
    checks = [
        c
        for c in asm.connections
        if not c.tree
        and asm.instances[c.male].matrix is not None
        and asm.instances[c.female].matrix is not None
    ]
    var: list[Connection] = []
    slides: list[Connection] = []
    flips: list[Connection] = []
    on_path: list[Connection] = []
    for c in failing:
        for e in _path(parent, c.male, c.female):
            on_path.append(e)
            if e.joint in ("revolute",) and not e.theta_given and e not in var:
                var.append(e)
            if e.joint == "prismatic" and e not in slides:
                slides.append(e)
            if e.joint == "prismatic" and not e.theta_given and e not in var:
                var.append(e)
            if not e.side_given and e not in flips:
                flips.append(e)
    if not var and not flips and not slides:
        return
    x0 = np.array([e.theta for e in var] + [e.station * 20.0 for e in slides], float)
    nv = len(var)
    evals = [0]

    def fun(x):
        evals[0] += 1
        for e, t in zip(var, x[:nv], strict=True):
            e.theta = float(t)
        for e, s in zip(slides, x[nv:], strict=True):
            e.station = float(s) / 20.0  # LDU in the solver, studs on the connection
        _replace(asm, placer)
        # Every connection checked after placement, not only the failing ones, so closing
        # one loop can't quietly open another.
        return np.concatenate([_residual(asm, placer, c) for c in checks])

    def solve():
        best = None
        if not var and not slides:
            r = fun(x0)
            return x0, r
        for start in (x0, x0 + 30, x0 - 30, x0 + 90):
            left = max_evals - evals[0]
            if best is not None and left <= 0:
                break
            # max_nfev doesn't count the len(x0) evaluations of each finite-difference
            # Jacobian, so one iteration costs up to len(x0) + 1 evaluations.
            nfev = min(200, max(1, left // (len(x0) + 1)))
            res = least_squares(fun, start, x_scale=30.0, xtol=1e-10, ftol=1e-10, max_nfev=nfev)
            if best is None or res.cost < best.cost:
                best = res
            if np.max(np.abs(res.fun)) < TOL:
                break
        return best.x, best.fun

    key = _signature(asm, failing + on_path + checks)

    def finish(worst: float, flip, x) -> None:
        if worst >= TOL:
            # The loop didn't close, so restore the starting angles. Parts that were placed
            # right stay where they were.
            fun(x0)
        else:
            for e in flip:
                e.sigma = -e.sigma
            fun(x)
        if worst < TOL:
            for e in var:
                e.angle = e.theta
            drop = {id(d) for _, d in placer.failed if d is not None}
            asm.diagnostics[:] = [d for d in asm.diagnostics if id(d) not in drop]
            placer.failed.clear()
            if len(_SOLVED) >= _SOLVED_MAX:
                _SOLVED.pop(next(iter(_SOLVED)))
            _SOLVED[key] = (np.array(x, float), tuple(flips.index(e) for e in flip))

    hit = _SOLVED.get(key)
    if hit is not None and len(hit[0]) == len(x0):
        x, idx = hit
        flip = tuple(flips[i] for i in idx if i < len(flips))
        for e in flip:
            e.sigma = -e.sigma
        r = fun(x)
        for e in flip:
            e.sigma = -e.sigma
        worst_r = float(np.max(np.abs(r))) if r.size else 0.0
        if worst_r < TOL:
            finish(worst_r, flip, x)
            return

    # Try the directions as placed, then each single flip of a direction the author left
    # open, then each pair of flips.
    import itertools

    sets = [()]
    sets += [(e,) for e in flips]
    if len(flips) <= 8:
        sets += list(itertools.combinations(flips, 2))
    best = None
    for flip in sets:
        for e in flip:
            e.sigma = -e.sigma
        x, r = solve()
        worst_r = float(np.max(np.abs(r))) if r.size else 0.0
        if best is None or worst_r < best[0]:
            best = (worst_r, flip, x)
        for e in flip:
            e.sigma = -e.sigma
        if worst_r < TOL or evals[0] >= max_evals:
            break
    worst, flip, x = best
    finish(worst, flip, x)
    if worst >= TOL:
        for c, d in placer.failed:
            if d is not None:
                gap = float(np.linalg.norm(_residual(asm, placer, c)[:3]))
                d.message = (
                    f"The loop through {c.male}.{c.male_conn} and {c.female}.{c.female_conn} "
                    f"can't close: the best joint angles leave a gap of {gap:.1f} LDU "
                    f"({gap / cn.STUD:.2f} studs)."
                )
                d.fix = "Check link lengths and hole numbers, or give an angle as a hint."
