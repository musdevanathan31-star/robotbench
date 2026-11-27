"""Kinematic simulation: move the mechanism by its inputs, frame by frame.

Each rigid body has a pose relative to where placement put it. For every small step, the
velocity constraints of ``mechanism`` are rebuilt at the current pose (joint points and
axes move with their bodies, and gear contact points are recomputed from the gear
centers), solved for the body twists with the inputs set, and integrated with the screw
exponential. Motion the inputs don't fix stays still, because the least-squares solution
of minimum norm gives it zero speed. After each step a few Gauss-Newton iterations pull
joints that drifted apart back together.

Inputs are motor output speeds and ``drive: true`` joint speeds, both in degrees per
second, and can change over time through a schedule function.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field, replace

import numpy as np
from scipy.linalg import expm

from robotbench.solve.mechanism import (
    GearMesh,
    Joint,
    Mechanism,
    _idle_rows,
    _mesh,
    _skew,
    constraint_rows,
)

Schedule = Callable[[float], dict[str, float]]


@dataclass
class Frames:
    times: np.ndarray  # (F,)
    poses: np.ndarray  # (F, B, 4, 4) body poses relative to the placed model, LDU
    mech: Mechanism
    inputs: list[str] = field(default_factory=list)
    max_drift: float = 0.0  # largest joint gap after correction, LDU
    stalled: list[tuple[float, str]] = field(default_factory=list)

    def body_angle(self, g: int, axis: np.ndarray | None = None) -> np.ndarray:
        """Cumulative rotation of body g about an axis (default: its own spin axis), deg."""
        rots = self.poses[:, g, :3, :3]
        if axis is None:
            # The axis of the largest rotation over the run.
            rel = rots[-1]
            w = np.array([rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]])
            axis = w / (np.linalg.norm(w) or 1.0)
        out = [0.0]
        for k in range(1, len(rots)):
            d = rots[k] @ rots[k - 1].T
            w = np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]]) / 2
            ang = math.atan2(float(np.linalg.norm(w)), (np.trace(d) - 1) / 2)
            sign = 1.0 if float(w @ axis) >= 0 else -1.0
            out.append(out[-1] + math.degrees(ang) * sign)
        return np.array(out)


def _drive_joints(mech: Mechanism) -> dict[str, int]:
    """Input name -> joint index: motors by part id, drive joints by 'part.connector'."""
    out = {}
    for k, j in enumerate(mech.joints):
        if j.kind == "motor":
            out[j.a[0]] = k
        elif j.connection is not None and j.connection.drive:
            c = j.connection
            out[f"{c.male}.{c.male_conn}"] = k
            out.setdefault(c.female, k)
            out.setdefault(c.male, k)
    return out


def _moved(mech: Mechanism, base_joints, base_meshes, poses):
    """Joint and mesh geometry at the current poses."""
    joints = []
    for j, (p0, a0) in zip(mech.joints, base_joints, strict=True):
        t = poses[mech.group_of[j.a]]
        joints.append(replace(j, point=t[:3, :3] @ p0 + t[:3, 3], axis=t[:3, :3] @ a0))
    meshes = []
    for gm, (ga, ca, ua, gb, cb, ub, g_a, g_b, ra, rb) in zip(
        mech.meshes, base_meshes, strict=True
    ):
        ta, tb = poses[g_a], poses[g_b]
        m = _mesh(
            ga,
            ta[:3, :3] @ ca + ta[:3, 3],
            ta[:3, :3] @ ua,
            gb,
            tb[:3, :3] @ cb + tb[:3, 3],
            tb[:3, :3] @ ub,
            ta[:3, :3] @ ra,
            tb[:3, :3] @ rb,
        )
        if m is None:
            meshes.append(
                replace(
                    gm, contact=ta[:3, :3] @ gm.contact + ta[:3, 3], tangent=ta[:3, :3] @ gm.tangent
                )
            )
        else:
            meshes.append(replace(gm, contact=m[1], tangent=m[2]))
    return joints, meshes


def _twists(
    view: Mechanism, inputs: dict[str, float], drives: dict[str, int], held: set[int]
) -> np.ndarray:
    """Body twists (6 per body, turning first) that keep every joint together with each
    input motor at its speed and each held body still: the least-squares answer with the
    smallest twists. It is solved with idle pins folded into their neighbors and each
    connected group on its own (``mechanism.Constraints``), which on the Advanced Driving
    Base is about ten times faster than one dense solve over all its bodies. When the rows
    can't all hold at once, the dense least-squares solve below gives the closest answer."""
    from robotbench.solve.mechanism import Constraints, hold_rows, turn_row

    rows_t: list = []
    rhs_t: list[float] = []
    for g in held:
        rows_t += hold_rows(g)
        rhs_t += [0.0] * 6
    for name, speed in inputs.items():
        k = drives.get(name)
        if k is None:
            continue
        rows_t.append(turn_row(view, view.joints[k]))
        rhs_t.append(math.radians(speed))
    got = Constraints(view).solve(rows_t, rhs_t)
    if got is not None:
        return got[0].reshape(-1)
    return _twists_dense(view, inputs, drives, held)


def _twists_dense(
    view: Mechanism, inputs: dict[str, float], drives: dict[str, int], held: set[int]
) -> np.ndarray:
    a, _ = constraint_rows(view)
    rows, rhs = [a], [np.zeros(len(a))]
    if view.idle:
        rows.append(_idle_rows(view))
        rhs.append(np.zeros(len(rows[-1])))
    n = len(view.bodies)
    for g in held:
        r = np.zeros((6, 6 * n))
        r[:, 6 * g : 6 * g + 6] = np.eye(6)
        rows.append(r)
        rhs.append(np.zeros(6))
    for name, speed in inputs.items():
        k = drives.get(name)
        if k is None:
            continue
        j = view.joints[k]
        i, b = view.group_of[j.a], view.group_of[j.b]
        r = np.zeros(6 * n)
        r[6 * b : 6 * b + 3] += j.axis
        r[6 * i : 6 * i + 3] -= j.axis
        rows.append(r[None])
        rhs.append(np.array([math.radians(speed)]))
    m = np.concatenate(rows)
    x, *_ = np.linalg.lstsq(m, np.concatenate(rhs), rcond=None)
    return x


def _step(pose: np.ndarray, twist: np.ndarray, dt: float) -> np.ndarray:
    w, v = twist[:3], twist[3:]
    xi = np.zeros((4, 4))
    xi[:3, :3] = _skew(w)
    xi[:3, 3] = v
    return expm(xi * dt) @ pose


def _gaps(view: Mechanism, poses, base_joints) -> list[np.ndarray]:
    """Position gap of every joint whose two bodies should share its point."""
    out = []
    for j, (p0, _a0) in zip(view.joints, base_joints, strict=True):
        if j.kind in ("prismatic",):
            continue
        ta, tb = poses[view.group_of[j.a]], poses[view.group_of[j.b]]
        out.append((ta[:3, :3] @ p0 + ta[:3, 3]) - (tb[:3, :3] @ p0 + tb[:3, 3]))
    return out


class KinematicWorld:
    """The mechanism's body poses, advanced step by step from input speeds."""

    def __init__(self, mech: Mechanism, inputs_hint: list[str] | None = None):
        from robotbench.solve.mechanism import body_speeds

        self.mech = mech
        self.drives = _drive_joints(mech)
        self.n = len(mech.bodies)
        self.poses = np.repeat(np.eye(4)[None], self.n, axis=0)
        self.base_joints = [(j.point.copy(), j.axis.copy()) for j in mech.joints]
        self.base_meshes = []
        for gm in mech.meshes:
            ia, ib = mech.asm.instances[gm.a], mech.asm.instances[gm.b]
            ga, gb = ia.part.gear, ib.part.gear
            fa, fb = ia.matrix @ ga.frame(), ib.matrix @ gb.frame()
            self.base_meshes.append(
                (
                    ga,
                    fa[:3, 3],
                    fa[:3, 2],
                    gb,
                    fb[:3, 3],
                    fb[:3, 2],
                    mech.group_of[(gm.a, ga.body)],
                    mech.group_of[(gm.b, gb.body)],
                    fa[:3, 0],
                    fb[:3, 0],
                )
            )
        # Hold motor housings that hang on their own outputs, as describe does.
        self.held: set[int] = set()
        hint = (
            inputs_hint
            if inputs_hint is not None
            else [k for k, j in self.drives.items() if mech.joints[j].kind == "motor"]
        )
        body_speeds(mech, {k: 1.0 for k in hint if k in self.drives}, self.held)
        self.time = 0.0
        self.max_drift = 0.0
        self.joint_angle: dict[str, float] = {k: 0.0 for k in self.drives}

    def _view(self, poses) -> Mechanism:
        joints, meshes = _moved(self.mech, self.base_joints, self.base_meshes, poses)
        return replace(self.mech, joints=joints, meshes=meshes)

    def step(self, dt: float, inputs: dict[str, float], max_deg: float = 2.0) -> None:
        """Advance dt seconds with inputs in deg/s, in substeps of at most max_deg."""
        fastest = max([abs(v) for v in inputs.values()] + [1.0])
        sub = max(1, int(math.ceil(fastest * dt / max_deg)))
        h = dt / sub
        poses = self.poses
        n = self.n
        for _ in range(sub):
            x1 = _twists(self._view(poses), inputs, self.drives, self.held)
            mid = np.array([_step(poses[g], x1[6 * g : 6 * g + 6], h / 2) for g in range(n)])
            x2 = _twists(self._view(mid), inputs, self.drives, self.held)
            poses = np.array([_step(poses[g], x2[6 * g : 6 * g + 6], h) for g in range(n)])
        self.poses = _project(self.mech, poses, self.base_joints, self.held)
        gaps = _gaps(self.mech, self.poses, self.base_joints)
        self.max_drift = max([self.max_drift] + [float(np.linalg.norm(g)) for g in gaps])
        for k, v in inputs.items():
            if k in self.joint_angle:
                self.joint_angle[k] += v * dt
        self.time += dt

    def body_pose(self, iid: str, body: str = "main") -> np.ndarray:
        """World matrix of a part's body now (LDU, LDraw axes)."""
        inst = self.mech.asm.instances[iid]
        g = self.mech.group_of[(iid, body)]
        return self.poses[g] @ inst.matrix @ inst.part.body(body).matrix


def simulate(
    mech: Mechanism,
    inputs: dict[str, float] | Schedule,
    seconds: float = 2.0,
    fps: int = 30,
    substeps: int | None = None,
) -> Frames:
    """Simulate ``seconds`` of motion. ``inputs`` maps a motor id (or a drive joint's
    part id) to deg/s, or is a function of time returning such a mapping."""
    schedule: Schedule = inputs if callable(inputs) else (lambda _t, d=inputs: d)
    first = schedule(0.0)
    world = KinematicWorld(mech, [k for k in first if k in _drive_joints(mech)])
    frames_n = int(round(seconds * fps)) + 1
    dt_frame = 1.0 / fps
    times = np.arange(frames_n) / fps
    out = np.zeros((frames_n, world.n, 4, 4))
    out[0] = world.poses
    result = Frames(times, out, mech, [k for k in first if k in world.drives])
    sub = substeps or 1
    for f in range(1, frames_n):
        for k in range(sub):
            t = (f - 1) * dt_frame + (k + 0.5) * dt_frame / sub
            world.step(dt_frame / sub, schedule(t))
        out[f] = world.poses
    result.max_drift = world.max_drift
    return result


def _project(mech: Mechanism, poses, base_joints, held, iters: int = 3) -> np.ndarray:
    """Pull joints back together with small corrections to the non-ground bodies."""
    n = len(mech.bodies)
    fixed = {mech.ground} | held
    for _ in range(iters):
        rows, res = [], []
        for j, (p0, _a0) in zip(mech.joints, base_joints, strict=True):
            if j.kind == "prismatic":
                continue
            ga, gb = mech.group_of[j.a], mech.group_of[j.b]
            pa = poses[ga][:3, :3] @ p0 + poses[ga][:3, 3]
            pb = poses[gb][:3, :3] @ p0 + poses[gb][:3, 3]
            # p0 is the joint point at the start in world space; both bodies carry it.
            gap = pb - pa
            for e in np.eye(3):
                r = np.zeros(6 * n)
                for g, sgn, p in ((gb, 1.0, pb), (ga, -1.0, pa)):
                    r[6 * g : 6 * g + 3] += sgn * np.array(
                        [
                            p[1] * e[2] - p[2] * e[1],
                            p[2] * e[0] - p[0] * e[2],
                            p[0] * e[1] - p[1] * e[0],
                        ]
                    )
                    r[6 * g + 3 : 6 * g + 6] += sgn * e
                rows.append(r)
                res.append(-float(gap @ e))
        if not rows:
            break
        a = np.array(rows)
        b = np.array(res)
        if np.max(np.abs(b)) < 1e-3:
            break
        for g in fixed:
            a[:, 6 * g : 6 * g + 6] = 0
        x, *_ = np.linalg.lstsq(a, b, rcond=None)
        poses = np.array([_step(poses[g], x[6 * g : 6 * g + 6], 1.0) for g in range(n)])
    return poses


GearMesh = GearMesh  # re-exported for callers that build views
Joint = Joint
