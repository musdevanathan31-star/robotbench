"""The Try tab: turn a motor through the kinematic simulation and send the moved parts.

A ``TryRun`` belongs to one placement. It keeps the mechanism's body poses between button
presses, so "+90" twice turns the motor 180 degrees, and "Reset" puts every body back where
placement put it.

Each motor gets a ``KinematicWorld`` of its own over a smaller mechanism: the bodies that
motor moves, with everything else merged into one still ground body (``motor_mechanism``).
A whole robot has well over 100 bodies, and stepping all of them took seconds per frame.

With an attachment open, the run is the robot with the attachment mounted, and only the
robot motors that move a part of the attachment are offered (``prefix`` is the attachment's
instance id prefix, ``att1/``).

``wobble`` works out how far a point of the moving parts (the tip) can move while the motor
holds still, from the backlash of each gear mesh between the motor and the tip. See
docs/research/backlash-slip-flex.md: a mesh with circular backlash j lets the driven gear
turn j / r while the driving gear holds, and that turn carries on to the parts after it.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import replace

import numpy as np

from robotbench.export.gltf import C4, C4_INV, gltf_matrix

FPS = 30
DEFAULT_SPEED = 180.0  # deg/s
MAX_RUN = 60.0  # seconds a "Run" lasts without "Stop"
LDU_MM = 0.4
GHOST_SCALE = 5  # the wobble ghost is drawn this many times bigger when the wobble is small
GHOST_SCALE_BELOW_MM = 5.0
HINT_FROM_MM = 2.0  # a wobble this big or bigger gets a hint


def backlash_mm() -> float:
    """Circular backlash per gear mesh: the physics default (``Realism.backlash_mm``)."""
    from robotbench.physics.world import Realism

    return float(Realism().backlash_mm)


def motor_twists(mech, motor: str) -> np.ndarray | None:
    """Twist (w rad/s, v LDU/s of the point at the origin, world axes) of every body with
    ``motor`` turning its output at 1 rad/s and the other motors free. Rows of NaN for
    bodies whose motion the motor doesn't fix. None when the motor can't turn."""
    from robotbench.solve.mechanism import Constraints, hold_rows, turn_row

    cons = Constraints(mech)
    joint = next((j for j in mech.joints if j.kind == "motor" and j.a[0] == motor), None)
    if joint is None:
        return None

    def solve(held):
        rows, rhs = [], []
        for g in held:
            rows += hold_rows(g)
            rhs += [0.0] * 6
        rows.append(turn_row(mech, joint))
        rhs.append(1.0)
        return cons.solve(rows, rhs)

    got = solve(())
    housing = mech.group_of[joint.a]
    if got is not None and got[1][housing]:
        # The housing hangs on its own output: hold it, as body_speeds does.
        got = solve((housing,))
    if got is None:
        return None
    x, free = got
    x = x.copy()
    x[free] = np.nan
    return x


def motor_mechanism(mech, motor: str, twists: np.ndarray | None = None):
    """The part of ``mech`` that ``motor`` moves: the bodies it moves and the loose bodies
    joined to them, each its own body, and every other body merged into a still ground
    body 0. None when the motor can't turn."""
    x = motor_twists(mech, motor) if twists is None else twists
    if x is None:
        return None
    n = len(mech.bodies)
    moving = {g for g in range(n) if g != mech.ground
              and (np.isnan(x[g]).any() or float(np.linalg.norm(x[g])) > 1e-7)}
    # Keep only what is joined to the motor's output through moving bodies.
    adj: dict[int, set[int]] = {g: set() for g in moving}
    for j in mech.joints:
        a, b = mech.group_of[j.a], mech.group_of[j.b]
        if a in moving and b in moving and j.kind != "motor":
            adj[a].add(b)
            adj[b].add(a)
    for gm in mech.meshes:
        a, b = _gear_group(mech, gm.a), _gear_group(mech, gm.b)
        if a in moving and b in moving:
            adj[a].add(b)
            adj[b].add(a)
    out = mech.group_of[(motor, "output")]
    keep, todo = set(), [out] if out in moving else []
    while todo:
        g = todo.pop()
        if g in keep:
            continue
        keep.add(g)
        todo += list(adj[g] - keep)
    order = sorted(keep)
    index = {g: k + 1 for k, g in enumerate(order)}
    ground = [key for g, keys in enumerate(mech.bodies) if g not in index for key in keys]
    joints = [
        j for j in mech.joints
        if index.get(mech.group_of[j.a], 0) != index.get(mech.group_of[j.b], 0)
    ]
    meshes = [
        gm for gm in mech.meshes
        if index.get(_gear_group(mech, gm.a), 0) != index.get(_gear_group(mech, gm.b), 0)
    ]
    return replace(
        mech,
        bodies=[ground] + [mech.bodies[g] for g in order],
        group_of={key: index.get(g, 0) for key, g in mech.group_of.items()},
        joints=joints,
        meshes=meshes,
        idle=[index[g] for g in mech.idle if g in index],
        drives=[],
        near_misses=[],
        ground=0,
    )


def _gear_group(mech, iid: str) -> int:
    return mech.group_of[(iid, mech.asm.instances[iid].part.gear.body)]


class TryRun:
    def __init__(self, asm, mech=None, prefix: str | None = None):
        from robotbench.solve.kinematics import _drive_joints
        from robotbench.solve.mechanism import analyze
        from robotbench.tdl.check import _motors

        self.asm = asm
        self.mech = mech or getattr(asm, "_studio_mech", None) or analyze(asm)
        self.prefix = prefix
        drives = _drive_joints(self.mech)
        motors = [m for m in _motors(asm) if m in drives]
        self._twists: dict[str, np.ndarray | None] = {}
        if prefix:
            motors = [m for m in motors if self.moves_attachment(m)]
        self.motor_ids = motors
        self.worlds: dict = {}  # motor -> KinematicWorld over motor_mechanism
        self._owner: dict = {}  # (iid, body) -> motor whose world moves it
        self.angle = {m: 0.0 for m in self.motor_ids}
        self._sent: dict[str, list[float]] = {}
        self.tip: tuple[str, str, np.ndarray] | None = None  # (iid, body, point in the body)
        self._auto_tip: dict = {}  # motor -> the tip used when the student clicked none
        # A cancelled stream's last step can still be running in its worker thread.
        self.lock = threading.Lock()

    def twists(self, motor: str) -> np.ndarray | None:
        if motor not in self._twists:
            self._twists[motor] = motor_twists(self.mech, motor)
        return self._twists[motor]

    def moves_attachment(self, motor: str) -> bool:
        """Whether turning ``motor`` moves a part whose id starts with the prefix."""
        x = self.twists(motor)
        if x is None:
            return False
        for (iid, _body), g in self.mech.group_of.items():
            if not iid.startswith(self.prefix or ""):
                continue
            if not np.isnan(x[g]).any() and float(np.linalg.norm(x[g])) > 1e-7:
                return True
        return False

    def world(self, motor: str):
        from robotbench.solve.kinematics import KinematicWorld

        w = self.worlds.get(motor)
        if w is None:
            sub = motor_mechanism(self.mech, motor, self.twists(motor))
            if sub is None:
                return None
            w = KinematicWorld(sub, [motor])
            self.worlds[motor] = w
            for key, g in sub.group_of.items():
                if g != 0:
                    self._owner[key] = motor
        return w

    def can_turn(self, motor: str) -> bool:
        from robotbench.tdl.check import _motor_can_turn

        return _motor_can_turn(self.mech, motor)

    def reset(self) -> dict[str, list[float]]:
        with self.lock:
            for w in self.worlds.values():
                w.poses = np.repeat(np.eye(4)[None], w.n, axis=0)
            self.angle = {m: 0.0 for m in self.motor_ids}
            return self.changed()

    def step(self, motor: str, speed: float, dt: float) -> dict[str, list[float]]:
        with self.lock:
            w = self.world(motor)
            if w is not None:
                w.step(dt, {motor: speed})
            self.angle[motor] = self.angle.get(motor, 0.0) + speed * dt
            return self.changed()

    def body_matrix(self, iid: str, body: str) -> np.ndarray:
        """World matrix of a part's body now (LDU, LDraw axes)."""
        motor = self._owner.get((iid, body))
        if motor is not None:
            return self.worlds[motor].body_pose(iid, body)
        inst = self.asm.instances[iid]
        return inst.matrix @ inst.part.body(body).matrix

    def matrices(self) -> dict[str, list[float]]:
        out = {}
        for inst in self.asm.placed():
            if inst.hidden:
                continue
            for body in inst.part.bodies:
                iid = inst.id if body.name == "main" else f"{inst.id}.{body.name}"
                m = self.body_matrix(inst.id, body.name)
                out[iid] = [round(float(v), 6) for v in gltf_matrix(m).T.ravel()]
        return out

    def changed(self) -> dict[str, list[float]]:
        now = self.matrices()
        moved = {k: v for k, v in now.items() if self._sent.get(k) != v}
        self._sent = now
        return moved

    def frames(self, motor: str, degrees: float | None, speed: float):
        """Steps of 1/30 s: yields the moved matrices of each frame. ``degrees`` None runs
        until MAX_RUN."""
        speed = abs(float(speed) or DEFAULT_SPEED)
        if degrees is not None and degrees < 0:
            speed = -speed
        total = abs(degrees) / abs(speed) if degrees is not None else MAX_RUN
        if total <= 0:
            return
        n = max(1, int(round(total * FPS)))
        dt = total / n
        if not self._sent:
            self._sent = self.matrices()
        for _ in range(n):
            yield self.step(motor, speed, dt)

    # --- tip wobble ---------------------------------------------------------------------

    def set_tip(self, iid: str, point_gltf) -> bool:
        """Measure the wobble at a clicked point (glTF meters) of the part ``iid``
        ('part' or 'part.body', as the page names it). False if that part isn't one the
        motors move."""
        if iid in self.asm.instances:
            base, body = iid, "main"
        else:
            base, _, body = iid.rpartition(".")
            if base not in self.asm.instances:
                return False
        if self.prefix and not base.startswith(self.prefix):
            return False
        p = C4_INV @ np.array([*map(float, point_gltf[:3]), 1.0])
        local = np.linalg.inv(self.body_matrix(base, body)) @ p
        self.tip = (base, body, local[:3])
        return True

    def wobble(self, motor: str, scale: float | None = None) -> dict | None:
        with self.lock:
            return self._wobble(motor, scale)

    def _wobble(self, motor: str, scale: float | None = None) -> dict | None:
        """How far the tip can move while ``motor`` holds still, at the current pose.

        Returns ``mm`` (the tip's whole travel from one end of the play to the other),
        ``gears`` (gears between the motor and the tip), ``tip`` (glTF point), ``scale``
        and ``lo``/``hi``: the moving parts' matrices at the two ends of their play, with the
        play made ``scale`` times bigger. None when the motor moves nothing."""
        from robotbench.solve.kinematics import _twists

        w = self.world(motor)
        if w is None:
            return None
        sub = w.mech
        view = w._view(w.poses)
        x = _twists(view, {motor: math.degrees(1.0)}, w.drives, w.held).reshape(-1, 6)
        paths = _mesh_paths(view, sub.group_of[(motor, "output")])
        j = backlash_mm()
        tau = {}  # body -> motor turn (rad) that matches the play of the meshes before it
        per_mesh = {}
        for g, path in paths.items():
            total = 0.0
            for k, near in path:
                if k not in per_mesh:
                    per_mesh[k] = _mesh_play(view, x, k, near, j)
                total += per_mesh[k]
            tau[g] = total
        tip = self._tip_point(motor, w, view, paths)
        if tip is None:
            return None
        g, p = tip
        v = x[g, 3:] + np.cross(x[g, :3], p)
        mm = LDU_MM * float(np.linalg.norm(v)) * tau.get(g, 0.0)
        gears = {iid for k, _near in paths.get(g, []) for iid in (view.meshes[k].a,
                                                                   view.meshes[k].b)}
        if scale is None:
            scale = GHOST_SCALE if mm < GHOST_SCALE_BELOW_MM else 1
        from robotbench.solve.kinematics import _step

        lo, hi = {}, {}
        for inst in self.asm.placed():
            if inst.hidden or (self.prefix and not inst.id.startswith(self.prefix)):
                continue
            for body in inst.part.bodies:
                b = sub.group_of.get((inst.id, body.name), 0)
                if b == 0 or tau.get(b, 0.0) <= 0 or np.isnan(x[b]).any():
                    continue
                name = inst.id if body.name == "main" else f"{inst.id}.{body.name}"
                rest = inst.matrix @ body.matrix
                for sign, out in ((-1, lo), (1, hi)):
                    pose = _step(w.poses[b], x[b], sign * scale * tau[b] / 2)
                    out[name] = [round(float(v), 6) for v in gltf_matrix(pose @ rest).T.ravel()]
        tip_gltf = (C4 @ np.array([*p, 1.0]))[:3]
        return {
            "mm": mm,
            "gears": len(gears),
            "tip": [round(float(v), 6) for v in tip_gltf],
            "scale": scale,
            "lo": lo,
            "hi": hi,
        }

    def _tip_point(self, motor, w, view, paths) -> tuple[int, np.ndarray] | None:
        """(body, world point in LDU): the clicked point, else the point of the moving
        parts farthest from the motor's axle with the motor at its start. That point is
        kept on its part, so the tip stays on the same spot as the motor turns."""
        sub = w.mech
        if motor not in self._auto_tip:
            self._auto_tip[motor] = self._farthest(motor, sub)
        for tip in (self.tip, self._auto_tip[motor]):
            if tip is None:
                continue
            iid, body, local = tip
            g = sub.group_of.get((iid, body), 0)
            if g in paths:
                m = self.body_matrix(iid, body)
                return g, (m @ np.array([*local, 1.0]))[:3]
        return None

    def _farthest(self, motor, sub) -> tuple[str, str, np.ndarray] | None:
        """(part, body, point in the body) of the moving parts' point farthest from the
        motor's axle, where placement put them."""
        joint = next(j for j in sub.joints if j.kind == "motor" and j.a[0] == motor)
        axis = joint.axis / (np.linalg.norm(joint.axis) or 1.0)
        best = None
        for inst in self.asm.placed():
            if inst.hidden or (self.prefix and not inst.id.startswith(self.prefix)):
                continue
            for body in inst.part.bodies:
                if sub.group_of.get((inst.id, body.name), 0) == 0:
                    continue
                m = inst.matrix @ body.matrix
                for c in _corners(self.asm, body):
                    d = (m @ c)[:3] - joint.point
                    r = float(np.linalg.norm(d - axis * float(d @ axis)))
                    if best is None or r > best[0]:
                        best = (r, (inst.id, body.name, c[:3]))
        return None if best is None else best[1]


def _corners(asm, body) -> list[np.ndarray]:
    try:
        bb = np.array(asm.catalog.meshes.get(body.ldraw).bbox, float)
    except Exception:  # no mesh: the body's origin
        return [np.array([0.0, 0.0, 0.0, 1.0])]
    return [np.array([a, b, c, 1.0]) for a in bb[:, 0] for b in bb[:, 1] for c in bb[:, 2]]


def _mesh_paths(view, start: int) -> dict[int, list[tuple[int, str]]]:
    """For each body reached from ``start`` (the motor's output) through moving bodies, the
    gear meshes on the way with the fewest meshes: (mesh index, id of the gear on the
    motor's side). Joints cost nothing and meshes cost one, so a body behind a mesh gets
    that mesh's play."""
    adj: dict[int, list[tuple[int, int | None, str | None]]] = {}
    for j in view.joints:
        a, b = view.group_of[j.a], view.group_of[j.b]
        if 0 in (a, b) or a == b:
            continue
        adj.setdefault(a, []).append((b, None, None))
        adj.setdefault(b, []).append((a, None, None))
    for k, gm in enumerate(view.meshes):
        a, b = _gear_group(view, gm.a), _gear_group(view, gm.b)
        if 0 in (a, b):
            continue
        adj.setdefault(a, []).append((b, k, gm.a))
        adj.setdefault(b, []).append((a, k, gm.b))
    best = {start: []}
    todo = deque([start])
    while todo:
        g = todo.popleft()
        for h, k, near in adj.get(g, []):
            path = best[g] + ([(k, near)] if k is not None else [])
            if h not in best or len(path) < len(best[h]):
                best[h] = path
                if k is None:
                    todo.appendleft(h)
                else:
                    todo.append(h)
    return best


def _mesh_play(view, x, k: int, near: str, j: float) -> float:
    """Motor turn (rad) that moves mesh k's driven side as far as its backlash j (mm) lets
    it move with the driving side held: the driven gear turns j / r, and the motor turn
    that matches is that angle over the driven gear's speed with the motor at 1 rad/s.

    The driven gear's own radius and speed are used, so the result for that gear is j / r
    even where the solver's bevel ratio is off: ``mechanism._mesh`` puts a bevel contact
    in the plane of gear a's center, so a 12:20 double bevel pair turns at 0.75, not 0.6."""
    gm = view.meshes[k]
    far = gm.b if near == gm.a else gm.a
    asm = view.asm
    for iid in (far, near):
        gear = asm.instances[iid].part.gear
        if gear.gear_type == "rack":
            continue
        w = x[_gear_group(view, iid), :3]
        if np.isnan(w).any():
            return 0.0
        pitch = float(np.linalg.norm(w)) * gear.radius * LDU_MM  # mm/s
        return j / pitch if pitch > 1e-9 else 0.0
    return 0.0


def wobble_words(mm: float, gears: int) -> tuple[str, str]:
    """The sentence and the hint the Try tab shows for a wobble."""
    if gears == 0:
        return ("The tip moves only when the motor turns. No gears between the motor "
                "and the tip.", "")
    n = f"{mm:.1f}" if mm < 9.95 else f"{mm:.0f}"
    n = n.removesuffix(".0")
    what = "1 gear" if gears == 1 else f"{gears} gears"
    text = (f"The tip can move {n} mm before the motor turns it. "
            f"{what} between the motor and the tip.")
    hint = ""
    if mm >= HINT_FROM_MM:
        hint = ("Fewer gears wobble less." if gears >= 3
                else "Move the arm the last few degrees from the same side every time.")
    return text, hint
