"""Unplanned contact and robot events for ``FieldWorld`` (SIM-45 to SIM-47).

``EventTracker.substep`` runs after every 1 ms substep that has a contact between the robot
and the field, and keeps the largest normal force of each pair of robot geom and field
body. Because the robot never sleeps, every such contact is in ``data.contact``.
``EventTracker.tick`` runs once per 10 ms hub tick and turns what the substeps saw into
events. It writes plain dicts to the
world's event list, which ``FieldWorld.events`` hands out once each and
``physics.fieldstate.field_events`` turns into ``FieldEvent`` items.

Each event is a dict with ``kind`` and ``time_s``, and these keys by kind:

- contact: the robot touched a mission model, a piece or a wall. It is logged when it
  ends, after 50 ms without contact. ``end_s``, ``bodies`` (robot part, field body),
  ``model``, ``robot_part`` and ``peak_force_n``.
- stuck: the drive motors turned more than 90 degrees in 1 s while the hub moved less than
  5 mm and turned less than 5 degrees. ``time_s`` is the start of that second.
  ``detected_s``, ``bodies`` and ``model``, what the robot touches.
- tip: the hub tilted past 45 degrees. ``tilt_deg`` and ``bodies``.
- wheel-lift: a tire was off the mat for more than 50 ms. ``time_s`` is when it lifted.
  ``tire`` and ``bodies``.
- snag: a motor that drives no wheel sat at its torque limit, under 10% of its reference
  speed, for more than 200 ms while its parts touched the field. ``motor``, ``model`` and
  ``bodies``.

Each stuck, tip, wheel-lift and snag event is logged once, when it starts. ``state()``
says whether the robot is stuck or tipped now. A contact's force is the largest normal force
of any substep, and a contact that comes and goes within one tick is still logged. The
wheel-lift, stuck, tip and snag checks read the state at the end of each tick.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

CONTACT_GAP_S = 0.05  # a contact event closes after this long without contact
STUCK_WINDOW_S = 1.0
STUCK_TURN_DEG = 90.0
STUCK_MOVE_MM = 5.0
STUCK_HEADING_DEG = 5.0
LIFT_S = 0.05
SNAG_S = 0.2
SNAG_SPEED = 0.1  # a snagged motor turns at under this fraction of its reference speed


class EventTracker:
    """Contact, stuck, tip, wheel-lift and snag events of one FieldWorld. Make a new one
    after the MuJoCo model is built again."""

    def __init__(self, world):
        import mujoco

        self.w = w = world
        m = w.model
        robot = w._owners[0]
        self.floor = w._floor
        self.tires = sorted(w._tires)
        self.is_robot, self.is_field = w._is_robot, w._is_field
        # The robot's motors: drive motors turn a tire, the others drive arms.
        tire_bodies = {int(m.geom_bodyid[g]) for g in self.tires}
        self.drive: list[str] = []
        self.arms: dict[str, set[int]] = {}
        meshes = [(f"j{ga}", f"j{gb}") for _k, _e, _t, ga, gb, *_ in robot.names["meshes"]]
        for motor, (jn, _s) in robot.names["motors"].items():
            bodies = self._driven(m, jn, meshes)
            if bodies & tire_bodies:
                self.drive.append(motor)
            else:
                self.arms[motor] = bodies
        self.drive_q = np.array([w._jadr[mo][0] for mo in self.drive], int)
        # Robot parts by body, to name the part nearest a contact.
        self.parts: dict[int, list[tuple[str, np.ndarray]]] = {}
        from robotbench.physics.world import _mj

        for iid, inst in w.asm.instances.items():
            if inst.matrix is None or inst.hidden:
                continue
            g = w.mech.group_of.get((iid, "main"))
            if g is None:
                continue
            b = robot.bodies[g]
            self.parts.setdefault(b, []).append((iid, _mj(inst.matrix[:3, 3])))
        self.geom_body = m.geom_bodyid
        self.hub_body = None
        if w.hub_id is not None:
            self.hub_body = robot.bodies[w.mech.group_of[(w.hub_id, "main")]]
        self._labels: dict[int, str] | None = None
        self.mujoco = mujoco
        self.force = np.zeros(6)
        self.sub: dict[tuple[int, int], tuple[float, int, int, np.ndarray]] = {}
        self.reset()

    @staticmethod
    def _driven(m, jn: str, meshes: list[tuple[str, str]]) -> set[int]:
        """MuJoCo bodies a motor joint turns, through the gear meshes coupled to it."""
        joints = {jn}
        grew = True
        while grew:
            grew = False
            for a, b in meshes:
                if (a in joints) != (b in joints):
                    joints |= {a, b}
                    grew = True
        roots = set()
        for j in joints:
            try:
                roots.add(int(m.jnt_bodyid[m.joint(j).id]))
            except KeyError:
                continue
        out = set(roots)
        for k in range(m.nbody):
            p = k
            while p > 0 and p not in roots:
                p = int(m.body_parentid[p])
            if p in roots:
                out.add(k)
        return out

    def reset(self) -> None:
        self.sub = {}
        self.open: dict[tuple[int, int], dict] = {}
        self.history: deque = deque()
        self.stuck = False
        self.tipped = False
        self.lifted: dict[int, float] = {}
        self.lift_told: set[int] = set()
        self.snag_since: dict[str, float] = {}
        self.snag_told: set[str] = set()
        self.touching: list[str] = []

    # --- names ------------------------------------------------------------------------------

    def label(self, gid: int) -> str:
        """The environment's name for a field geom's body: "<model>.<body>", the model id,
        or "wall"."""
        if self._labels is None:
            w = self.w
            if getattr(w, "_adapter", None) is None:
                from robotbench.physics.fieldstate import FieldStateAdapter

                w._adapter = FieldStateAdapter(w)
            self._labels = {g: names[0] for g, names in w._adapter.geom_names.items() if names}
        return self._labels.get(int(gid), "field")

    def robot_part(self, gid: int, pos: np.ndarray) -> str:
        """The robot part nearest a contact point on robot geom gid."""
        w, d = self.w, self.w.data
        tire = w._tires.get(int(gid))
        if tire is not None:
            return tire
        b = int(self.geom_body[gid])
        parts = self.parts.get(b)
        if not parts:
            return "robot"
        local = d.xmat[b].reshape(3, 3).T @ (pos - d.xpos[b])
        return min(parts, key=lambda p: float(np.sum((p[1] - local) ** 2)))[0]

    # --- once per tick --------------------------------------------------------------------

    def substep(self) -> None:
        """Keep the largest normal force of each robot-field contact pair in this substep."""
        d = self.w.data
        n = d.ncon
        if not n:
            return
        c = d.contact
        g1, g2 = c.geom1[:n], c.geom2[:n]
        rob, fld = self.is_robot, self.is_field
        mask = (rob[g1] & fld[g2]) | (fld[g1] & rob[g2])
        if not mask.any():
            return
        idx = np.flatnonzero(mask)
        # With elliptic friction cones, a contact's first constraint row is its normal force.
        forces = d.efc_force[c.efc_address[idx]]
        a, b = g1[idx], g2[idx]
        ra = rob[a]
        r, f = np.where(ra, a, b), np.where(ra, b, a)
        fb = self.geom_body[f]
        # The robot resting on the mat makes about 100 contacts each substep, so the
        # strongest contact of each (robot geom, field body) pair is found with numpy, the
        # first one in contact order on a tie, and only those reach the loop below.
        order = np.lexsort((np.arange(len(idx)), -forces, fb, r))
        rs, fs = r[order], fb[order]
        first = np.ones(len(order), bool)
        first[1:] = (rs[1:] != rs[:-1]) | (fs[1:] != fs[:-1])
        # New pairs go into the dict in the order they first appear, as events follow it.
        starts = np.flatnonzero(first)
        seen = np.minimum.reduceat(order, starts)
        pos = c.pos
        sub = self.sub
        for j in order[starts[np.argsort(seen, kind="stable")]].tolist():
            force = float(forces[j])
            key = (int(r[j]), int(fb[j]))
            got = sub.get(key)
            if got is None or force > got[0]:
                sub[key] = (force, key[0], int(f[j]), pos[idx[j]].copy())

    def tick(self) -> None:
        w = self.w
        d = w.data
        t = float(w.time)
        n = d.ncon
        on_floor: set[int] = set()
        hits, self.sub = self.sub, {}
        if n:
            c = d.contact
            g1, g2 = c.geom1[:n], c.geom2[:n]
            rob, fld = self.is_robot, self.is_field
            mask = (rob[g1] & fld[g2]) | (fld[g1] & rob[g2])
            if mask.any():
                w.peak_overlap = max(w.peak_overlap, float(-c.dist[:n][mask].min()))
            fl = (g1 == self.floor) | (g2 == self.floor)
            for i in np.flatnonzero(fl):
                on_floor.add(int(g1[i]) if g1[i] != self.floor else int(g2[i]))
        self._contacts(t, hits)
        self._stuck(t)
        self._tip(t)
        self._lift(t, on_floor)
        self._snag(t, hits)

    def _emit(self, e: dict) -> None:
        self.w._events.append(e)

    def _contacts(self, t: float, hits: dict) -> None:
        touching = []
        for key, (force, r, f, pos) in hits.items():
            ev = self.open.get(key)
            if ev is None:
                field = self.label(f)
                part = self.robot_part(r, pos)
                ev = self.open[key] = {
                    "kind": "contact",
                    "time_s": t,
                    "end_s": t,
                    "bodies": [f"robot.{part}", field],
                    "model": field.split(".", 1)[0],
                    "robot_part": part,
                    "peak_force_n": force,
                }
            ev["end_s"] = t
            ev["peak_force_n"] = max(ev["peak_force_n"], force)
            touching.append(ev["bodies"][1])
        self.touching = sorted(set(touching))
        for key in [k for k, ev in self.open.items() if t - ev["end_s"] > CONTACT_GAP_S]:
            self._emit(self.open.pop(key))

    def flush(self) -> None:
        """Log the contacts still open, as if they ended now."""
        for key in list(self.open):
            self._emit(self.open.pop(key))

    def _hub(self) -> tuple[np.ndarray, float]:
        w = self.w
        b = w._owners[0].root
        xm = w.data.xmat[b].reshape(3, 3)
        return w.data.xpos[b][:2].copy(), math.degrees(math.atan2(xm[1, 0], xm[0, 0]))

    def _stuck(self, t: float) -> None:
        if not len(self.drive_q):
            return
        q = np.degrees(self.w.data.qpos[self.drive_q])
        pos, heading = self._hub()
        self.history.append((t, q, pos, heading))
        while len(self.history) > 1 and t - self.history[1][0] >= STUCK_WINDOW_S - 1e-9:
            self.history.popleft()
        t0, q0, p0, h0 = self.history[0]
        if t - t0 < STUCK_WINDOW_S - 1e-9:
            return
        turned = float(np.abs(q - q0).max())
        moved = float(np.linalg.norm(pos - p0)) * 1000
        dh = abs((heading - h0 + 180) % 360 - 180)
        now = turned > STUCK_TURN_DEG and moved < STUCK_MOVE_MM and dh < STUCK_HEADING_DEG
        if now and not self.stuck:
            hit = next((b for b in self.touching), "")
            self._emit(
                {
                    "kind": "stuck",
                    "time_s": t0,
                    "detected_s": t,
                    "bodies": ["robot", *self.touching],
                    "model": hit.split(".", 1)[0],
                }
            )
        self.stuck = now

    def _tip(self, t: float) -> None:
        from robotbench.physics.field import TIP_DEG

        w = self.w
        if self.hub_body is None:
            return
        # The hub's up axis as built is +z, and "up" is against the tilted gravity, as
        # ``FieldWorld.hub_angles`` measures it.
        g = w.model.opt.gravity
        up = w.data.xmat[self.hub_body].reshape(3, 3)[:, 2]
        c = -float(up @ g) / max(float(np.linalg.norm(g)), 1e-9)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, c))))
        now = tilt > TIP_DEG
        if now and not self.tipped:
            self._emit({"kind": "tip", "time_s": t, "tilt_deg": tilt, "bodies": ["robot"]})
        self.tipped = now

    def _lift(self, t: float, on_floor: set[int]) -> None:
        for g in self.tires:
            if g in on_floor:
                self.lifted.pop(g, None)
                self.lift_told.discard(g)
                continue
            since = self.lifted.setdefault(g, t)
            if t - since > LIFT_S and g not in self.lift_told:
                self.lift_told.add(g)
                tire = self.w._tires[g]
                self._emit(
                    {
                        "kind": "wheel-lift",
                        "time_s": since,
                        "tire": tire,
                        "bodies": [f"robot.{tire}"],
                    }
                )

    def _snag(self, t: float, hits: dict) -> None:
        w = self.w
        refs = getattr(w, "_refs", {}) or {}
        for motor, bodies in self.arms.items():
            ref = refs.get(motor)
            touch = [
                (r, f, pos)
                for (_r, _b), (_force, r, f, pos) in hits.items()
                if int(self.geom_body[r]) in bodies
            ]
            snagged = False
            if ref is not None and touch and abs(ref[1]) >= 1.0:
                stall, _ = w._motor_limits(motor)
                tau = abs(float(w.data.ctrl[w._act[motor]]))
                speed = abs(w.motor_angle(motor)[1])
                snagged = tau >= 0.98 * stall and speed < SNAG_SPEED * abs(ref[1])
            if not snagged:
                self.snag_since.pop(motor, None)
                self.snag_told.discard(motor)
                continue
            since = self.snag_since.setdefault(motor, t)
            if t - since > SNAG_S and motor not in self.snag_told:
                self.snag_told.add(motor)
                r, f, pos = touch[0]
                field = self.label(f)
                self._emit(
                    {
                        "kind": "snag",
                        "time_s": since,
                        "motor": motor,
                        "model": field.split(".", 1)[0],
                        "bodies": [f"robot.{self.robot_part(r, pos)}", field],
                    }
                )
