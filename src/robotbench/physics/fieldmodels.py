"""Mission model mechanics for ``FieldWorld``: Dual Lock and dock holds, joint settings with
limits, return springs and detents, and rubber bands (SIM-7 to SIM-10).

The settings come from the environment folder's ``physics.yaml`` (``field_env.read_physics``)
and from environment.yaml's ``release_n``.

Holds (SIM-8, SIM-9). A model with a ``dual-lock`` or ``dock`` mount is a free body held to
the mat by a weld equality. The weld's anchor is on the mat under the center of mass of the
model's root body, so the weight of a model with no moving parts pulls straight down on it.
After each 1 ms substep the weld's force and torque, less the model's weight, are low-pass
filtered with a 10 ms time constant. A hit at top speed gives a 38.7 N peak over 1 ms but
only 3.5 N averaged over 20 ms, and a real Dual Lock patch doesn't let go of a 1 ms tap.
When the filtered force or torque passes the model's limit, the weld turns off, the model
touches the mat again, and a ``release`` event is logged. While it is held, the model's root
body doesn't touch the mat, so the weld carries its weight and the weight can be taken off.
Parts that turn on the root, such as a flap or a linkage, rest on the mat, and the part of
their weight the mat carries makes the force reading that much off. A dock model's
``release`` setting names a joint of the dock and a reading: past it, the model on that dock
is let go.

Grips. A loose body split from a held model (``physics.yaml``'s ``loose_bodies``) is a free
body of its own. Unless its entry says ``grip: none``, a weld to the body it rests on holds
it where it sits, as a friction pin or a stud holds a seed or a tile, and lets go the same
way as a Dual Lock hold: the weld's force less the body's weight, and its torque, are
filtered, and past the grip's limit the weld turns off. A grip that lets go logs no event,
because the body was never fastened; ``FieldWorld.state()["owners"]`` says whether it is
still gripped. The body touches its model through its own hulls the whole time, so part of
its weight can rest on the model, and the force reading can be off by up to that weight.

Joints (SIM-7). A joint that environment.yaml names in a model's ``joints`` takes its range,
damping, friction, return spring and detent from ``physics.yaml``, in the reading's terms:
degrees for a hinge, mm for a slide, 0 as built, and positive the way the mission moves the
part. A detent is a sawtooth torque: within ``width`` degrees of a detent position it pushes
back in proportion to how far the joint has turned, up to ``torque`` at the edge, and past
the edge it lets go and a ``latch`` event is logged. So a latch with a 0.05 N m detent stays
shut under 0.04 N m and opens under 0.06 N m.

Rubber bands (SIM-10) are spatial tendons between two connectors, with ``springlength``
"0 L", so they pull only when stretched past their rest length L, as a rubber band does.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robotbench.physics.world import LDU, TO_MJ, FrictionRange

HELD_MOUNTS = ("dual-lock", "dock")
# Release limits of a Dual Lock patch, as ranges like the friction values. Nobody has
# measured them for the FLL mat; docs/research/backlash-slip-flex.md gives a pull test.
HOLD_FORCE_N = FrictionRange(8.0, 25.0, 15.0)
HOLD_TORQUE_NM = FrictionRange(0.2, 1.0, 0.5)
# A Dual Lock patch is a spread of squares under the model's base. It lets go by sliding or a
# pull straight up, and resists twisting and peeling far more, so both twist and tilt need
# PEEL_FACTOR times the base torque, and a push at bar height doesn't lever a held model
# around one point. The patch radius is a quarter of the base's footprint, since the field
# setup guide's square positions aren't in the repository.
PATCH_SHARE = 0.25
PEEL_FACTOR = 4.0
# Shear limit per Dual Lock square, when physics.yaml lists a model's squares and gives no
# force of its own. Unmeasured, like the other limits; three squares give the 15 N default.
SQUARE_SHEAR_N = 5.0
# Release limits of a grip on a loose body. Nobody has measured them either; a 1 N push
# knocks a seed off its peg or a tile off its stud in the simulation.
GRIP_FORCE_N = FrictionRange(0.3, 3.0, 1.0)
GRIP_TORQUE_NM = FrictionRange(0.005, 0.05, 0.02)
HOLD_TAU_S = 0.010  # time constant of the force filter
WELD = 'solref="0.002 1" solimp="0.99 0.999 0.0005"'


def connector_point(asm, ref: str) -> tuple[str, np.ndarray]:
    """(part id, point in meters, MuJoCo axes, model as built) of "part.connector"."""
    part, _, conn = ref.partition(".")
    inst = asm.instances.get(part)
    if inst is None or inst.matrix is None:
        raise ValueError(f"'{ref}': the model has no placed part '{part}'.")
    c = inst.part.connector(conn) if conn else None
    p = c.center if c is not None else np.zeros(3)
    if conn and c is None:
        raise ValueError(f"'{ref}': {inst.part.name} has no connector '{conn}'.")
    m = inst.matrix
    return part, (TO_MJ @ (m[:3, :3] @ p + m[:3, 3])) * LDU


def add_springs(o, part, springs: dict) -> list[str]:
    """Put each rubber band of ``springs`` into the model's MJCF pieces: a site on each end's
    body and a spatial tendon between them. Returns the tendon names."""
    names = []
    for k, (name, s) in enumerate(sorted((springs or {}).items())):
        ends = []
        for side in ("from", "to"):
            pid, p = connector_point(o.asm, str(s[side]))
            g = o.mech.group_of[(pid, "main")]
            body = part.names["bodies"][g]
            site = f"{o.prefix}s{k}{side[0]}"
            tag = f'<body name="{body}"'
            i = next(i for i, line in enumerate(part.body) if line.strip().startswith(tag))
            pad = part.body[i][: len(part.body[i]) - len(part.body[i].lstrip())]
            part.body.insert(
                i + 1, f'{pad}  <site name="{site}" pos="{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}"/>'
            )
            ends.append((site, p))
        rest = s.get("rest_mm")
        rest = (
            float(rest) / 1000
            if rest is not None
            else float(np.linalg.norm(ends[0][1] - ends[1][1]))
        )
        tn = f"{o.prefix}band{k}"
        part.tendons.append(
            f'<spatial name="{tn}" stiffness="{float(s.get("stiffness", 50.0))}" '
            f'damping="{float(s.get("damping", 0.05))}" springlength="0 {rest:.6f}">'
            f'<site site="{ends[0][0]}"/><site site="{ends[1][0]}"/></spatial>'
        )
        names.append((f"{o.name}.{name}", tn))
    return names


class Hold:
    """One held model, or one gripped loose body: its weld, its limits, and its filtered
    force (N) and torque (N m), which live in the arrays of ``ModelMechanics`` so a substep
    updates them all at once.

    ``name`` is the model's name, or the loose body's "<model>.<body>". ``body`` is the
    MuJoCo body held: the model's root, or the loose body. A grip (``grip``) welds the loose
    body to the body ``on``, and a hold welds the model to the world."""

    def __init__(
        self,
        mech,
        k,
        owner,
        eq,
        geoms,
        force_n,
        torque_nm,
        dock=None,
        name=None,
        body=None,
        on=None,
    ):
        self.mech, self.k = mech, k
        self.owner, self.eq, self.geoms = owner, eq, geoms
        self.force_n, self.torque_nm, self.dock = force_n, torque_nm, dock
        self.name = name or owner.name
        self.body = owner.root if body is None else body
        self.on = on
        self.grip = on is not None

    def _get(name):  # noqa: N805
        return property(
            lambda self: self.mech._state[name][self.k],
            lambda self, v: self.mech._state[name].__setitem__(self.k, v),
        )

    force = _get("force")
    torque = _get("torque")
    tilt = _get("tilt")
    active = _get("active")
    weight = _get("weight")


@dataclass
class Detent:
    name: str  # "<model>.<joint>"
    owner: str
    qadr: int
    dadr: int
    q0: float
    scale: float  # reading per qpos unit, with the sign
    at: list[float]  # detent positions, qpos units
    torque: float
    half: float  # half width, qpos units
    applied: float = 0.0
    inside: int | None = None  # index of the detent the joint sits in


class ModelMechanics:
    """The holds, joint settings and detents of one compiled FieldWorld model."""

    def __init__(self, world):
        import mujoco

        self.w = w = world
        m = w.model
        self.mujoco = mujoco
        fe = w.field
        self.holds: list[Hold] = []
        self.detents: list[Detent] = []
        self.joints: dict[str, tuple[int, int, float, float, str]] = {}
        self.releases: list[tuple[str, int, float, float]] = []  # dock, qadr, q0, threshold
        dock_models = {d.model: d.id for d in fe.env.docks if d.model}
        for pl, o in zip(fe.models, w._owners[1 : 1 + len(fe.models)], strict=True):
            settings: dict = {}
            for mid in pl.ids:
                for k, v in fe.model_physics(mid).items():
                    if isinstance(v, dict) and isinstance(settings.get(k), dict):
                        settings[k] = {**settings[k], **v}
                    else:
                        settings[k] = v
            entry = fe.env.model(pl.name)
            loose = {g for gs in o.loose.values() for g in gs}
            root = f"{o.prefix}b{o.mech.ground}"
            if o.mount in HELD_MOUNTS:
                hold = settings.get("hold") or {}
                force = hold.get("force_n", entry.release_n if entry else None)
                side_mm, squares = fe.duallock(pl.ids)
                if force is None and squares:
                    force = SQUARE_SHEAR_N * len(squares)
                self.holds.append(
                    Hold(
                        self,
                        len(self.holds),
                        o,
                        m.equality(f"{o.prefix}lock").id,
                        # Only the root body lets go of the mat. Loose bodies and parts
                        # that move on the root keep touching it.
                        [
                            m.geom(g).id
                            for gi, g in o.names["hull_geoms"]
                            if gi not in loose and o.names["bodies"][gi] == root
                        ],
                        float(force if force is not None else HOLD_FORCE_N.default),
                        float(hold.get("torque_nm", HOLD_TORQUE_NM.default)),
                        dock=self._dock_of(fe, pl.name) if o.mount == "dock" else None,
                    )
                )
                h = self.holds[-1]
                # The squares in the model's own LDraw frame (LDU), floor at Y = 0.
                h.squares = (
                    np.array([[x, 0.0, z] for x, z, _on in squares], float) if squares else None
                )
                h.side_m = side_mm / 1000.0
                h.torque_given = "torque_nm" in hold
                h.tilt_given = hold.get("tilt_nm")
            grips = fe.loose_settings()
            for name, dd in o.names.get("detached", {}).items():
                grip = (grips.get(name) or {"grip": {}})["grip"]
                if grip is None:
                    continue
                self.holds.append(
                    Hold(
                        self,
                        len(self.holds),
                        o,
                        m.equality(f"{o.prefix}grip{dd['groups'][0]}").id,
                        [],
                        float(grip.get("force_n", GRIP_FORCE_N.default)),
                        float(grip.get("torque_nm", GRIP_TORQUE_NM.default)),
                        name=name,
                        body=m.body(dd["body"]).id,
                        on=m.body(dd["rests_on_body"]).id,
                    )
                )
                if grip.get("out") is not None:
                    v = np.asarray(grip["out"], float)
                    self.holds[-1].out = TO_MJ @ (v / np.linalg.norm(v))
            for mid in pl.ids:
                e = fe.env.model(mid)
                if e is None:
                    continue
                conf = fe.model_physics(mid).get("joints") or {}
                for jname, pid in e.joints.items():
                    if not pid:
                        continue
                    got = self._joint(o, str(pid))
                    if got is None:
                        continue
                    jid, scale = got
                    full = f"{mid}.{jname}"
                    qadr, dadr = int(m.jnt_qposadr[jid]), int(m.jnt_dofadr[jid])
                    q0 = float(m.qpos0[qadr])
                    self.joints[full] = (qadr, dadr, q0, scale, mid)
                    self._apply_joint(jid, q0, scale, conf.get(jname) or {}, full, mid)
                    # A slide that also tilts: its hinge reads in degrees as "<joint>.tilt",
                    # with the range and damping its slides entry gives under tilt.
                    tilt = self._tilt(o, str(pid))
                    if tilt is not None:
                        slide = next(
                            (
                                s
                                for s in (fe.model_physics(mid).get("slides") or {}).values()
                                if str(s.get("part")) == str(pid).strip().lstrip("-").strip()
                            ),
                            {},
                        )
                        tq = int(m.jnt_qposadr[tilt])
                        tname = f"{full}.tilt"
                        self.joints[tname] = (
                            tq,
                            int(m.jnt_dofadr[tilt]),
                            0.0,
                            math.degrees(1.0),
                            mid,
                        )
                        tconf = {
                            k: v
                            for k, v in (slide.get("tilt") or {}).items()
                            if k in ("range", "damping", "friction")
                        }
                        self._apply_joint(
                            tilt, float(m.qpos0[tq]), math.degrees(1.0), tconf, tname, mid
                        )
                rel = fe.model_physics(mid).get("release")
                if rel and mid in dock_models and rel.get("joint"):
                    j = self.joints.get(f"{mid}.{rel['joint']}")
                    if j is not None:
                        self.releases.append(
                            (dock_models[mid], j[0], j[2], float(rel.get("above", 20.0)) / j[3])
                        )
        self._hold_of = np.full(max(1, m.neq), -1, int)
        for k, h in enumerate(self.holds):
            self._hold_of[h.eq] = k
        n = len(self.holds)
        self._state = {
            "force": np.zeros(n),
            "torque": np.zeros(n),
            "tilt": np.zeros(n),
            "active": np.ones(n, bool),
            "weight": np.zeros((n, 3)),
        }
        self._roots = np.array([h.body for h in self.holds], int)
        self._limit_f = np.array([h.force_n for h in self.holds], float)
        for h in self.holds:
            h.tilt_nm = h.torque_nm
            if h.grip:
                continue
            # A Dual Lock patch lets go by sliding or by a pull straight up. Twisting it about
            # the vertical or peeling it up from one side means levering around one point of
            # a spread of squares, so both take PEEL_FACTOR times the base torque: the
            # torque_nm the model's settings give, or the shear limit times the patch radius.
            r = self._patch_radius(h)
            base = (
                h.torque_nm
                if getattr(h, "torque_given", False)
                else max(h.torque_nm, h.force_n * r)
            )
            h.torque_nm = PEEL_FACTOR * base
            tilt = getattr(h, "tilt_given", None)
            h.tilt_nm = float(tilt) if tilt is not None else PEEL_FACTOR * base
        self._limit_t = np.array([h.torque_nm for h in self.holds], float)
        self._limit_tilt = np.array([h.tilt_nm for h in self.holds], float)
        self._grip = np.array([h.grip for h in self.holds], bool)
        # A grip with ``out`` lets go only along that direction, in the frame of the body it
        # rests on: a ring slid onto a bar comes off only toward the bar's free end.
        self._one_way = np.array([getattr(h, "out", None) is not None for h in self.holds], bool)
        self._out = np.array(
            [h.out if getattr(h, "out", None) is not None else np.zeros(3) for h in self.holds],
            float,
        ).reshape(-1, 3)
        self._ons = np.array([h.on if h.on is not None else 0 for h in self.holds], int)
        self._dt = float(m.opt.timestep)
        self._alpha = self._dt / (HOLD_TAU_S + self._dt)

    @staticmethod
    def _dock_of(fe, model_id: str) -> str | None:
        return next((d for d, mid in fe.setup.docks.items() if mid == model_id), None)

    def _joint(self, o, pid: str) -> tuple[int, float] | None:
        """MuJoCo joint id and reading scale (with the sign) of the joint a part id names."""
        sign = -1.0 if pid.strip().startswith("-") else 1.0
        part = pid.strip().lstrip("-").strip()
        g = o.mech.group_of.get((part, "main"))
        jn = o.names["joints"].get(g) if g is not None else None
        if jn is None:
            return None
        j = self.w.model.joint(jn)
        if j.type == 3:
            return j.id, math.degrees(1.0) * sign
        if j.type == 2:
            return j.id, 1000.0 * sign
        return None

    def _tilt(self, o, pid: str) -> int | None:
        """MuJoCo joint id of the tilt hinge of the slide a part id names, if it has one."""
        part = pid.strip().lstrip("-").strip()
        g = o.mech.group_of.get((part, "main"))
        jn = o.names.get("tilts", {}).get(g) if g is not None else None
        return self.w.model.joint(jn).id if jn is not None else None

    def _apply_joint(self, jid: int, q0: float, scale: float, conf: dict, name: str, mid: str):
        m = self.w.model
        dadr = int(m.jnt_dofadr[jid])
        if "range" in conf:
            lo, hi = (q0 + float(v) / scale for v in conf["range"])
            m.jnt_range[jid] = (min(lo, hi), max(lo, hi))
            m.jnt_limited[jid] = 1
            # MuJoCo's default limit is soft in the same way as its friction (below): 10 N
            # pushed M07's 17 g lever slide 21 mm past its 16 mm end, and M13's insert
            # stopped 0.9 mm past its end. The limit is as stiff as contact.
            m.jnt_solref[jid] = (0.002, 1.0)
            m.jnt_solimp[jid] = (0.9999, 0.9999, 0.0005, 0.5, 2.0)
        if "damping" in conf:
            m.dof_damping[dadr] = float(conf["damping"])
        if "friction" in conf:
            m.dof_frictionloss[dadr] = float(conf["friction"])
            # MuJoCo's default friction constraint is soft (0.02 s, impedance 0.9 to 0.95), so
            # a joint crept under a load below its friction: about 20 mm/s per newton on the
            # tree platform's slide. The creep grows as the part's mass shrinks, so the
            # constraint is as stiff as contact with impedance 0.9999, which holds a 0.8 g
            # part to 0.04 mm in a second, the way a jammed collar holds.
            m.dof_solref[dadr] = (0.002, 1.0)
            m.dof_solimp[dadr] = (0.9999, 0.9999, 0.0005, 0.5, 2.0)
        spring = conf.get("spring")
        if spring:
            m.jnt_stiffness[jid] = float(spring.get("stiffness", 0.0))
            m.qpos_spring[int(m.jnt_qposadr[jid])] = q0 + float(spring.get("rest", 0.0)) / scale
        detent = conf.get("detent")
        if detent:
            at = detent.get("at", [0.0])
            at = [at] if isinstance(at, (int, float)) else at
            self.detents.append(
                Detent(
                    name,
                    mid,
                    int(m.jnt_qposadr[jid]),
                    dadr,
                    q0,
                    scale,
                    sorted(q0 + float(a) / scale for a in at),
                    float(detent.get("torque", 0.05)),
                    abs(float(detent.get("width", 10.0)) / 2 / scale),
                )
            )

    # --- reset --------------------------------------------------------------------------------

    def reset(self) -> None:
        """Hold every held model where the reset put it: weld anchors from the current poses,
        welds on, filters cleared, and no mat contact while held."""
        w = self.w
        m, d = w.model, w.data
        self.mujoco.mj_forward(m, d)
        for h in self.holds:
            self.anchor(h)
        for t in self.detents:
            d.qfrc_applied[t.dadr] -= t.applied
            t.applied = 0.0
            t.inside = self._nearest(t, float(d.qpos[t.qadr]))
        self.mujoco.mj_forward(m, d)

    @staticmethod
    def _squares_mj(h) -> np.ndarray | None:
        """A hold's Dual Lock squares in meters and MuJoCo axes, model as built."""
        if getattr(h, "squares", None) is None:
            return None
        from robotbench.physics.world import LDU, TO_MJ

        return h.squares @ TO_MJ.T * LDU

    @classmethod
    def _patch_radius(cls, h) -> float:
        """The radius (m) of a held model's Dual Lock patch. With its squares listed: their
        root-mean-square distance from their center, plus half a square. Without: a
        ``PATCH_SHARE`` of the larger half-size of the base's outline seen from above. At
        least 10 mm either way."""
        sq = cls._squares_mj(h)
        if sq is not None:
            c = sq.mean(0)
            spread = float(np.sqrt(((sq[:, :2] - c[:2]) ** 2).sum(1).mean()))
            return max(0.01, spread + getattr(h, "side_m", 0.0) / 2)
        owner = h.owner
        pts = owner.outline.get(owner.mech.ground)
        if pts is None or not len(pts):
            return 0.01
        half = (pts[:, :2].max(0) - pts[:, :2].min(0)) / 2
        return max(0.01, PATCH_SHARE * float(half.max()))

    def anchor(self, h: Hold) -> None:
        """Hold a model where it is now: its weld anchored on the mat under its center of
        mass, the weld on, its filters cleared, and no mat contact. A grip is anchored at
        the loose body's center of mass, on the body it rests on. Run ``mj_forward`` first,
        so the poses are current."""
        from robotbench.physics.field import HELD

        m, d = self.w.model, self.w.data
        b = h.body
        if h.grip:
            p = d.subtree_com[b].copy()
            on = h.on
            q1, q2 = d.xquat[b], d.xquat[on]
            rel = np.zeros(4)
            self.mujoco.mju_mulQuat(rel, np.array([q1[0], -q1[1], -q1[2], -q1[3]]), q2)
            m.eq_data[h.eq, 0:3] = d.xmat[on].reshape(3, 3).T @ (p - d.xpos[on])
            m.eq_data[h.eq, 3:6] = d.xmat[b].reshape(3, 3).T @ (p - d.xpos[b])
            m.eq_data[h.eq, 6:10] = rel
            d.eq_active[h.eq] = 1
            h.active = True
            h.force = h.torque = h.tilt = 0.0
            h.weight = -float(m.body_subtreemass[b]) * np.asarray(m.opt.gravity, float)
            return
        # At the center of its Dual Lock squares when physics.yaml lists them, else under
        # the root body's own center of mass, not under the parts that turn on it. Body
        # frames sit at the model's frame as built, so the root's pose carries the squares.
        sq = self._squares_mj(h)
        if sq is not None:
            c = d.xmat[b].reshape(3, 3) @ sq.mean(0) + d.xpos[b]
            anchor = np.array([c[0], c[1], 0.0])
        else:
            com = d.xipos[b]
            anchor = np.array([com[0], com[1], 0.0])
        r = d.xmat[b].reshape(3, 3)
        q = d.xquat[b]
        m.eq_data[h.eq, 0:3] = anchor
        m.eq_data[h.eq, 3:6] = r.T @ (anchor - d.xpos[b])
        m.eq_data[h.eq, 6:10] = [q[0], -q[1], -q[2], -q[3]]
        d.eq_active[h.eq] = 1
        h.active = True
        h.force = h.torque = h.tilt = 0.0
        h.weight = -float(m.body_subtreemass[b]) * np.asarray(m.opt.gravity, float)
        m.geom_contype[h.geoms] = HELD.contype
        m.geom_conaffinity[h.geoms] = HELD.conaffinity

    @staticmethod
    def _nearest(t: Detent, q: float) -> int | None:
        k = int(np.argmin([abs(q - a) for a in t.at]))
        return k if abs(q - t.at[k]) < t.half else None

    # --- every substep ------------------------------------------------------------------------

    def before_step(self) -> None:
        """Set each detent's torque for the coming substep."""
        d = self.w.data
        for t in self.detents:
            q = float(d.qpos[t.qadr])
            k = int(np.argmin([abs(q - a) for a in t.at]))
            x = q - t.at[k]
            tau = -t.torque * x / t.half if abs(x) < t.half else 0.0
            d.qfrc_applied[t.dadr] += tau - t.applied
            t.applied = tau
            now = k if abs(x) < t.half else None
            if t.inside is not None and now is None:
                self.w._events.append(
                    {
                        "kind": "latch",
                        "time_s": float(d.time),
                        "model": t.owner,
                        "joint": t.name,
                        "value": True,
                        "reading": (q - t.q0) * t.scale,
                        "bodies": [t.name],
                    }
                )
            t.inside = now

    def after_step(self) -> None:
        """Filter each active weld's force and torque, and let go of the ones past their
        limit."""
        d = self.w.data
        st = self._state
        a = self._alpha
        ne = d.ne
        rows = None
        if ne and d.body_awake[self._roots].any():
            which = self._hold_of[d.efc_id[:ne]]
            rows = np.flatnonzero(which >= 0)
        if rows is None or not len(rows):
            # Every held model sleeps: nothing pulls on its weld.
            st["force"] *= 1 - a
            st["torque"] *= 1 - a
            st["tilt"] *= 1 - a
            return
        # Equality rows come first, in equality order, and a weld's six rows come together:
        # three of force, then three of rotation, in world axes. The rotation rows read
        # twice the torque.
        f = d.efc_force[rows].reshape(-1, 6)
        k = which[rows[::6]]
        trans = f[:, :3] - st["weight"][k]
        rot = f[:, 3:] / 2
        n = len(self.holds)
        f_now, t_now, tilt_now = np.zeros(n), np.zeros(n), np.zeros(n)
        # A hold lets go by sliding (horizontal force) or a pull straight up, not by being
        # pushed down onto the mat. An upward pull reads as a negative vertical force here.
        shear = np.sqrt((trans[:, :2] * trans[:, :2]).sum(1))
        pull = np.maximum(0.0, -trans[:, 2])
        grip = self._grip[k]
        whole = np.sqrt((trans * trans).sum(1))
        f_now[k] = np.where(grip, whole, np.maximum(shear, pull))
        one = self._one_way[k]
        if one.any():
            # The weld pushes back against a pull, so a pull out along ``out`` reads as a
            # force against it.
            r = d.xmat[self._ons[k[one]]].reshape(-1, 3, 3)
            out = np.einsum("nij,nj->ni", r, self._out[k[one]])
            f_now[k[one]] = np.maximum(0.0, -(trans[one] * out).sum(1))
        # Twist is torque about the vertical, tilt about a horizontal axis. A grip keeps one
        # torque limit for both.
        twist = np.abs(rot[:, 2])
        tilt = np.sqrt((rot[:, :2] * rot[:, :2]).sum(1))
        t_now[k] = np.where(grip, np.sqrt((rot * rot).sum(1)), twist)
        tilt_now[k] = np.where(grip, 0.0, tilt)
        st["force"] += a * (f_now - st["force"])
        st["torque"] += a * (t_now - st["torque"])
        st["tilt"] += a * (tilt_now - st["tilt"])
        over = st["active"] & (
            (st["force"] > self._limit_f)
            | (st["torque"] > self._limit_t)
            | (st["tilt"] > self._limit_tilt)
        )
        for i in np.flatnonzero(over):
            h = self.holds[int(i)]
            if h.force > h.force_n:
                why = "force"
            elif h.torque > h.torque_nm:
                why = "torque"
            else:
                why = "tilt"
            self.release(h, why)

    def release(self, h: Hold, why: str) -> None:
        """Turn a hold's weld off and let the model touch the mat."""
        from robotbench.physics.field import FIELD

        w = self.w
        m, d = w.model, w.data
        d.eq_active[h.eq] = 0
        h.active = False
        if h.grip:
            return
        m.geom_contype[h.geoms] = FIELD.contype
        m.geom_conaffinity[h.geoms] = FIELD.conaffinity
        w._events.append(
            {
                "kind": "release",
                "time_s": float(d.time),
                "model": h.owner.name,
                "why": why,
                "force_n": float(h.force),
                "torque_nm": float(h.torque),
                "tilt_nm": float(h.tilt),
                "dock": h.dock,
                "bodies": [h.owner.name],
            }
        )

    # --- every tick -----------------------------------------------------------------------------

    def tick(self) -> None:
        """Let go of a model on a dock whose release joint passed its reading."""
        if not self.releases:
            return
        d = self.w.data
        for dock, qadr, q0, threshold in self.releases:
            q = float(d.qpos[qadr]) - q0
            if (threshold > 0 and q > threshold) or (threshold < 0 and q < threshold):
                for h in self.holds:
                    if h.active and h.dock == dock:
                        self.release(h, "lever")

    # --- keeping the field through a rebuild ----------------------------------------------

    def save(self) -> dict:
        """Each hold's anchor, state and filters, by model name, for ``load`` after the
        MuJoCo model is built again."""
        m = self.w.model
        return {
            h.name: (m.eq_data[h.eq].copy(), h.active, h.force, h.torque, h.weight.copy())
            for h in self.holds
        }

    def load(self, saved: dict) -> None:
        from robotbench.physics.field import FIELD, HELD

        m, d = self.w.model, self.w.data
        for h in self.holds:
            got = saved.get(h.name)
            if got is None:
                continue
            m.eq_data[h.eq] = got[0]
            h.active, h.force, h.torque, h.weight = got[1:]
            d.eq_active[h.eq] = int(h.active)
            if h.grip:
                continue
            cls = HELD if h.active else FIELD
            m.geom_contype[h.geoms] = cls.contype
            m.geom_conaffinity[h.geoms] = cls.conaffinity
        for t in self.detents:
            t.applied = 0.0
            t.inside = self._nearest(t, float(d.qpos[t.qadr]))

    # --- export and import ----------------------------------------------------------------

    def export(self) -> dict:
        """Each hold as plain data: whether it still holds, and its weld's anchor."""
        m = self.w.model
        return {
            h.name: {"held": bool(h.active), "weld": [float(v) for v in m.eq_data[h.eq]]}
            for h in self.holds
        }

    def restore(self, state: dict) -> None:
        """Holds from ``export``: a model that came loose stays loose, and one still held
        keeps its anchor."""
        m = self.w.model
        saved = {}
        for h in self.holds:
            s = state.get(h.name)
            if s is None:
                continue
            weld = np.asarray(s.get("weld", m.eq_data[h.eq]), float)
            weight = -float(m.body_subtreemass[h.body]) * np.asarray(m.opt.gravity, float)
            saved[h.name] = (weld, bool(s.get("held", True)), 0.0, 0.0, weight)
        self.load(saved)
