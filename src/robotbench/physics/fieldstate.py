"""FieldWorld's state as the ``FieldState`` and ``FieldEvent`` that scoring and the rules read.

``FieldStateAdapter`` maps the rigid bodies of each mission model in MuJoCo onto the bodies
and joints that ``environment.yaml`` names, so the names are the ones in
``robotbench.environment.state``: ``m03.rock`` for a body, ``m03.flag`` for a joint, ``robot``
for the robot and ``mat`` for the mat.

Bodies. A model entry's ``bodies`` lists TDL part ids. A body is every rigid group that
holds one of those parts, plus every group that hangs from such a group in the model's
joint tree and isn't named by another body, such as the pins in a beam. Groups that no body
reaches go to the body called ``base`` if the entry has one. A body whose parts aren't in
the file, or that lists no parts, isn't reported, so the conditions on it fail. A body's
frame is the frame of its first named group, whose axes start as the model's axes turned
to its heading, and its box is the smallest box in that frame around the body's parts.

Joints. A model entry's ``joints`` names the TDL part id of the part that moves. The reading
is the joint between that part's rigid group and the group it hangs from: degrees for a
hinge and mm for a slide, 0 at the start. A part id written with a leading ``-`` reverses
the sign, so the reading grows in the direction the mission moves the part.

Contacts. Two bodies touch when MuJoCo reports a contact between them, sleeping bodies
included (``FieldWorld.contact_geoms``), when they share a rigid group, when a joint joins
them directly, or while a grip holds a loose body to the body it rests on. A model body
touches the mat when its lowest point is within ``MAT_GAP_MM`` of the mat, because the root
of a model held by Dual Lock doesn't touch the mat in MuJoCo. A loose body split from a
model (``FieldWorld.loose_bodies``) has kind "piece" and touches the mat only through
MuJoCo's contacts. The robot is one body, ``robot``, and the border walls are ``wall``.

Areas. Each reported body and the robot get a relation to every outline area, from the
outline of their parts seen from above. Areas fixed to a model are left to the scoring,
which measures them from the body boxes.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import numpy as np

from robotbench.environment.state import BodyState, FieldEvent, FieldState

MAT_GAP_MM = 1.0
RELATION = {"inside": "completely", "partly": "partly", "outside": "outside"}


@dataclass
class _Body:
    name: str
    owner: object  # field._Owner
    groups: list[int]
    frame: int  # the group whose frame is the body's frame
    kind: str


def _parse_part(pid: str) -> tuple[str, float]:
    pid = str(pid).strip()
    if pid.startswith("-"):
        return pid[1:].strip(), -1.0
    return pid, 1.0


class FieldStateAdapter:
    """Turns one FieldWorld's MuJoCo state into FieldStates. Build it once per world."""

    def __init__(self, world):
        from robotbench.physics.world import _tree, group_points, hull_points

        self.world = world
        m = world.model
        fe = world.field
        env = fe.env
        owners = {o.name: o for o in world._owners}
        self.bodies: list[_Body] = []
        self.joints: list[tuple[str, int, float]] = []  # name, qpos address, scale
        self.fixed_pairs: set[frozenset[str]] = set()
        self.grip_pairs: dict[str, list[str]] = {}
        geom_names: dict[int, list[str]] = {}
        self._points: dict[tuple[str, int], np.ndarray] = {}
        for pl in fe.models:
            o = owners[pl.name]
            mech = o.mech
            tree, _loops = _tree(mech)
            entries = [env.model(i) for i in pl.ids]
            claimed: dict[int, list[str]] = {}
            first: dict[str, int] = {}
            for e in entries:
                for bname, parts in e.bodies.items():
                    name = f"{e.id}.{bname}"
                    for pid in parts:
                        g = mech.group_of.get((_parse_part(pid)[0], "main"))
                        if g is None:
                            continue
                        names = claimed.setdefault(g, [])
                        if name not in names:
                            names.append(name)
                        first[name] = min(first.get(name, g), g)
            base = next((f"{e.id}.base" for e in entries if "base" in e.bodies), None)
            fallback = [base] if base else []
            owner_of: dict[int, list[str]] = {}
            for g in range(len(mech.bodies)):
                h = g
                while h is not None and h not in claimed:
                    h = tree[h].parent
                owner_of[g] = claimed[h] if h is not None else fallback
            if base and base not in first:
                first[base] = mech.ground
            kind = "piece" if pl.mount == "loose" else "model"
            for e in entries:
                for bname in e.bodies:
                    name = f"{e.id}.{bname}"
                    groups = [g for g, ns in owner_of.items() if name in ns]
                    if groups:
                        # A loose body split from a held model is a piece of its own.
                        k = "piece" if name in o.loose else kind
                        self.bodies.append(_Body(name, o, groups, first.get(name, groups[0]), k))
                for jname, pid in e.joints.items():
                    part, sign = _parse_part(pid)
                    g = mech.group_of.get((part, "main"))
                    jn = o.names["joints"].get(g) if g is not None else None
                    if jn is None:
                        continue
                    j = m.joint(jn)
                    if j.type == 3:  # hinge
                        scale = math.degrees(1.0)
                    elif j.type == 2:  # slide
                        scale = 1000.0
                    else:
                        continue
                    self.joints.append((f"{e.id}.{jname}", int(m.jnt_qposadr[j.id]), scale * sign))
                    # A slide that also tilts reads its turn in degrees as "<joint>.tilt".
                    tn = o.names.get("tilts", {}).get(g)
                    if tn is not None:
                        t = m.joint(tn)
                        self.joints.append(
                            (f"{e.id}.{jname}.tilt", int(m.jnt_qposadr[t.id]), math.degrees(1.0))
                        )
            # Bodies that share a rigid group or are joined by a joint touch.
            for names in owner_of.values():
                for a, b in itertools.combinations(sorted(set(names)), 2):
                    self.fixed_pairs.add(frozenset((a, b)))
            joined = [(g, b.parent) for g, b in tree.items() if b.joint is not None]
            joined += list(o.names["loops"])
            for ga, gb in joined:
                for a in owner_of[ga]:
                    for b in owner_of[gb]:
                        if a != b:
                            self.fixed_pairs.add(frozenset((a, b)))
            # Contacts on a group no body reaches count for the model as a whole.
            whole = [entries[0].id]
            # A gripped loose body touches the body it rests on while the grip holds.
            for name, dd in o.names.get("detached", {}).items():
                self.grip_pairs[name] = [n for n in owner_of[dd["rests_on"]] or whole if n != name]
            for g, gname in o.names["hull_geoms"]:
                geom_names[m.geom(gname).id] = owner_of[g] or whole
            for g in range(len(mech.bodies)):
                if not owner_of[g]:
                    continue  # in no reported body
                pts = o.outline.get(g)
                if pts is None:
                    pts = hull_points(group_points(o.asm, mech, g), 32)
                if pts is not None:
                    self._points[(o.name, g)] = pts
        # Equipment and team pieces: one body each, named after the owner.
        for o in world._owners[1 + len(fe.models) :]:
            groups = list(range(len(o.mech.bodies)))
            self.bodies.append(_Body(o.name, o, groups, o.mech.ground, o.kind))
            for _g, gname in o.names["hull_geoms"]:
                geom_names[m.geom(gname).id] = [o.name]
            for g in groups:
                pts = o.outline.get(g)
                if pts is None:
                    pts = hull_points(group_points(o.asm, o.mech, g), 32)
                if pts is not None:
                    self._points[(o.name, g)] = pts
        robot = world._owners[0]
        for gid in list(world._tires) + world._balls + world._robot_hulls:
            geom_names[gid] = ["robot"]
        geom_names[world._floor] = ["mat"]
        for gid in world._walls:
            geom_names[gid] = ["wall"]
        self.geom_names = geom_names
        self.robot = robot
        self.homes = env.homes()

    # --- geometry ---------------------------------------------------------------------------

    def _world_points(self, o, groups, xpos, xmat) -> np.ndarray:
        pts = []
        for g in groups:
            p = self._points.get((o.name, g))
            if p is None:
                p = o.outline.get(g)
            if p is None:
                continue
            b = o.bodies[g]
            pts.append(p @ xmat[b].reshape(3, 3).T + xpos[b])
        return np.vstack(pts) * 1000 if pts else np.zeros((0, 3))

    def _box(self, o, groups, frame, xpos, xmat):
        """The box around the groups in the axes of group ``frame``: center (mm), rotation,
        half size (mm), and the outline points it was measured from (mm)."""
        b = o.bodies[frame]
        r = xmat[b].reshape(3, 3)
        pts = self._world_points(o, groups, xpos, xmat)
        if not len(pts):
            pts = xpos[b][None, :] * 1000
        local = (pts - xpos[b] * 1000) @ r
        lo, hi = local.min(0), local.max(0)
        center = xpos[b] * 1000 + r @ ((lo + hi) / 2)
        half = np.maximum((hi - lo) / 2, 0.5)
        return tuple(float(v) for v in center), r.copy(), tuple(float(v) for v in half), pts

    # --- the robot and what it touches ------------------------------------------------------

    def touching_robot(self, data=None) -> list[_Body]:
        """The field bodies touching the robot now, from ``data.contact``. The robot never
        sleeps, so its contacts are all there."""
        d = self.world.data if data is None else data
        n = d.ncon
        if not n:
            return []
        g1, g2 = d.contact.geom1[:n], d.contact.geom2[:n]
        names = self.geom_names
        held: set[str] = set()
        for a, b in zip(g1.tolist(), g2.tolist(), strict=True):
            na, nb = names.get(a, ()), names.get(b, ())
            if "robot" in na:
                held.update(nb)
            elif "robot" in nb:
                held.update(na)
        held -= {"robot", "mat", "wall"}
        return [b for b in self.bodies if b.name in held]

    def robot_boxes(self) -> list:
        """The robot's box, then the box of each field body touching it, as
        ``robotbench.environment.geometry.Box`` items in mat coordinates."""
        from robotbench.environment.geometry import Box

        d = self.world.data
        robot = self.robot
        c, r, half, _ = self._box(robot, list(robot.outline), robot.mech.ground, d.xpos, d.xmat)
        out = [Box(c, half, r, "robot")]
        xpos = self.world.model_xpos(d)  # loose bodies at their model's origin
        for body in self.touching_robot(d):
            c, r, half, _ = self._box(body.owner, body.groups, body.frame, xpos, d.xmat)
            out.append(Box(c, half, r, body.name))
        return out

    def _part_points(self) -> list[tuple[int, str, np.ndarray, np.ndarray]]:
        """For each robot part: its body group, its id, its hull points as built (m,
        MuJoCo axes) and its rotation as built in MuJoCo axes. Worked out once."""
        if getattr(self, "_robot_parts", None) is None:
            from robotbench.physics.world import LDU, TO_MJ, hull_points

            robot = self.robot
            asm = robot.mech.asm
            parts = []
            for g in robot.outline:
                for iid, bname in robot.mech.bodies[g]:
                    inst = asm.instances[iid]
                    if inst.hidden or inst.matrix is None:
                        continue
                    body = inst.part.body(bname)
                    mesh = asm.catalog.meshes.get(body.ldraw)
                    if mesh is None or not len(mesh.positions):
                        continue
                    m = inst.matrix @ body.matrix
                    pts = (mesh.positions.astype(float) @ m[:3, :3].T + m[:3, 3]) @ TO_MJ.T * LDU
                    hull = hull_points(pts)
                    rot = TO_MJ @ m[:3, :3] @ TO_MJ.T
                    parts.append((g, iid, pts if hull is None else hull, rot))
            self._robot_parts = parts
        return self._robot_parts

    def robot_part_boxes(self) -> list:
        """One box per robot part, in the part's own axes and named by its id, then the box
        of each field body touching the robot. A rule that names the part outside an area,
        such as the launch check, gets nearly the answer the part shapes give, where the
        single box around the whole robot, or one around an L-shaped attachment, reaches
        well past the parts."""
        from robotbench.environment.geometry import Box

        d = self.world.data
        robot = self.robot
        out = []
        for g, iid, pts, rot in self._part_points():
            b = robot.bodies[g]
            r = d.xmat[b].reshape(3, 3)
            world = (pts @ r.T + d.xpos[b]) * 1000
            axes = r @ rot
            local = world @ axes
            lo, hi = local.min(0), local.max(0)
            center = axes @ ((lo + hi) / 2)
            half = np.maximum((hi - lo) / 2, 0.5)
            out.append(
                Box(tuple(float(v) for v in center), tuple(float(v) for v in half), axes, iid)
            )
        xpos = self.world.model_xpos(d)  # loose bodies at their model's origin
        for body in self.touching_robot(d):
            c, r, half, _ = self._box(body.owner, body.groups, body.frame, xpos, d.xmat)
            out.append(Box(c, half, r, body.name))
        return out

    def robot_areas(self, areas: list[str] | None = None) -> dict[str, str]:
        """For each area, "completely", "partly" or "outside": where the robot and every
        body touching it lie, from their outlines seen from above. "completely" needs all of
        them completely inside, and "outside" all of them outside."""
        from robotbench.physics.field import area_relation, outline

        w = self.world
        d = w.data
        robot = self.robot
        outlines = [self._world_points(robot, list(robot.outline), d.xpos, d.xmat)[:, :2]]
        xpos = w.model_xpos(d)  # loose bodies at their model's origin
        for body in self.touching_robot(d):
            pts = self._world_points(body.owner, body.groups, xpos, d.xmat)
            if len(pts):
                outlines.append(pts[:, :2])
        outlines = [outline(xy) for xy in outlines]
        out = {}
        for name in areas if areas is not None else list(w.field.areas):
            poly = w.field.areas.get(name)
            if poly is None:
                continue
            rel = {area_relation(xy, poly, True) for xy in outlines}
            if rel == {"inside"}:
                out[name] = "completely"
            elif rel == {"outside"}:
                out[name] = "outside"
            else:
                out[name] = "partly"
        return out

    # --- the state --------------------------------------------------------------------------

    def state(self) -> FieldState:
        from robotbench.physics.field import TIP_DEG, area_relation, outline

        w = self.world
        d = w.awake_data()  # sleeping bodies included
        st = FieldState(time_s=float(w.time), docks=dict(w.field.setup.docks))
        outlines: dict[str, np.ndarray] = {}
        lowest: dict[str, float] = {}
        removed = set(w._removed)
        # Most mission bodies rest, and many sleep, so a body whose MuJoCo bodies haven't
        # moved since the last call reuses its box, outline and area relations. The start box
        # only changes at a reset.
        cache = self.__dict__.setdefault("_body_cache", {})
        start = self.__dict__.setdefault("_start_cache", {})
        start_key = id(w.start_xpos)
        relations: dict[str, dict] = {}
        xpos = w.model_xpos(d)  # loose bodies at their model's origin
        for body in self.bodies:
            if body.owner.name in removed or body.name in removed:
                continue
            ids = sorted({body.owner.bodies[g] for g in body.groups if g in body.owner.bodies})
            sig = np.concatenate([d.xpos[ids].ravel(), d.xmat[ids].ravel()]).round(7).tobytes()
            hit = cache.get(body.name)
            if hit is not None and hit[0] == sig:
                _, c, r, half, pts, xy, rel = hit
            else:
                c, r, half, pts = self._box(body.owner, body.groups, body.frame, xpos, d.xmat)
                xy = outline(pts[:, :2]) if len(pts) else None
                rel = {}
                cache[body.name] = (sig, c, r, half, pts, xy, rel)
            s0 = start.get(body.name)
            if s0 is None or s0[0] != start_key:
                c0, r0, _, _ = self._box(
                    body.owner, body.groups, body.frame, w.start_xpos, w.start_xmat
                )
                s0 = start[body.name] = (start_key, c0, r0)
            st.add(BodyState(body.name, c, r, half, body.kind, s0[1], s0[2]))
            if len(pts):
                outlines[body.name] = xy
                relations[body.name] = rel
                lowest[body.name] = float(pts[:, 2].min())
        robot = self.robot
        groups = list(robot.outline)
        c, r, half, pts = self._box(robot, groups, robot.mech.ground, d.xpos, d.xmat)
        st.add(BodyState("robot", c, r, half, "robot"))
        outlines["robot"] = outline(pts[:, :2])
        relations["robot"] = {}
        for j, adr, scale in self.joints:
            st.joints[j] = float(d.qpos[adr] - w.model.qpos0[adr]) * scale
        for pair in self.fixed_pairs:
            if not any(n.split(".", 1)[0] in removed or n in removed for n in pair):
                st.contacts.add(pair)
        for h in w._mech.holds:
            if h.grip and h.active and h.name not in removed:
                for other in self.grip_pairs.get(h.name, []):
                    st.touch(h.name, other)
        for name, z in lowest.items():
            # A held model never touches the mat in MuJoCo, so this test stands in for it.
            # A loose body is a free body, and MuJoCo reports its contacts with the mat.
            if z <= MAT_GAP_MM and name not in w._loose:
                st.touch(name, "mat")
        pairs = w.contact_geoms(d)
        if len(pairs):
            for a, b in {(int(x), int(y)) for x, y in pairs}:
                for na in self.geom_names.get(a, ()):
                    for nb in self.geom_names.get(b, ()):
                        if na != nb:
                            st.touch(na, nb)
        for name, xy in outlines.items():
            rel = relations[name]
            for area, poly in w.field.areas.items():
                if area not in rel:
                    rel[area] = RELATION[area_relation(xy, poly, True)]
                st.areas[(name, area)] = rel[area]
        held = [n for n in st.touching_any("robot") if n in outlines and n not in ("mat", "wall")]
        for home in self.homes:
            if home not in w.field.areas:
                continue
            if all(st.areas.get((n, home)) == "completely" for n in ["robot", *held]):
                st.home = home
                break
        st.tipped = w.hub_angles()["tilt_deg"] > TIP_DEG
        return st


# FieldWorld's event kinds that FieldEvent spells differently.
KINDS = {"tip": "tipped"}
# The key a FieldEvent carries for each kind, when the event has no "key" of its own.
KEYS = {
    "contact": "model",
    "stuck": "model",
    "snag": "model",
    "release": "model",
    "wheel-lift": "tire",
    "latch": "joint",
}


def field_events(events: list[dict]) -> list[FieldEvent]:
    """FieldWorld's plain event dicts as FieldEvents. Keys follow FieldEvent's fields, and
    ``time`` is accepted for ``time_s``.

    ``tip`` becomes ``tipped``. FieldEvent's kinds don't list ``wheel-lift``, ``snag``,
    ``release`` and ``latch`` yet, so those keep FieldWorld's names. ``key`` is the model
    for a contact, stuck, snag or release event, the tire for a wheel lift and the joint
    for a latch, as ``physics.fieldevents`` and ``physics.fieldmodels`` describe them.
    """
    out = []
    for e in events:
        if isinstance(e, FieldEvent):
            out.append(e)
            continue
        kind = str(e.get("kind", "contact"))
        key = e.get("key")
        if key is None:
            key = e.get(KEYS.get(kind, ""), "")
        force = e.get("peak_force_n", e.get("force_n"))
        out.append(
            FieldEvent(
                time_s=float(e.get("time_s", e.get("time", 0.0))),
                kind=KINDS.get(kind, kind),
                key=str(key or ""),
                value=bool(e.get("value", True)),
                bodies=tuple(e.get("bodies", ())),
                peak_force_n=None if force is None else float(force),
                text=str(e.get("text", "")),
            )
        )
    return out
