"""Dynamics with MuJoCo: MJCF export, motor models, sensors and floor mats.

The model is built from the mechanism's rigid bodies. A spanning tree of the joint graph
becomes the MuJoCo body tree, and every joint left over closes a loop through two
``connect`` equality constraints on its axis. Coordinates convert from LDraw (LDU, -Y up)
to MuJoCo (meters, +Z up) as (x, z, -y) * 0.0004.

Idle bodies (pins, axles and bushes that only spin in place) are folded into a neighbor's
body by default (``BuildOptions.fold_idle``, ``fold_hosts``), and so are bodies welded to
the root. Every body frame starts at the model frame, so a folded group's pose is its
host's pose, and ``MujocoWorld.body_id`` maps each group to its MuJoCo body.

In ``MujocoWorld`` only wheels, tires, balls and the floor collide. Connected parts touch
everywhere, and contacts between them add nothing but cost. ``mechanism_xml`` can also give
every rigid body a convex hull, which ``physics.field.FieldWorld`` uses for a robot on an
FLL field. Masses come from each part's mesh hull at ABS density with a fill factor, except
electronics, which use their measured masses.

Motors are torque actuators. Each hub tick (10 ms) a PD controller tracks the position and
speed the hub's motion profile asks for, limited by a straight torque-speed line from the
LEGO fact sheets: stall torque at standstill, falling to zero at the no-load speed.
"""

from __future__ import annotations

import copy
import math
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.solve.mechanism import Mechanism

LDU = 0.0004
TO_MJ = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)  # LDraw axes -> MuJoCo axes
ABS_DENSITY = 1040.0  # kg/m^3
FILL = 0.35  # solid fraction of a part's convex hull
MASS_KG = {
    "spike-hub": 0.170,
    "spike-large-motor": 0.068,
    "spike-medium-motor": 0.048,
    "spike-color-sensor": 0.020,
    "spike-distance-sensor": 0.025,
    "spike-force-sensor": 0.020,
}
# Stall torque (N m) and no-load speed (deg/s) at 7.2 V, from the LEGO fact sheets.
MOTOR = {"spike-large-motor": (0.25, 1050.0), "spike-medium-motor": (0.18, 1110.0)}
KP, KD = 0.04, 0.0006  # N m per degree, N m per deg/s
TIMESTEP = 0.001


@dataclass(frozen=True)
class FrictionRange:
    """A sliding friction coefficient that nobody has measured yet: a range to test across
    and the value used when nothing is drawn."""

    low: float
    high: float
    default: float


# Sliding friction per material pair (SIM-6). None of these are measured for LEGO parts on
# an FLL mat; docs/research/backlash-slip-flex.md gives the sources and a tilt test to
# measure each one. "rubber-mat" is the tire grip that Realism.tire_mu sets.
FRICTION = {
    "rubber-mat": FrictionRange(0.6, 1.0, 0.85),
    "rubber-plastic": FrictionRange(0.5, 0.9, 0.7),
    "plastic-mat": FrictionRange(0.2, 0.45, 0.3),
    "plastic-plastic": FrictionRange(0.2, 0.5, 0.35),
    "plastic-wood": FrictionRange(0.25, 0.5, 0.35),
    "rubber-wood": FrictionRange(0.5, 0.9, 0.7),
}


@dataclass
class Realism:
    """Effects that make a simulated robot behave like a real one, so designs can be
    tested for robustness. Zero values give an ideal machine.

    backlash_mm: circular backlash per gear mesh, along the pitch circle. No measured value
        exists for LEGO gears; 0.1 mm is a placeholder until someone measures it.
    tire_mu: sliding friction of tires on the mat. 0.85 is soft rubber on a dry hard floor.
    caster_mu: sliding friction of a caster ball.
    tire_torsion: turning friction of a tire on the floor, in meters: the radius of the
        contact patch it acts like. A 14 mm wide tire with a patch about 5 mm long works out
        to about 0.0017 m, so a spin turn in place reaches about 341 of 360 degrees.
    mesh_backlash_mm: backlash for each gear mesh in ``mech.meshes`` order. It replaces
        backlash_mm for the meshes it covers.
    tire_mu_each: tire friction for single wheel or tire instances, by instance id. It
        replaces tire_mu for the tires it names.
    wheel_radius_scale: scale on the radius of every wheel and tire, 1 for new tires.
    motor_torque_scale, motor_speed_scale: scales on each motor's stall torque and no-load
        speed, 1 for a full battery.
    gravity_tilt_deg, gravity_tilt_toward_deg: tilt of the gravity vector, and the direction
        (degrees from +x, counterclockwise) it tilts toward, which is downhill.
    friction: sliding friction for the other material pairs, by FRICTION key. Only
        FieldWorld uses it, because MujocoWorld has nothing but tires and casters.
    gear_restitution: how much of their closing speed two gear teeth keep when they meet
        across the backlash gap (SIM-49). 0 stops them dead, as before; the default comes
        from ``GEAR_RESTITUTION``.

    The sensor fields below are read by the hub's ``SensorModel`` (``spike/hub.py``). All of
    them default to an exact sensor. ``docs/research/backlash-slip-flex.md`` gives the
    ranges and their sources.

    gyro_bias_dps: rate (deg/s) the yaw reading gains while the hub stands still.
    gyro_scale: the yaw reading's turn per real turn, 1.01 for a hub that reads 363.6
        degrees for a full turn.
    gyro_noise_dps: standard deviation (deg/s) of the rate noise on each 10 ms reading.
    reflection_noise: standard deviation, in points, of each reflection reading.
    light_offset: points added to every reflection reading by the room light.
    distance_noise_mm, distance_bias_mm: standard deviation and constant error of each
        distance reading.
    """

    backlash_mm: float = 0.1
    tire_mu: float = 0.85
    caster_mu: float = 0.1
    tire_torsion: float = 0.002
    mesh_backlash_mm: list[float] | None = None
    tire_mu_each: dict[str, float] = field(default_factory=dict)
    wheel_radius_scale: float = 1.0
    motor_torque_scale: float = 1.0
    motor_speed_scale: float = 1.0
    gravity_tilt_deg: float = 0.0
    gravity_tilt_toward_deg: float = 0.0
    friction: dict[str, float] = field(
        default_factory=lambda: {k: r.default for k, r in FRICTION.items() if k != "rubber-mat"}
    )
    gear_restitution: float = 0.3
    gyro_bias_dps: float = 0.0
    gyro_scale: float = 1.0
    gyro_noise_dps: float = 0.0
    reflection_noise: float = 0.0
    light_offset: float = 0.0
    distance_noise_mm: float = 0.0
    distance_bias_mm: float = 0.0

    def to_dict(self) -> dict:
        """Every field as plain numbers, lists and dicts, for a YAML or JSON file."""
        import dataclasses

        return copy.deepcopy(dataclasses.asdict(self))

    @staticmethod
    def from_dict(data: dict) -> Realism:
        """A Realism from ``to_dict`` output. Fields the dict leaves out keep their
        defaults, and an unknown key raises KeyError."""
        import dataclasses

        names = {f.name for f in dataclasses.fields(Realism)}
        bad = sorted(set(data) - names)
        if bad:
            raise KeyError(f"{', '.join(bad)} isn't a Realism field.")
        return Realism(**copy.deepcopy(dict(data)))

    def sensors_exact(self) -> bool:
        """True when every sensor field has its exact default."""
        return (
            self.gyro_bias_dps == 0
            and self.gyro_scale == 1
            and self.gyro_noise_dps == 0
            and self.reflection_noise == 0
            and self.light_offset == 0
            and self.distance_noise_mm == 0
            and self.distance_bias_mm == 0
        )

    def lash(self, k: int) -> float:
        """Backlash (mm) of gear mesh k."""
        if self.mesh_backlash_mm is not None and k < len(self.mesh_backlash_mm):
            return float(self.mesh_backlash_mm[k])
        return self.backlash_mm

    def tire(self, iid: str) -> float:
        return float(self.tire_mu_each.get(iid, self.tire_mu))

    def gravity(self) -> np.ndarray:
        """The gravity vector (m/s^2) in MuJoCo axes."""
        t, d = math.radians(self.gravity_tilt_deg), math.radians(self.gravity_tilt_toward_deg)
        return 9.81 * np.array([math.sin(t) * math.cos(d), math.sin(t) * math.sin(d), -math.cos(t)])


IDEAL = Realism(backlash_mm=0.0, tire_mu=1.0, caster_mu=0.1)

# Coefficient of restitution of ABS gear teeth meeting across the backlash gap. It is
# unmeasured; docs/research/backlash-slip-flex.md gives the range and a drop test.
GEAR_RESTITUTION = FrictionRange(0.1, 0.5, 0.3)
TOOTH_TIMECONST = 0.002  # s, the stiffness of teeth in contact, as the stiff limit had


def tooth_solref(restitution: float) -> tuple[float, float]:
    """MuJoCo solref (time constant, damping ratio) for a backlash tendon's limit, so teeth
    that meet bounce back with the given coefficient of restitution. A damped spring keeps
    e = exp(-pi z / sqrt(1 - z^2)) of its speed, so z = -ln e / sqrt(pi^2 + ln^2 e)."""
    e = min(max(float(restitution), 0.0), 0.99)
    if e <= 0:
        return TOOTH_TIMECONST, 1.0
    le = math.log(e)
    return TOOTH_TIMECONST, -le / math.sqrt(math.pi**2 + le * le)


def set_tooth_bounce(model, restitution: float) -> None:
    """Give every backlash tendon of the model the limit of ``tooth_solref``. Backlash
    tendons are the ones named "lash<k>", with any prefix."""
    ref = tooth_solref(restitution)
    for t in range(model.ntendon):
        name = model.tendon(t).name
        if name.rsplit("_", 1)[-1].startswith("lash") or name.startswith("lash"):
            model.tendon_solref_lim[t] = ref


def _mj(p: np.ndarray) -> np.ndarray:
    return (TO_MJ @ p) * LDU


def tilt_angles(r: np.ndarray) -> tuple[float, float, float]:
    """(yaw, pitch, roll) in degrees of a hub turned by rotation r (LDraw axes) from how
    it was built."""
    yaw = math.degrees(math.atan2(r[0, 2], r[2, 2]))
    pitch = math.degrees(math.asin(max(-1, min(1, -r[1, 2]))))
    roll = math.degrees(math.atan2(r[1, 0], r[1, 1]))
    return yaw, pitch, roll


@dataclass
class Body:
    group: int
    parent: int | None
    joint: object | None  # mechanism Joint linking to the parent
    children: list[int] = field(default_factory=list)


def fold_hosts(mech: Mechanism) -> list[int]:
    """The MuJoCo body that each body group goes into when idle bodies are folded.

    An idle body (``mech.idle``: a pin, axle or bush that only spins in place) goes into its
    first neighbor in ``mech.joints`` order, following that neighbor to its own host when it
    was folded first. Its joint to the host disappears, and its joints to other groups
    become joints between the host and those groups. Every other group is its own host.
    The ground is never folded, and an idle body with no joints stays a body of its own.
    """
    host = list(range(len(mech.bodies)))

    def find(g: int) -> int:
        while host[g] != g:
            g = host[g]
        return g

    adj: dict[int, list[int]] = {}
    for j in mech.joints:
        a, b = mech.group_of[j.a], mech.group_of[j.b]
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)
    for g in mech.idle:
        if g == mech.ground:
            continue
        for n in adj.get(g, []):
            h = find(n)
            if h != g:
                host[g] = h
                break
    return [find(g) for g in range(len(mech.bodies))]


JOINT_TYPES = {"revolute": "hinge", "motor": "hinge", "prismatic": "slide", "spherical": "ball"}


def fold_welded(mech: Mechanism, host: list[int]) -> list[int]:
    """``host`` with every body that the tree welds to its parent put into that parent.

    A body group that no chain of joints links to the ground is welded to the root, as
    are the held-rigid parts of a mission model. Such a body moves with the root, so it
    goes into the root body and keeps its own collision hull there. A moving part that
    hangs from the root then no longer touches those parts, because MuJoCo skips contacts
    between a body and its parent.
    """
    bodies, _ = _tree(mech, host)

    def top(g: int) -> int:
        b = bodies[g]
        while b.parent is not None and (b.joint is None or b.joint.kind not in JOINT_TYPES):
            b = bodies[b.parent]
        return b.group

    return [top(h) for h in host]


def _tree(mech: Mechanism, host: list[int] | None = None) -> tuple[dict[int, Body], list]:
    """The body tree and the joints that close loops. With ``host`` (from ``fold_hosts``),
    the tree has one body per host, and a joint between two groups of one host is left
    out."""
    hosts = host or list(range(len(mech.bodies)))
    root = hosts[mech.ground]
    bodies = {root: Body(root, None, None)}
    loops = []
    adj: dict[int, list] = {}
    for j in mech.joints:
        a, b = hosts[mech.group_of[j.a]], hosts[mech.group_of[j.b]]
        if a == b:
            continue
        adj.setdefault(a, []).append((j, b))
        adj.setdefault(b, []).append((j, a))
    q = deque([root])
    used = set()
    while q:
        g = q.popleft()
        for j, other in adj.get(g, []):
            if id(j) in used:
                continue
            used.add(id(j))
            if other in bodies:
                loops.append(j)
                continue
            bodies[other] = Body(other, g, j)
            bodies[g].children.append(other)
            q.append(other)
    # A group of bodies that no chain of joints links to the root, such as a slider held
    # only by contact, is welded to the root by its largest body, and the joints inside the
    # group are kept. Welding each of its bodies alone lost those joints: M13's young trees
    # turn on a pin in a slider that nothing pins to the base.
    unreached = [g for g in range(len(mech.bodies)) if hosts[g] == g and g not in bodies]
    size = {g: 0 for g in unreached}
    for g, h in enumerate(hosts):
        if h in size:
            size[h] += len(mech.bodies[g])
    while unreached:
        comp, todo = {unreached[0]}, [unreached[0]]
        while todo:
            for _j, other in adj.get(todo.pop(), []):
                if other not in comp and other not in bodies:
                    comp.add(other)
                    todo.append(other)
        top = max(sorted(comp), key=lambda g: size.get(g, 0))
        bodies[top] = Body(top, root, None)  # welded to the root
        bodies[root].children.append(top)
        q = deque([top])
        while q:
            g = q.popleft()
            for j, other in adj.get(g, []):
                if id(j) in used:
                    continue
                used.add(id(j))
                if other in bodies:
                    loops.append(j)
                    continue
                bodies[other] = Body(other, g, j)
                bodies[g].children.append(other)
                q.append(other)
        unreached = [g for g in unreached if g not in bodies]
    return bodies, loops


_HULL_VOLUME: dict[tuple[str, int], float] = {}


def _part_inertia(asm, iid: str, bname: str, cat):
    """Mass (kg), center (m, MuJoCo world) and inertia about the center (kg m^2)."""
    inst = asm.instances[iid]
    body = inst.part.body(bname)
    mesh = cat.meshes.get(body.ldraw)
    m = inst.matrix @ body.matrix
    pts = mesh.positions.astype(float) @ m[:3, :3].T + m[:3, 3]
    pm = (pts @ TO_MJ.T) * LDU if len(pts) else np.zeros((1, 3))
    lo, hi = pm.min(0), pm.max(0)
    ext = np.maximum(hi - lo, 1e-4)
    if inst.part.name in MASS_KG:
        mass = MASS_KG[inst.part.name] * (0.85 if bname == "main" else 0.15)
    else:
        # The hull's volume doesn't change when the part turns or moves, so it is kept per
        # mesh. A model with a thousand parts uses a few dozen meshes.
        key = (body.ldraw, len(pts))
        vol = _HULL_VOLUME.get(key)
        if vol is None:
            try:
                from scipy.spatial import ConvexHull

                vol = ConvexHull(pm).volume
            except Exception:
                vol = float(np.prod(ext))
            _HULL_VOLUME[key] = vol
        mass = max(vol * ABS_DENSITY * FILL, 1e-4)
    c = (lo + hi) / 2
    inertia = (
        mass
        / 12.0
        * np.diag([ext[1] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[1] ** 2])
    )
    return mass, c, inertia


def _group_inertia(asm, mech: Mechanism, g: int | list[int]):
    """Mass, center and inertia about the center of body group g, or of several groups
    together."""
    total, mc, items = 0.0, np.zeros(3), []
    for gi in [g] if isinstance(g, int) else g:
        for iid, bname in mech.bodies[gi]:
            items.append(_part_inertia(asm, iid, bname, asm.catalog))
    for mass, c, _i in items:
        total += mass
        mc += mass * c
    com = mc / max(total, 1e-9)
    inert = np.zeros((3, 3))
    for mass, c, i in items:
        d = c - com
        inert += i + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total, com, inert


@dataclass(frozen=True)
class GeomClass:
    """Contact settings shared by one kind of collision geom."""

    contype: int = 1
    conaffinity: int = 1
    priority: int = 0
    group: int = 0
    solref: str = ""
    solimp: str = ""

    def attrs(self) -> str:
        s = f'contype="{self.contype}" conaffinity="{self.conaffinity}"'
        if self.priority:
            s += f' priority="{self.priority}"'
        if self.group:
            s += f' group="{self.group}"'
        if self.solref:
            s += f' solref="{self.solref}"'
        if self.solimp:
            s += f' solimp="{self.solimp}"'
        return s


PLAIN = GeomClass()
WHEEL_KINDS = ("wheel", "tire", "ball")
MAX_HULL_VERTS = 48  # vertices kept in one body's collision hull


@dataclass
class BuildOptions:
    """How ``mechanism_xml`` writes one mechanism. The defaults give the robot-only world
    of ``to_mjcf``, where tires and caster balls collide and nothing else does.

    prefix: put in front of every body, joint, geom, tendon and equality name, so several
        mechanisms fit in one model.
    root_pos, root_quat: pose of the root body ("x y z", "w x y z").
    hulls: give every rigid body one convex hull geom built from its parts' meshes (SIM-4).
        Wheels, tires and balls stay out of the hull while ``primitives`` is on.
    primitives: cylinders for wheels and tires and spheres for caster balls.
    skip_contained: leave out a hull that lies inside another body's hull, such as a pin
        in a beam. It can't touch anything before the outer hull does.
    switchable_lash: write every gear mesh as both a joint equality and a backlash tendon,
        so a reset can pick either one without compiling the model again.
    actuators: add a torque actuator per motor.
    named: name every collision geom.
    fold_idle: put each idle body (a pin, axle or bush that only spins in place) into a
        neighbor's MuJoCo body, as ``fold_hosts`` describes, and each body welded to the
        root into the root, as ``fold_welded`` describes. A folded group's parts keep their
        own pose, which is the host's, and ``names["bodies"]`` maps the group to the
        host's body. The idle spin adds nothing a program or a sensor can see. Folding
        takes the Advanced Driving Base from 131 degrees of freedom to 26.
    """

    prefix: str = ""
    free: bool = False
    root_pos: str = ""
    root_quat: str = ""
    hulls: bool = False
    primitives: bool = True
    skip_contained: bool = False
    # With skip_contained, keep the hulls of parts that turn or slide on a joint of their own.
    # Mission models set it: their moving parts start inside other hulls and move out.
    keep_moving_hulls: bool = False
    switchable_lash: bool = False
    actuators: bool = True
    named: bool = False
    fold_idle: bool = True
    tire: GeomClass = PLAIN
    hull: GeomClass = PLAIN
    hull_friction: float = 0.35
    # split: give a body several hulls when its parts fill less than 30% of its one hull,
    #     as ``physics.collision.body_shapes`` describes.
    # shapes: hand-named collision shapes by part id or pattern (``collision.Shape``).
    split: bool = False
    shapes: dict | None = None
    # Split a body whose parts fill less than this share of its hull (physics.collision).
    # None uses collision.SPLIT_FILL.
    split_fill: float | None = None
    # Hulls per split body at most (physics.collision). None uses collision.MAX_PIECES.
    max_pieces: int | None = None
    # detach: name -> body groups. Each entry becomes one free body of its own, beside the
    #     root instead of under it, starting at the root's pose. Joints between its groups
    #     and the rest are left out, and its hulls are cut where they overlap the rest's
    #     hulls (``collision.separate``), so it can rest on the mechanism and slide off.
    #     ``names["detached"]`` gives each one's body, free joint and groups, and where its
    #     frame sits: at its center of mass, so ``data.xpos`` of a detached body is there,
    #     not at the model's origin.
    # detach_hull: contact settings of the detached bodies' hulls; None uses ``hull``.
    # detach_overlap: name -> how far (m) a detached body's cut hulls still overlap the
    #     rest, so they touch from the start; ``collision.REST_OVERLAP_M`` when not given.
    detach: dict | None = None
    # touch: (part id, part id) pairs that collide through explicit pairs, each part by a
    #     hull of its own, although MuJoCo skips contacts between a body and its parent:
    #     a trap that turns on a pin at the end of a lever and rests on that lever.
    touch: tuple[tuple[str, str], ...] = ()
    detach_hull: GeomClass | None = None
    detach_overlap: dict | None = None
    # moving_hull: contact settings of the hulls of every body but the root and the
    #     detached ones; None uses ``hull``.
    moving_hull: GeomClass | None = None


@dataclass
class MechanismXml:
    """MJCF pieces for one mechanism, to be joined into a model."""

    body: list[str]
    assets: list[str]
    equalities: list[str]
    tendons: list[str]
    actuators: list[str]
    names: dict


def group_points(
    asm, mech: Mechanism, g: int, skip: tuple[str, ...] = (), only: tuple[str, str] | None = None
) -> np.ndarray:
    """Mesh vertices (m, MuJoCo axes, model as built) of the parts in body group g, or of
    the one (part, body) ``only`` names."""
    pts = []
    for iid, bname in mech.bodies[g]:
        if only is not None and (iid, bname) != only:
            continue
        inst = asm.instances[iid]
        if inst.part.kind in skip or inst.hidden or inst.matrix is None:
            continue
        body = inst.part.body(bname)
        mesh = asm.catalog.meshes.get(body.ldraw)
        if mesh is None or not len(mesh.positions):
            continue
        m = inst.matrix @ body.matrix
        p = mesh.positions.astype(float) @ m[:3, :3].T + m[:3, 3]
        pts.append(p @ TO_MJ.T * LDU)
    return np.vstack(pts) if pts else np.zeros((0, 3))


def hull_points(pts: np.ndarray, max_verts: int = MAX_HULL_VERTS) -> np.ndarray | None:
    """Vertices of a simplified convex hull of the points, or None for too few points.

    The hull keeps at most max_verts of its vertices, picked farthest first, so the
    corners stay and rounded edges lose detail. A flat set of points gets 0.25 mm of
    thickness on each side, because MuJoCo needs a hull with volume.
    """
    if len(pts) < 4:
        return None
    from scipy.spatial import ConvexHull

    pts = np.unique(np.round(pts, 4), axis=0)
    if len(pts) < 4:
        return None
    ext = pts.max(0) - pts.min(0)
    if ext.max() < 1e-4:
        return None
    for ax in np.flatnonzero(ext < 5e-4):
        off = np.zeros(3)
        off[ax] = 2.5e-4
        pts = np.vstack([pts - off, pts + off])
    try:
        v = pts[ConvexHull(pts).vertices]
    except Exception:
        return None
    if len(v) > max_verts:
        c = v.mean(0)
        keep = [int(np.argmax(np.linalg.norm(v - c, axis=1)))]
        d = np.linalg.norm(v - v[keep[0]], axis=1)
        while len(keep) < max_verts:
            k = int(np.argmax(d))
            keep.append(k)
            d = np.minimum(d, np.linalg.norm(v - v[k], axis=1))
        v = v[keep]
    return v


def _inside(points: np.ndarray, hull: np.ndarray, tol: float = 5e-4, eq=None) -> bool:
    from scipy.spatial import ConvexHull

    if eq is None:
        try:
            eq = ConvexHull(hull).equations
        except Exception:
            return False
    return bool(np.all(points @ eq[:, :3].T + eq[:, 3] <= tol))


def _contained(
    hulls: dict[int, np.ndarray], tol: float = 5e-4, keep: set[int] | frozenset = frozenset()
) -> list[int]:
    """Bodies whose hull lies inside another body's hull, smallest first, as the hulls are
    removed one at a time. A box test picks the candidates, so a model with hundreds of
    bodies runs the exact test only on the pairs whose boxes nest. Bodies in ``keep`` are
    never removed, though they can still hide others."""
    from scipy.spatial import ConvexHull

    keys = sorted(hulls, key=lambda g: np.ptp(hulls[g], axis=0).prod())
    lo = {g: hulls[g].min(0) for g in keys}
    hi = {g: hulls[g].max(0) for g in keys}
    eqs: dict[int, np.ndarray | None] = {}
    alive = set(keys)
    out = []
    for g in keys:
        if g in keep:
            continue
        for o in keys:
            if o == g or o not in alive:
                continue
            if np.any(lo[g] < lo[o] - tol) or np.any(hi[g] > hi[o] + tol):
                continue
            if o not in eqs:
                try:
                    eqs[o] = ConvexHull(hulls[o]).equations
                except Exception:
                    eqs[o] = None
            if eqs[o] is not None and _inside(hulls[g], hulls[o], tol, eqs[o]):
                alive.discard(g)
                out.append(g)
                break
    return out


def _primitives(
    asm, mech: Mechanism, g: int, real: Realism, opts: BuildOptions
) -> list[tuple[str, str, str, str]]:
    """(kind, instance id, geom name, MJCF geom) for the wheels, tires and balls in
    body group g. The name is empty unless ``opts.named``."""
    out = []
    for iid, bname in mech.bodies[g]:
        inst = asm.instances[iid]
        kind = inst.part.kind
        if kind not in WHEEL_KINDS:
            continue
        mesh = asm.catalog.meshes.get(inst.part.body(bname).ldraw)
        bb = mesh.bbox
        center = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
        ext = bb[1] - bb[0]
        c = _mj(center)
        kind = "ball" if kind == "ball" else "tire"
        gname = f"{opts.prefix}{kind}{g}_{len(out)}" if opts.named else ""
        name = f'name="{gname}" ' if gname else ""
        if kind == "ball":
            r = float(ext.max()) / 2 * LDU
            geom = (
                f'<geom {name}type="sphere" size="{r:.5f}" '
                f'pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" '
                f'friction="{real.caster_mu} 0.005 0.0001" {opts.tire.attrs()}/>'
            )
        else:
            axis_local = np.zeros(3)
            axis_local[int(np.argmin(ext))] = 1.0
            axis = TO_MJ @ (inst.matrix[:3, :3] @ axis_local)
            r = float(np.sort(ext)[-1]) / 2 * LDU * real.wheel_radius_scale
            half = float(ext.min()) / 2 * LDU
            p0, p1 = c - axis * half, c + axis * half
            geom = (
                f'<geom {name}type="cylinder" size="{r:.5f}" fromto="{p0[0]:.5f} {p0[1]:.5f} '
                f'{p0[2]:.5f} {p1[0]:.5f} {p1[1]:.5f} {p1[2]:.5f}" '
                f'friction="{real.tire(iid)} {real.tire_torsion} 0.001" '
                f'condim="4" {opts.tire.attrs()}/>'
            )
        out.append((kind, iid, gname, geom))
    return out


def _colliders(asm, mech: Mechanism, g: int, real: Realism | None = None) -> list[str]:
    """Collision geoms (MJCF) for wheels, tires and balls in body group g."""
    return [x[3] for x in _primitives(asm, mech, g, real or Realism(), BuildOptions())]


def mechanism_xml(
    asm, mech: Mechanism, real: Realism | None = None, opts: BuildOptions | None = None
) -> MechanismXml:
    """The body tree, gear couplings and motors of one mechanism as MJCF pieces."""
    import dataclasses

    real = real or Realism()
    opts = opts or BuildOptions()
    p = opts.prefix
    # Detached bodies: group -> the body group that hosts its detached body.
    detached = {n: sorted(set(gs)) for n, gs in (opts.detach or {}).items() if gs}
    det_of = {g: gs[0] for gs in detached.values() for g in gs}
    if det_of:
        keep = [
            j
            for j in mech.joints
            if mech.group_of[j.a] not in det_of and mech.group_of[j.b] not in det_of
        ]
        mech = dataclasses.replace(mech, joints=keep)
    host = list(range(len(mech.bodies)))
    if opts.fold_idle:
        host = fold_welded(mech, fold_hosts(mech))
    for g, h in det_of.items():
        host[g] = h
    members: dict[int, list[int]] = {}
    for g, h in enumerate(host):
        members.setdefault(h, []).append(g)
    bodies, loops = _tree(mech, host)
    tops = sorted(set(det_of.values()))
    for h in tops:
        # A detached body has no joints left, so _tree hung it from the root.
        parent = bodies[h].parent
        if parent is not None and h in bodies[parent].children:
            bodies[parent].children.remove(h)
        bodies[h].parent = None
    names: dict = {
        "motors": {},
        "bodies": {},
        "tires": {},
        "balls": [],
        "hulls": {},
        "hull_geoms": [],
        "hull_points": {},
        "meshes": [],
        "joints": {},
        "loops": [],
        "detached": {},
        # The hinge of a slide that also tilts, by body group, and (geom, geom) pairs of a
        # tilting part and a part of its parent that it rests on or slides under.
        "tilts": {},
        "touch": [],
    }
    lines: list[str] = []
    assets: list[str] = []
    hulls: dict[int, np.ndarray] = {}
    if opts.hulls:
        skip = WHEEL_KINDS if opts.primitives else ()
        for g in range(len(mech.bodies)):
            h = hull_points(group_points(asm, mech, g, skip))
            if h is not None:
                hulls[g] = h
        if opts.skip_contained:
            # A part that turns or slides on a joint of its own keeps its hull even when it
            # starts inside another body's hull: it moves out of it, and the hull around it
            # may be split into parts later. M13's young tree beam_7_7 lost every collision
            # shape this way and fell through its frame. Pins and axles that only join
            # others are idle and can still be left out.
            idle = set(mech.idle)
            movers = (
                {
                    mech.group_of[k]
                    for j in mech.joints
                    if j.kind not in ("fixed", "motor")
                    for k in (j.a, j.b)
                }
                - idle
                if opts.keep_moving_hulls
                else set()
            )
            # A detached body's hull can only hide hulls of its own body, and the other way
            # round, because it moves away from the rest.
            for h0 in [None, *tops]:
                part = {g: v for g, v in hulls.items() if det_of.get(g) == h0}
                for g in _contained(part, keep=movers):
                    del hulls[g]
    # Body group -> (hull vertex arrays, primitives). One hull per body unless the body is
    # split or a part has a hand-named shape.
    pieces: dict[int, tuple[list, list]] = {g: ([h], []) for g, h in hulls.items()}
    if opts.hulls and (opts.split or opts.shapes):
        from robotbench.physics.collision import body_shapes

        for g in hulls:
            s = body_shapes(
                asm, mech, g, skip, opts.shapes, opts.split, opts.split_fill, opts.max_pieces
            )
            if s.hulls or s.primitives:
                pieces[g] = (s.hulls, s.primitives)
            elif s.none:
                # Every part is named "none", so the body gets no hull. Before, it kept the
                # one hull around all its parts.
                del pieces[g]
    rests: list[int | None] = [None] * len(detached)
    if opts.hulls and detached:
        from robotbench.physics.collision import REST_OVERLAP_M, separate

        over = opts.detach_overlap or {}
        rests = separate(
            pieces,
            [gs for gs in detached.values()],
            [float(over.get(n, REST_OVERLAP_M)) for n in detached],
        )

    def emit(g: int, depth: int):
        b = bodies[g]
        pad = "  " * depth
        mass, com, inert = _group_inertia(asm, mech, members[g])
        for gi in members[g]:
            names["bodies"][gi] = f"{p}b{g}"
        top = g in det_of
        frame = ' pos="0 0 0"'
        if (g == mech.ground or top) and (opts.root_pos or opts.root_quat):
            frame = f' pos="{opts.root_pos or "0 0 0"}" quat="{opts.root_quat or "1 0 0 0"}"'
        if top:
            # A free joint turns its body about the body's frame. A loose body's frame at its
            # model's origin sat up to 0.2 m from its center of mass, and the integration
            # error that made threw a 1.4 g seed off the mat at 100 m/s. The frame goes to
            # the center of mass, turned as the model is, and the inner frame puts the
            # geoms back where they were. ``names["detached"]`` keeps the offset.
            c = f"{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}"
            lines.append(f"{pad}<frame{frame}>")
            lines.append(f'{pad}<body name="{p}b{g}" pos="{c}">')
            lines.append(f'{pad}  <freejoint name="{p}loose{g}"/>')
            lines.append(f'{pad}  <frame pos="{-com[0]:.6f} {-com[1]:.6f} {-com[2]:.6f}">')
            frames[g] = np.round(np.asarray(com, float), 6)
        else:
            lines.append(f'{pad}<body name="{p}b{g}"{frame}>')
        if g == mech.ground and opts.free:
            lines.append(f'{pad}  <freejoint name="{p}root"/>')
        hull_cls = opts.hull
        if top and opts.detach_hull is not None:
            hull_cls = opts.detach_hull
        elif not top and g != mech.ground and opts.moving_hull is not None:
            hull_cls = opts.moving_hull
        j = b.joint
        if j is not None:
            pt, ax = _mj(j.point), TO_MJ @ j.axis
            jtype = JOINT_TYPES.get(j.kind)
            if jtype:
                jn = f"{p}j{g}"
                names["joints"][g] = jn
                tilt = getattr(j, "tilt", None)
                if tilt is not None and jtype == "slide":
                    # The turn comes first, so the slide runs along the part's turned axis.
                    tp, ta = _mj(tilt.point), TO_MJ @ tilt.axis
                    names["tilts"][g] = f"{jn}t"
                    lines.append(
                        f'{pad}  <joint name="{jn}t" type="hinge" '
                        f'pos="{tp[0]:.6f} {tp[1]:.6f} {tp[2]:.6f}" '
                        f'axis="{ta[0]:.6f} {ta[1]:.6f} {ta[2]:.6f}"/>'
                    )
                extra = ' damping="0.002"' if j.kind == "motor" else ""
                attrs = f'name="{jn}" type="{jtype}" pos="{pt[0]:.6f} {pt[1]:.6f} {pt[2]:.6f}"'
                if jtype != "ball":
                    attrs += f' axis="{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}"'
                lines.append(f"{pad}  <joint {attrs}{extra}/>")
                if j.kind == "motor":
                    # The joint turns the child (output) relative to the parent (housing);
                    # flip the sign when the tree runs from output to housing.
                    sign = 1.0 if host[mech.group_of[j.b]] == g else -1.0
                    names["motors"][j.a[0]] = (jn, sign)
        fi = inert
        lines.append(
            f'{pad}  <inertial pos="{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}" '
            f'mass="{mass:.6f}" fullinertia="{fi[0, 0]:.3e} {fi[1, 1]:.3e} {fi[2, 2]:.3e} '
            f'{fi[0, 1]:.3e} {fi[0, 2]:.3e} {fi[1, 2]:.3e}"/>'
        )
        for gi in members[g]:
            if opts.primitives:
                for kind, iid, gname, geom in _primitives(asm, mech, gi, real, opts):
                    lines.append(f"{pad}  {geom}")
                    if gname and kind == "tire":
                        names["tires"][gname] = iid
                    elif gname:
                        names["balls"].append(gname)
            if gi in pieces:
                # The first geom of a group is "hull<g>", the others "hull<g>_<k>".
                vs, prims = pieces[gi]
                every = []
                for k, v in enumerate(vs):
                    sfx = "" if k == 0 else f"_{k}"
                    gname = f"{p}hull{gi}{sfx}"
                    coords = " ".join(f"{x:.6f}" for x in v.ravel())
                    assets.append(f'<mesh name="{p}h{gi}{sfx}" vertex="{coords}"/>')
                    lines.append(
                        f'{pad}  <geom name="{gname}" type="mesh" mesh="{p}h{gi}{sfx}" '
                        f'friction="{opts.hull_friction} 0.005 0.0001" {hull_cls.attrs()}/>'
                    )
                    names["hull_geoms"].append((gi, gname))
                    every.append(v)
                for k, prim in enumerate(prims):
                    gname = f"{p}hull{gi}_p{k}"
                    lines.append(
                        f'{pad}  <geom name="{gname}" {prim.xml()} '
                        f'friction="{opts.hull_friction} 0.005 0.0001" {hull_cls.attrs()}/>'
                    )
                    names["hull_geoms"].append((gi, gname))
                    every.append(prim.points())
                if every:
                    names["hulls"][gi] = names["hull_geoms"][-len(every)][1]
                    names["hull_points"][gi] = np.vstack(every)
        for key, tname in touch_geoms.items():
            if host[mech.group_of[key]] != g:
                continue
            v = hull_points(group_points(asm, mech, mech.group_of[key], only=key))
            if v is None:
                continue
            coords = " ".join(f"{x:.6f}" for x in v.ravel())
            assets.append(f'<mesh name="{tname}m" vertex="{coords}"/>')
            # Only the explicit pairs (``names["touch"]``) collide with it.
            lines.append(
                f'{pad}  <geom name="{tname}" type="mesh" mesh="{tname}m" contype="0" '
                f'conaffinity="0" group="4" rgba="0 0 0 0"/>'
            )
        for c in b.children:
            emit(c, depth + 1)
        if top:
            lines.append(f"{pad}  </frame>")
        lines.append(f"{pad}</body>")
        if top:
            lines.append(f"{pad}</frame>")

    # A slide that tilts collides with the parts of its parent it rests on or slides under,
    # each through a hull of that one part: a group's hull can wrap the gap the slide runs in.
    touch_geoms: dict[tuple[str, str], str] = {}
    for j in mech.joints:
        tilt = getattr(j, "tilt", None)
        if tilt is None or not tilt.touch or j.kind != "prismatic":
            continue
        a = touch_geoms.setdefault(j.b, f"{p}touch{len(touch_geoms)}")
        for pid in tilt.touch:
            b = touch_geoms.setdefault((pid, "main"), f"{p}touch{len(touch_geoms)}")
            names["touch"].append((a, b))
    for pa, pb in opts.touch:
        a = touch_geoms.setdefault((pa, "main"), f"{p}touch{len(touch_geoms)}")
        b = touch_geoms.setdefault((pb, "main"), f"{p}touch{len(touch_geoms)}")
        names["touch"].append((a, b))

    frames: dict[int, np.ndarray] = {}
    emit(mech.ground, 2)
    for (name, gs), rest in zip(detached.items(), rests, strict=True):
        emit(gs[0], 2)
        on = rest if rest is not None else mech.ground
        names["detached"][name] = {
            "body": f"{p}b{gs[0]}",
            "joint": f"{p}loose{gs[0]}",
            "groups": list(gs),
            # The group it rests on, the one whose hulls it overlapped most as built, or
            # the root when it overlapped none, and that group's MuJoCo body.
            "rests_on": on,
            "rests_on_body": f"{p}b{host[on]}",
            # Where the body's frame sits in its model's frame (m): its center of mass.
            "frame": frames[gs[0]],
        }
    eqs, tendons = [], []
    for j in loops:
        ga, gb = host[mech.group_of[j.a]], host[mech.group_of[j.b]]
        names["loops"].append((ga, gb))
        pts = [j.point] if j.kind == "spherical" else [j.point - j.axis * 10, j.point + j.axis * 10]
        if j.kind == "fixed":
            eqs.append(f'<weld body1="{p}b{ga}" body2="{p}b{gb}"/>')
            continue
        for pt in pts:
            q = _mj(pt)
            eqs.append(
                f'<connect body1="{p}b{ga}" body2="{p}b{gb}" '
                f'anchor="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f}"/>'
            )
    # Gear meshes between two hinged or sliding bodies on the same parent: q_a * k_a = q_b * k_b,
    # where k is how fast each gear's pitch point moves along the tooth direction per unit of
    # its joint coordinate.
    for k, gm in enumerate(mech.meshes):
        ia, ib = asm.instances[gm.a], asm.instances[gm.b]
        ga = host[mech.group_of[(gm.a, ia.part.gear.body)]]
        gb = host[mech.group_of[(gm.b, ib.part.gear.body)]]
        ba, bb = bodies[ga], bodies[gb]
        ja, jb = ba.joint, bb.joint
        if ja is None or jb is None or ba.parent != bb.parent:
            continue
        coupled = ("revolute", "motor", "prismatic")
        if ja.kind not in coupled or jb.kind not in coupled:
            continue
        # A rack on a slide joint moves its pitch point along the slide axis, and a slide
        # coordinate is in meters, so its k is in LDU per meter.
        ka, kb = (
            float(j.axis @ gm.tangent) / LDU
            if j.kind == "prismatic"
            else float(np.cross(j.axis, gm.contact - j.point) @ gm.tangent)
            for j in (ja, jb)
        )
        if abs(ka) < 1e-9:
            continue
        lash = real.lash(k)
        # A tendon whose length is the difference in pitch-circle travel of the two gears,
        # limited to the backlash: the teeth turn freely across the gap and push once it
        # closes.
        tn = f"{p}lash{len(tendons)}"
        half = lash / 0.4 / 2 * LDU
        span = f"{-half:.7f} {half:.7f}"
        if opts.switchable_lash and lash <= 0:
            span = "-1 1"  # so wide that the tendon never acts while the equality holds
        tendon = (
            f'<fixed name="{tn}" limited="true" range="{span}" solreflimit="0.002 1">'
            f'<joint joint="{p}j{ga}" coef="{ka * LDU:.8f}"/>'
            f'<joint joint="{p}j{gb}" coef="{-kb * LDU:.8f}"/></fixed>'
        )
        couple = f'joint1="{p}j{ga}" joint2="{p}j{gb}" polycoef="0 {kb / ka:.8f} 0 0 0"'
        if opts.switchable_lash:
            # Both kinds, so a reset can switch between them: the equality while the mesh
            # has no backlash, the tendon otherwise.
            en = f"{p}gear{k}"
            active = "true" if lash <= 0 else "false"
            tendons.append(tendon)
            eqs.append(f'<joint name="{en}" {couple} active="{active}"/>')
            names["meshes"].append((k, en, tn, ga, gb, ka, kb))
        elif lash > 0:
            tendons.append(tendon)
            names["meshes"].append((k, None, tn, ga, gb, ka, kb))
        else:
            eqs.append(f"<joint {couple}/>")
            names["meshes"].append((k, None, None, ga, gb, ka, kb))
    acts = []
    if opts.actuators:
        for motor, (jn, _sign) in names["motors"].items():
            stall = MOTOR.get(asm.instances[motor].part.name, (0.2, 1000.0))[0]
            stall *= real.motor_torque_scale
            acts.append(
                f'<motor name="{p}m_{motor}" joint="{jn}" gear="1" ctrllimited="true" '
                f'ctrlrange="{-stall} {stall}"/>'
            )
    # Kept for callers of the old map: the tendon XML of each mesh with backlash.
    names["lash"] = list(tendons)
    return MechanismXml(lines, assets, eqs, tendons, acts, names)


def to_mjcf(
    asm,
    mech: Mechanism,
    free: bool = False,
    floor: bool = True,
    real: Realism | None = None,
    fold_idle: bool = True,
) -> tuple[str, dict]:
    """MJCF text and a map with joint names per motor and per connection."""
    # Tires and casters outrank the floor, so a contact uses the tire's or caster's own
    # friction. MuJoCo otherwise takes the larger of the two values, which is the floor's.
    opts = BuildOptions(free=free, tire=GeomClass(priority=2), fold_idle=fold_idle)
    part = mechanism_xml(asm, mech, real, opts)
    lines = [
        '<mujoco model="robotbench">',
        f'  <option timestep="{TIMESTEP}" integrator="implicitfast"'
        ' cone="elliptic" impratio="10"/>',
        '  <default><geom contype="0" conaffinity="0" rgba="0.6 0.6 0.6 1"/>'
        '<joint damping="0.0005" armature="0.00002"/></default>',
        "  <worldbody>",
    ]
    if floor:
        lines.append(
            '    <geom name="floor" type="plane" size="5 5 0.1" contype="1" '
            'conaffinity="1" priority="1" friction="1.0 0.02 0.001" rgba="0.9 0.9 0.9 1"/>'
        )
    lines += part.body
    lines.append("  </worldbody>")
    for tag, items in (
        ("equality", part.equalities),
        ("tendon", part.tendons),
        ("actuator", part.actuators),
    ):
        if items:
            lines.append(f"  <{tag}>")
            lines += ["    " + e for e in items]
            lines.append(f"  </{tag}>")
    lines.append("</mujoco>")
    return "\n".join(lines) + "\n", part.names


# --- floor mats and sensors -------------------------------------------------------------------

SPIKE_COLORS = {
    0: (0.08, 0.08, 0.08),
    1: (0.85, 0.1, 0.5),
    3: (0.1, 0.3, 0.8),
    4: (0.2, 0.7, 0.95),
    6: (0.1, 0.65, 0.3),
    7: (0.98, 0.85, 0.1),
    9: (0.85, 0.1, 0.1),
    10: (0.95, 0.95, 0.95),
}


@dataclass
class Mat:
    """A floor image. ``size_mm`` is its width and height on the floor, centered on the
    origin unless ``origin_mm`` (the image's top-left corner) is given."""

    image: np.ndarray  # (H, W, 3) floats 0..1
    size_mm: tuple[float, float]
    origin_mm: tuple[float, float] | None = None

    @staticmethod
    def load(path: str | Path, size_mm: tuple[float, float]) -> Mat:
        from PIL import Image

        img = np.asarray(Image.open(path).convert("RGB"), float) / 255.0
        return Mat(img, size_mm)

    def sample(self, x_m: float, y_m: float) -> np.ndarray:
        """Average color in a 10 mm spot around (x, y), meters on the floor."""
        h, w = self.image.shape[:2]
        ox, oy = self.origin_mm or (-self.size_mm[0] / 2, self.size_mm[1] / 2)
        px = (x_m * 1000 - ox) / self.size_mm[0] * w
        py = (oy - y_m * 1000) / self.size_mm[1] * h
        r = max(1, int(5 / self.size_mm[0] * w))
        x0, x1 = int(px) - r, int(px) + r + 1
        y0, y1 = int(py) - r, int(py) + r + 1
        if x1 <= 0 or y1 <= 0 or x0 >= w or y0 >= h:
            return np.ones(3)
        patch = self.image[max(0, y0) : min(h, y1), max(0, x0) : min(w, x1)]
        return patch.reshape(-1, 3).mean(0)


def line_mat(
    path: str | Path, size_mm=(1200, 900), line_mm: float = 20.0, px_per_mm: float = 1.0
) -> Path:
    """A white mat with a black oval line, for line-following tests."""
    from PIL import Image, ImageDraw

    w, h = int(size_mm[0] * px_per_mm), int(size_mm[1] * px_per_mm)
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)
    m = 150 * px_per_mm
    d.rounded_rectangle(
        [m, m, w - m, h - m],
        radius=int(250 * px_per_mm),
        outline="black",
        width=int(line_mm * px_per_mm),
    )
    img.save(path)
    return Path(path)


class Environment:
    """What the sensors see: a floor mat and the MuJoCo scene."""

    def __init__(self, mat: Mat | None = None):
        self.mat = mat
        self.world: MujocoWorld | None = None

    def read(self, hub, sensor, what: str):
        w = self.world
        if w is None:
            return {"color": -1, "reflection": 0, "distance": -1, "force": 0}.get(what, 0)
        pos, fwd = w.sensor_ray(sensor.part_id)
        if sensor.kind == "color":
            rgb = np.ones(3)
            height = pos[2]
            if self.mat is not None and fwd[2] < -0.5 and height < 0.05:
                t = pos[2] / -fwd[2]
                hit = pos + fwd * t
                rgb = self.mat.sample(hit[0], hit[1])
            elif height >= 0.05:
                rgb = np.zeros(3)
            lum = float(rgb @ [0.2126, 0.7152, 0.0722])
            if what == "reflection":
                return int(round(min(100, lum * 100)))
            if what == "rgbi":
                return tuple(int(c * 1024) for c in rgb) + (int(lum * 1024),)
            if lum < 0.05 and height >= 0.05:
                return -1
            return min(
                SPIKE_COLORS, key=lambda k: float(np.sum((np.array(SPIKE_COLORS[k]) - rgb) ** 2))
            )
        if sensor.kind == "distance":
            d = w.ray(pos, fwd)
            if what == "distance_mm":
                # The true distance before the sensor's range limits, for the hub's
                # SensorModel, or None when the ray hits nothing.
                return None if d is None else d * 1000.0
            if d is None or d < 0.05 or d > 2.0:
                return -1
            return int(round(d * 1000))
        if sensor.kind == "force":
            return 0 if what == "force" else False
        return 0


class MujocoWorld:
    """The mechanism in MuJoCo, advanced by the hub tick with motor references.

    fold_idle: fold idle bodies into their neighbors (``BuildOptions.fold_idle``). Poses
        still come for every body group.
    """

    dynamic = True

    def __init__(
        self,
        mech: Mechanism,
        free: bool = True,
        environment: Environment | None = None,
        realism: Realism | None = None,
        fold_idle: bool = True,
    ):
        import mujoco

        self.mech = mech
        self.asm = mech.asm
        self.realism = realism or Realism()
        self.xml, self.names = to_mjcf(
            self.asm, mech, free=free, real=self.realism, fold_idle=fold_idle
        )
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.n = len(mech.bodies)
        self.env = environment
        if environment is not None:
            environment.world = self
        self._jadr = {
            m: (
                self.model.jnt_qposadr[self.model.joint(jn).id],
                self.model.jnt_dofadr[self.model.joint(jn).id],
                s,
            )
            for m, (jn, s) in self.names["motors"].items()
        }
        self._act = {m: self.model.actuator(f"m_{m}").id for m in self.names["motors"]}
        self.model.opt.gravity[:] = self.realism.gravity()
        set_tooth_bounce(self.model, self.realism.gear_restitution)
        if free:
            self._settle_on_floor()
        mujoco.mj_forward(self.model, self.data)
        self._x0 = self._poses_mj()
        self.time = 0.0
        self.max_drift = 0.0

    def _settle_on_floor(self):
        import mujoco

        mujoco.mj_forward(self.model, self.data)
        lowest = math.inf
        for gi in range(self.model.ngeom):
            if self.model.geom(gi).name == "floor":
                continue
            size = self.model.geom_size[gi]
            z = self.data.geom_xpos[gi][2]
            r = size[0]
            lowest = min(lowest, z - r)
        if math.isfinite(lowest):
            self.data.qpos[2] -= lowest - 0.0005
        mujoco.mj_forward(self.model, self.data)

    def body_id(self, g: int) -> int:
        """The MuJoCo body id of the robot's body group g. A folded group gives its host's
        body."""
        return int(self._body_ids()[g])

    def _body_ids(self) -> np.ndarray:
        ids = getattr(self, "_bids", None)
        if ids is None or getattr(self, "_bids_model", None) is not self.model:
            bodies = self.names["bodies"]
            ids = np.array([self.model.body(bodies[g]).id for g in range(self.n)], int)
            self._bids, self._bids_model = ids, self.model
        return ids

    def _poses_mj(self) -> np.ndarray:
        ids = self._body_ids()
        out = np.zeros((self.n, 4, 4))
        out[:, :3, :3] = self.data.xmat[ids].reshape(-1, 3, 3)
        out[:, :3, 3] = self.data.xpos[ids]
        out[:, 3, 3] = 1.0
        return out

    def _pose_frame(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """LDraw-to-MuJoCo matrix, its inverse, and the inverses of the start poses."""
        x0 = self._x0
        cached = getattr(self, "_frame", None)
        if cached is None or cached[0] is not x0:
            c = np.eye(4)
            c[:3, :3] = TO_MJ * LDU
            cached = (x0, c, np.linalg.inv(c), np.linalg.inv(x0))
            self._frame = cached
        return cached[1], cached[2], cached[3]

    @property
    def poses(self) -> np.ndarray:
        """Body poses relative to the placed model, in LDraw coordinates (LDU)."""
        c, ci, x0_inv = self._pose_frame()
        return ci @ self._poses_mj() @ x0_inv @ c

    def motor_angle(self, motor: str) -> tuple[float, float]:
        """SPIKE angle (deg, clockwise positive) and speed (deg/s) of a motor output."""
        qa, da, sign = self._jadr[motor]
        q = float(self.data.qpos[qa]) * sign
        dq = float(self.data.qvel[da]) * sign
        return -math.degrees(q), -math.degrees(dq)

    def step(self, dt: float, refs: dict[str, tuple[float, float]]) -> None:
        """Advance dt seconds. refs: motor id -> (SPIKE angle reference, speed reference), or
        (angle, speed, True) for a motor braking with its leads shorted, which follows no
        reference: its back EMF turns into a torque against its speed, the stall torque at
        the no-load speed and falling in proportion to the speed."""
        ts = self.model.opt.timestep
        n = max(1, int(round(dt / ts)))
        d = self.data
        qpos, qvel, ctrl = d.qpos, d.qvel, d.ctrl
        # The addresses, signs and limits don't change within a tick, so look them up once.
        drive = []
        for motor, ref in refs.items():
            ang_ref, vel_ref, brake = ref[0], ref[1], len(ref) > 2 and bool(ref[2])
            act = self._act.get(motor)
            if act is None:
                continue
            qa, da, sign = self._jadr[motor]
            stall, top = self._motor_limits(motor)
            # A SPIKE angle is clockwise positive: -degrees(q) * sign, as in motor_angle.
            k = -math.degrees(1.0) * sign
            drive.append((act, int(qa), int(da), sign, k, stall, top, ang_ref, vel_ref, brake))
        for i in range(n):
            # The hub moves each reference to where the motor should be at the end of the
            # tick. Following it smoothly through the tick, instead of jumping to it, keeps
            # the controller from kicking the wheels every 10 ms, which made the tires slip.
            left = (n - 1 - i) * ts
            for act, qa, da, sign, k, stall, top, ang_ref, vel_ref, brake in drive:
                ang, vel = float(qpos[qa]) * k, float(qvel[da]) * k
                if brake:
                    ctrl[act] = stall * max(-1.0, min(1.0, vel / top)) * sign
                    continue
                target = ang_ref - vel_ref * left
                tau = KP * (target - ang) + KD * (vel_ref - vel)  # SPIKE sign
                limit = stall * max(0.0, 1.0 - abs(vel) / top) if tau * vel > 0 else stall
                tau = max(-limit, min(limit, tau))
                ctrl[act] = -tau * sign
            self._substep()
        self.time += dt
        self._after_tick()

    def _after_tick(self) -> None:
        """Work done once per hub tick, after its substeps. ``FieldWorld`` reads contacts
        here."""

    def _substep(self) -> None:
        import mujoco

        mujoco.mj_step(self.model, self.data)

    def _motor_limits(self, motor: str) -> tuple[float, float]:
        """Stall torque (N m) and no-load speed (deg/s) of a motor with this battery."""
        stall, top = MOTOR.get(self.asm.instances[motor].part.name, (0.2, 1000.0))
        r = self.realism
        return stall * r.motor_torque_scale, top * r.motor_speed_scale

    def body_pose(self, iid: str, body: str = "main") -> np.ndarray:
        inst = self.asm.instances[iid]
        g = self.mech.group_of[(iid, body)]
        c, ci, x0_inv = self._pose_frame()
        b = self.body_id(g)
        cur = np.eye(4)
        cur[:3, :3] = self.data.xmat[b].reshape(3, 3)
        cur[:3, 3] = self.data.xpos[b]
        return ci @ cur @ x0_inv[g] @ c @ inst.matrix @ inst.part.body(body).matrix

    def angular_velocity(self, iid: str, body: str = "main") -> np.ndarray:
        """Angular velocity (deg/s) of the body that holds a part, in LDraw world axes."""
        import mujoco

        b = self.body_id(self.mech.group_of[(iid, body)])
        res = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, b, res, 0)
        w = res[:3]
        if hasattr(self, "_up_rotation"):
            w = self._up_rotation() @ w  # a field world measures against tilted gravity
        return np.degrees(TO_MJ.T @ w)

    def sensor_ray(self, iid: str) -> tuple[np.ndarray, np.ndarray]:
        """Sensor face position (m) and looking direction in MuJoCo world coordinates.

        SPIKE color and distance sensors look along -Z of their LDraw frame, out of the
        face at the -Z end of their bounding box.
        """
        inst = self.asm.instances[iid]
        m = self.body_pose(iid)
        bb = self.asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
        face = np.array([(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, bb[0][2]])
        p = m[:3, :3] @ face + m[:3, 3]
        d = m[:3, :3] @ np.array([0, 0, -1.0])
        return _mj(p), TO_MJ @ d

    def ray(self, pos: np.ndarray, direction: np.ndarray) -> float | None:
        import mujoco

        geomid = np.zeros(1, np.int32)
        dist = mujoco.mj_ray(
            self.model, self.data, pos, direction / np.linalg.norm(direction), None, 1, -1, geomid
        )
        return None if dist < 0 else float(dist)


def place(
    world: MujocoWorld, x: float, y: float, heading_deg: float, sensor: str | None = None
) -> None:
    """Put a free-standing robot on the floor turned heading_deg about the vertical, with
    the given sensor's floor point (or the robot's origin) at (x, y) meters."""
    import mujoco

    d, m = world.data, world.model
    a = math.radians(heading_deg)
    q = np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)])
    d.qpos[3:7] = q
    d.qpos[0:2] = 0.0
    mujoco.mj_forward(m, d)
    if sensor is not None:
        pos, fwd = world.sensor_ray(sensor)
        t = pos[2] / -fwd[2] if fwd[2] < -0.1 else 0.0
        px, py = (pos + fwd * t)[:2]
    else:
        px, py = d.qpos[0], d.qpos[1]
    d.qpos[0] += x - px
    d.qpos[1] += y - py
    mujoco.mj_forward(m, d)


def floor_track(world: MujocoWorld, sensor: str) -> np.ndarray:
    """The sensor's floor point (x, y) in meters now."""
    pos, fwd = world.sensor_ray(sensor)
    t = pos[2] / -fwd[2] if fwd[2] < -0.1 else 0.0
    return (pos + fwd * t)[:2]
