"""A robot on an FLL field in MuJoCo: the mat, the border walls, mission models and pieces.

``FieldWorld`` builds one MuJoCo model from a robot and an environment folder, which it reads
with ``robotbench.environment.load.load`` through ``physics.field_env``. The world frame is the
mat frame, in meters: the origin is the mat's bottom-left corner, x runs along the long
side, y away from the bottom wall, z up, and the mat surface is the floor at z = 0.

A mission model's ``at`` puts the origin of its TDL file at (x, y), with its lowest point on
the mat (``physics.field_env`` has the details). ``pose_of`` reports models in the same
terms. The robot's start pose puts the middle of the robot's footprint at (x, y) instead,
because a robot file's origin can be anywhere on the robot.

``field_state`` gives the ``robotbench.environment.state.FieldState`` that scoring reads, with
the body and joint names of ``environment.yaml``. ``physics.fieldstate`` builds it.

Every rigid body gets a convex hull for collisions (SIM-4), simplified to at most
``MAX_HULL_VERTS`` vertices. A hull that lies inside another body's hull, such as a pin in
a beam, is left out. A hollow body, such as a basket, gets several hulls, and a
``.collision.yaml`` file or physics.yaml can name shapes by hand (``physics.collision``).
The robot keeps its tire cylinders and caster spheres. Five contact classes decide what
touches what:

| Class | Touches |
|---|---|
| floor | robot hulls, tires and casters, field hulls |
| robot hulls | floor, field hulls, held hulls and walls |
| tires and casters | floor, and field hulls and walls through explicit pairs |
| field hulls and walls | floor, robot hulls, field hulls, held hulls |
| held hulls (the root of a model held by Dual Lock or a dock) | robot, field and held hulls |

A held model's other bodies, the parts that turn on its root, have field hulls, so they rest
on the mat.

A robot arm driven by a motor touches the rest of the robot through explicit contact pairs,
found by turning the arm through a full turn at build time (``collision.arm_pairs``).

The border walls are wooden boards, as on a real FLL table, and robots can drive along them.
A robot hull, a piece or a caster on a wall uses plastic-on-wood friction, and a tire uses
rubber-on-wood friction.

Robot parts never touch each other, as in ``MujocoWorld`` (SIM-5). Within one mission model or
piece, bodies joined by a loop joint don't touch. Bodies of mission models and pieces whose
hulls overlap where the environment places them don't touch, in one model or across two.
Parent and child bodies never touch, which is MuJoCo's default.

Friction (SIM-6) comes from ``world.FRICTION`` through ``Realism.friction``. Tires and
casters have priority 2 and the floor priority 1, so tire on mat uses the tire value and
plastic on mat uses the floor value. Tire on plastic uses explicit contact pairs.

A mission model moves only at the joints that ``environment.yaml`` names in its ``joints``,
the parts a mission moves, and at the joints of the parts physics.yaml lists under the
model's ``moving``, which give no reading. Every other joint in it is held rigid, as
friction pins and axles hold a real model together. The imported BIOGLOW models have
hundreds of hinges on pins whose connections the import couldn't check. With every hinge
free, the M02 model gave MuJoCo infinite joint speeds 2 ms into the first step.

A ``loose`` model or piece is a free body. A ``dual-lock`` or ``dock`` model is a free
body held to the mat by a weld that lets go above a force or torque limit, and a dock's
release lever lets go of the model on it (``physics.fieldmodels``). The hold welds the model's
root body, the body of its TDL anchor part, or of the part physics.yaml names in the
model's ``hold: {part: ...}``. A ``fixed`` or ``taped`` model is welded to the world. Joint
ranges, damping, friction, return springs, detents and rubber bands come from the
environment's physics.yaml (``field_env.read_physics``).

Loose bodies. physics.yaml's ``loose_bodies`` names bodies of held models that sit on the
model without being fastened, such as a seed on a stalk. Each becomes a free body of its
own, with every body group that holds one of its parts, and the rest of the model stays
held. Its hulls are cut where they overlap the model's (``collision.separate``), so it
rests on the model and touches it from the start, and a grip holds it where it sits until
a push passes the grip's limit (``physics.fieldmodels``). An entry's ``pivot``, such as
``{body: tree.vine, pivot: beam_5_5.hole[1]}``, hangs the body from a part of its model
outside it on a ball joint at that connector's center. The body turns about that point
every way and doesn't come off it, so once its grip lets go, it swings. ``{at:
beam_5_5.hole[1], axis: hole}`` makes it a hinge about the connector's axis instead, and
a pivot on a part that turns rides on that part. ``remove_body``
takes the pivot off with the body, and ``reset`` puts it back. ``loose_bodies`` lists
them by their environment names, which FieldStates, events, ``pose_of``, ``move_body`` and
``remove_body`` use.

Events (SIM-47): contact, stuck, tip, wheel-lift and snag events come from
``physics.fieldevents``, release and latch events from ``physics.fieldmodels``, and
condition and home events from ``watch``. ``events`` hands each out once, and
``physics.fieldstate.field_events`` turns them into ``FieldEvent`` items.

Random changes are drawn at every reset from the reset's seed, and every value is drawn
in the same order whether its change is on or off, so turning one change on doesn't
change the values drawn for the others.

Speed. The model files load through the analyzed-model cache (``tdl.cache``), and each
model's hulls and MJCF pieces through ``physics.fieldcache``, so a second build of an
unchanged field reads them instead of working them out. Each mechanism is built with
``BuildOptions.fold_idle``: idle pins and axles go
into a neighbor's body, and the held-rigid parts of a mission model go into its root body,
so the BIOGLOW field has 35 MuJoCo bodies instead of about 1,600. Bodies at rest sleep
(MuJoCo's sleep), and the robot never does. MuJoCo doesn't check two sleeping bodies, or a
sleeping body and the mat, for contact, so ``data.contact`` leaves those contacts out.
``awake_data`` and ``contact_geoms`` give all of them, and ``field_state`` reads them.
Contacts between the robot and the field are read after every substep for the contact
events, and once per hub tick for ``peak_overlap``. ``reset`` makes a new ``MjData``, so a
replay with the same seed matches after a rebuild.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.physics import fieldcache
from robotbench.physics.collision import (
    ROBOT_MAX_PIECES,
    ROBOT_SPLIT_FILL,
    arm_pairs,
    assembly_shapes,
    read_collision,
)
from robotbench.physics.field_env import FieldEnvironment, load_field_environment
from robotbench.physics.fieldevents import EventTracker
from robotbench.physics.fieldmodels import HELD_MOUNTS, WELD, ModelMechanics, add_springs
from robotbench.physics.world import (
    FRICTION,
    LDU,
    TIMESTEP,
    TO_MJ,
    BuildOptions,
    Environment,
    GeomClass,
    Mat,
    MujocoWorld,
    Realism,
    group_points,
    hull_points,
    set_tooth_bounce,
    tilt_angles,
)

# Hard contacts for SIM-43: a short time constant keeps overlap under 1 mm when a robot at
# full speed hits a wall, and a damping ratio of 1 keeps it from bouncing back.
HARD_SOLREF = "0.002 1"
HARD_SOLIMP = "0.95 0.99 0.0005 0.5 2"
FLOOR_ATTRS = 'contype="1" conaffinity="14" priority="1"'
ROBOT = GeomClass(contype=2, conaffinity=5, group=3, solref=HARD_SOLREF, solimp=HARD_SOLIMP)
TIRE = GeomClass(contype=8, conaffinity=1, priority=2)
FIELD = GeomClass(contype=4, conaffinity=7, solref=HARD_SOLREF, solimp=HARD_SOLIMP)
# The border walls are wood. Priority 1 makes a robot hull or a piece that touches a wall use
# the wall's friction, plastic on wood, instead of the larger of the two values.
WALL = dataclasses.replace(FIELD, priority=1)
# A model held by Dual Lock or a dock doesn't touch the mat until it
# comes loose, so its weld carries its whole weight (``physics.fieldmodels``).
HELD = dataclasses.replace(FIELD, contype=16, conaffinity=22)
# Body pairs whose hulls overlap by more than this as built (mm) don't collide (_overlapping).
OVERLAP_MM = 0.5
FREE_MOUNTS = ("loose", *HELD_MOUNTS)  # mounts whose root is a free body


def _pair_material(tire: bool, wall: bool) -> str:
    """The FRICTION key for a tire (or caster) touching a wall or a field part."""
    if wall:
        return "rubber-wood" if tire else "plastic-wood"
    return "rubber-plastic" if tire else "plastic-plastic"


TIP_DEG = 45.0  # a hub tilted further than this has tipped over (SIM-34, SIM-47)
HUB_WINDOW = 10  # substeps over which the hub's acceleration is measured (SIM-49)


@dataclass
class RandomChanges:
    """Random changes drawn at each reset (SIM-18 to SIM-27). The defaults change nothing.

    start_xy_mm, start_heading_deg: the robot's start moves by up to this much in x, in y
        and in heading, each drawn uniformly (SIM-18).
    model_xy_mm, model_heading_deg: the same for every mission model and piece (SIM-19).
    tire_grip: scale on the friction of every tire (SIM-20).
    one_tire_loss: one tire, picked at random, loses this fraction of its grip (SIM-21).
    tilt_deg: the table tilts by this angle toward a random direction (SIM-24).
    motor_scale: scale on every motor's stall torque and no-load speed (SIM-25).
    backlash_mm: (low, high) range for the backlash of each gear mesh, drawn uniformly per
        mesh (SIM-26). None keeps the Realism value.
    wheel_radius_scale: scale on every wheel's radius (SIM-27).
    contact_friction: draw every material pair's friction from its FRICTION range (SIM-6).

    Sensor errors are drawn from a second generator, ``default_rng([seed, 30])``, so the
    values above don't move when one of these is turned on. A bias or offset is drawn
    uniformly between minus and plus its setting, and a scale between 1 minus and 1 plus
    it. Noise settings are standard deviations and are used as they are.

    gyro_bias_dps: the yaw reading's drift rate (deg/s).
    gyro_scale_error: fraction by which the yaw reading's turn differs from the real turn.
    gyro_noise_dps: rate noise on each 10 ms gyro reading (deg/s).
    reflection_noise: noise on each reflection reading, in points.
    room_light: points added to every reflection reading.
    distance_bias_mm: constant error of every distance reading.
    distance_noise_mm: noise on each distance reading.
    """

    start_xy_mm: float = 0.0
    start_heading_deg: float = 0.0
    model_xy_mm: float = 0.0
    model_heading_deg: float = 0.0
    tire_grip: float = 1.0
    one_tire_loss: float = 0.0
    tilt_deg: float = 0.0
    motor_scale: float = 1.0
    backlash_mm: tuple[float, float] | None = None
    wheel_radius_scale: float = 1.0
    contact_friction: bool = False
    gyro_bias_dps: float = 0.0
    gyro_scale_error: float = 0.0
    gyro_noise_dps: float = 0.0
    reflection_noise: float = 0.0
    room_light: float = 0.0
    distance_bias_mm: float = 0.0
    distance_noise_mm: float = 0.0


# The small and large settings of the sensor errors, as RandomChanges fields. The sources
# are in docs/research/backlash-slip-flex.md, under "Sensor errors".
SENSOR_ERRORS = {
    "small": {
        "gyro_bias_dps": 0.04,
        "gyro_scale_error": 0.005,
        "gyro_noise_dps": 0.05,
        "reflection_noise": 1.0,
        "room_light": 3.0,
        "distance_bias_mm": 5.0,
        "distance_noise_mm": 3.0,
    },
    "large": {
        "gyro_bias_dps": 0.1,
        "gyro_scale_error": 0.01,
        "gyro_noise_dps": 0.05,
        "reflection_noise": 1.0,
        "room_light": 10.0,
        "distance_bias_mm": 20.0,
        "distance_noise_mm": 3.0,
    },
}

# Realism fields of the sensor errors, as FieldWorld's drawn values.
SENSOR_KEYS = (
    "gyro_bias_dps",
    "gyro_scale",
    "gyro_noise_dps",
    "reflection_noise",
    "light_offset",
    "distance_bias_mm",
    "distance_noise_mm",
)


def draw_sensors(seed: int, ch: RandomChanges, base: Realism) -> dict:
    """The sensor errors of one reset, from ``default_rng([seed, 30])``. Every value is
    drawn whether its change is on or off, in a fixed order."""
    rng = np.random.default_rng([int(seed) % 2**32, 30])
    u = rng.uniform(-1.0, 1.0, 4)
    return {
        "gyro_bias_dps": base.gyro_bias_dps + float(u[0]) * ch.gyro_bias_dps,
        "gyro_scale": base.gyro_scale * (1.0 + float(u[1]) * ch.gyro_scale_error),
        "gyro_noise_dps": base.gyro_noise_dps + ch.gyro_noise_dps,
        "reflection_noise": base.reflection_noise + ch.reflection_noise,
        "light_offset": base.light_offset + float(u[2]) * ch.room_light,
        "distance_bias_mm": base.distance_bias_mm + float(u[3]) * ch.distance_bias_mm,
        "distance_noise_mm": base.distance_noise_mm + ch.distance_noise_mm,
    }


@dataclass
class Owner:
    """One mechanism in the world: the robot, a mission model or a piece. Read it, don't
    change it."""

    name: str
    asm: object
    mech: object
    names: dict
    prefix: str
    mount: str = "robot"
    at: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # The point of the mechanism as built (m) that a pose's (x, y) goes to, with its lowest
    # z: the footprint middle for the robot, the TDL origin for a model.
    center: np.ndarray = field(default_factory=lambda: np.zeros(3))
    outline: dict = field(default_factory=dict)  # body group -> hull points for areas
    root: int = 0  # MuJoCo id of the root body
    bodies: dict = field(default_factory=dict)  # body group -> MuJoCo body id
    # "robot", "model", "piece" (a loose game piece), "equipment" or "team-piece"
    kind: str = "model"
    # Loose bodies split from this model: environment name -> body groups.
    loose: dict = field(default_factory=dict)


_Owner = Owner


@dataclass
class LooseBody:
    """A loose body split from a held model (``physics.yaml``'s ``loose_bodies``): a free
    body of its own that rests on its model. Read it, don't change it."""

    name: str  # environment name, "<model>.<body>"
    owner: Owner
    groups: list[int]
    body: int  # MuJoCo body id
    qadr: int  # qpos address of its free joint
    dadr: int  # qvel address of its free joint
    geoms: list[int]
    # The point of the body as built (m) that a pose's (x, y) goes to: the middle of its
    # footprint, with its lowest z.
    center: np.ndarray
    # Where its MuJoCo frame sits in its model's frame (m): its center of mass. Its
    # ``data.xpos`` is there, and ``FieldWorld.model_xpos`` gives the model's origin.
    frame: np.ndarray
    # The connect equalities of its pivot (physics.yaml's ``pivot``): one for a ball joint,
    # two along the axis for a hinge, none without a pivot.
    pivot: list[int] = field(default_factory=list)


def _quat_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    return np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)])


def _rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _fmt(v) -> str:
    return " ".join(f"{float(x):.6f}" for x in v)


def _to_mechanism(robot):
    from robotbench.solve.mechanism import Mechanism, analyze

    if isinstance(robot, Mechanism):
        return robot
    if isinstance(robot, (str, Path)):
        return _load_file(robot)[1]
    return analyze(robot)


def _load_file(path) -> tuple:
    """(assembly, mechanism) of a TDL file, through the analyzed-model cache
    (``tdl.cache.load_analyzed``). The mechanism's ``asm`` is the assembly."""
    from robotbench.tdl.cache import load_analyzed

    asm, mech = load_analyzed(path)
    if mech is None:
        raise ValueError(f"{path} places no parts.")
    return asm, mech


def without_loose(mech, groups) -> object:
    """The mechanism without the joints that touch these body groups, so they come away
    from the rest as one loose body. When they hold the root group, the group of the rest
    with the most parts becomes the root, a pin or axle that only spins last."""
    gs = set(groups)
    keep = [j for j in mech.joints if mech.group_of[j.a] not in gs and mech.group_of[j.b] not in gs]
    ground = mech.ground
    if ground in gs:
        idle = set(mech.idle)
        rest = [g for g in range(len(mech.bodies)) if g not in gs]
        ground = max(rest, key=lambda g: (g not in idle, len(mech.bodies[g]), -g))
    return dataclasses.replace(mech, joints=keep, ground=ground)


def add_slides(asm, mech, slides: dict, model: str = ""):
    """The mechanism with a slide joint for each entry of physics.yaml's ``slides``: the
    group holding ``part`` slides on the group holding ``on`` along ``axis`` (the model's
    LDraw frame), through the part's origin. A collar that slides up a trunk, or an insert
    between two rails, has no TDL connector that gives this, so the environment declares
    it. The slide's range and friction go under ``joints`` like any other joint, in mm.

    ``tilt`` lets the sliding part also turn about a fixed line on the part it slides on,
    such as the edge of a beam it rests on: ``at`` is a point on the line and ``axis`` its
    direction (LDU, the model's LDraw frame), and ``range`` the turn in degrees. MuJoCo
    turns the part about the line first and then slides it along its own turned axis.
    ``touch`` names parts on the slide's parent the part rests on or slides under, which
    collide with it although MuJoCo skips contacts between a body and its parent."""
    from robotbench.solve.mechanism import Joint, Tilt

    joints = list(mech.joints)
    for name, s in slides.items():
        part, on = str(s["part"]), str(s["on"])
        for pid in (part, on):
            if (pid, "main") not in mech.group_of:
                raise ValueError(
                    f"physics.yaml: slide '{name}' of '{model}' names '{pid}', "
                    "which isn't in the model."
                )
        if mech.group_of[(part, "main")] == mech.group_of[(on, "main")]:
            raise ValueError(
                f"physics.yaml: slide '{name}' of '{model}': '{part}' and '{on}' "
                "are one rigid group."
            )
        axis = np.asarray(s.get("axis", [0, -1, 0]), float)
        axis = axis / np.linalg.norm(axis)
        point = np.asarray(asm.instances[part].matrix[:3, 3], float)
        tilt = None
        t = s.get("tilt")
        if t:
            touch = tuple(str(x) for x in t.get("touch") or ())
            for pid in touch:
                if (pid, "main") not in mech.group_of:
                    raise ValueError(
                        f"physics.yaml: slide '{name}' of '{model}' touches '{pid}', "
                        "which isn't in the model."
                    )
            tax = np.asarray(t["axis"], float)
            tilt = Tilt(np.asarray(t["at"], float), tax / np.linalg.norm(tax), touch)
        joints.append(
            Joint(
                "prismatic",
                (on, "main"),
                (part, "main"),
                point,
                axis,
                label=f"slide {name}",
                tilt=tilt,
            )
        )
    return dataclasses.replace(mech, joints=joints)


def moving_only(mech, parts: list[str], riders: list[str] = ()):
    """The mechanism with only the joints of the rigid groups that hold these parts. Every
    other joint is held rigid, so its bodies weld to the model's base or to the moving
    group they hang from.

    ``riders`` (physics.yaml) names parts whose every joint is held rigid, so each rides
    on the part it is joined to. A pin held at both ends inside a moving part, such as the
    pins on M15's compost hatch crossbar, otherwise hinges on that part when the model has
    no joint to the part a dock holds, and swings loose."""
    named = {mech.group_of[(p, "main")] for p in parts if (p, "main") in mech.group_of}
    ride = {mech.group_of[(p, "main")] for p in riders if (p, "main") in mech.group_of}
    adj: dict[int, set[int]] = {}
    for j in mech.joints:
        x, y = mech.group_of[j.a], mech.group_of[j.b]
        adj.setdefault(x, set()).add(y)
        adj.setdefault(y, set()).add(x)

    # Groups that no chain of joints links to the ground at all, such as M13's insert held
    # only by contact, are welded to the base by the body tree (world._tree), so they count
    # as base here too.
    linked = {mech.ground}
    todo = [mech.ground]
    while todo:
        for y in adj.get(todo.pop(), ()):
            if y not in linked:
                linked.add(y)
                todo.append(y)
    islands = set(range(len(mech.bodies))) - linked

    def reach_base(moving: set[int]) -> set[int]:
        """Groups that reach the ground without going through a moving group, and every
        group of an island."""
        out = {mech.ground} if mech.ground not in moving else set()
        todo = list(out)
        while todo:
            for y in adj.get(todo.pop(), ()):
                if y not in out and y not in moving:
                    out.add(y)
                    todo.append(y)
        return out | (islands - moving)

    # A pin or axle that the moving part turns on keeps its joints too, so the part turns on
    # the pin and the pin in the base. Folding the pin into a neighbor leaves one hinge. A
    # pin counts only when it also touches the base or another moving part: one that only
    # holds a rider onto the moving part rides along with it.
    idle = set(mech.idle)
    base0 = reach_base(named)
    groups = set(named)
    for g in idle - named:
        near = adj.get(g, set())
        if near & named and (near & (base0 - {g}) or len(near & named) > 1):
            groups.add(g)
    # Every other joint becomes a weld rather than going away. A moving part often hinges on
    # a group whose own joints to the base aren't named, such as M03's flag on a two-part
    # body. Dropping those joints cut the hinge's other side off from the base, so the body
    # tree never reached the hinge and the flag was welded in place.
    #
    # A group that isn't moving and can't reach the base without going through a moving
    # group only rides on it, such as the rock scene on M03's platform. Its joints to the
    # moving groups become welds too, so it rides as part of that body instead of swinging
    # on pins of its own, which added a MuJoCo body and joint per pin.
    base = reach_base(groups)

    def keep(j) -> bool:
        x, y = mech.group_of[j.a], mech.group_of[j.b]
        if x in ride or y in ride:
            return False
        if x in groups and y in groups:
            return True
        if x in groups or y in groups:
            other = y if x in groups else x
            return other in base  # a hinge to the base; a rider is welded on
        return False

    joints = [j if keep(j) else dataclasses.replace(j, kind="fixed") for j in mech.joints]
    return dataclasses.replace(mech, joints=joints)


def _footprint(asm, mech) -> np.ndarray:
    """(x middle, y middle, lowest z) of a mechanism as built, in meters."""
    pts = np.vstack([group_points(asm, mech, g) for g in range(len(mech.bodies))])
    lo, hi = pts.min(0), pts.max(0)
    return np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])


def _in_polygon(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Even-odd test of (N, 2) points against a polygon."""
    x, y = pts[:, 0][:, None], pts[:, 1][:, None]
    x0, y0 = poly[:, 0][None, :], poly[:, 1][None, :]
    x1, y1 = np.roll(poly[:, 0], -1)[None, :], np.roll(poly[:, 1], -1)[None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        cross = ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
    return cross.sum(1) % 2 == 1


def _edges_cross(a: np.ndarray, b: np.ndarray) -> bool:
    """Whether any edge of polygon a crosses any edge of polygon b."""
    p, r = a, np.roll(a, -1, 0) - a
    q, s = b, np.roll(b, -1, 0) - b
    rxs = r[:, None, 0] * s[None, :, 1] - r[:, None, 1] * s[None, :, 0]
    qp = q[None, :, :] - p[:, None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (qp[..., 0] * s[None, :, 1] - qp[..., 1] * s[None, :, 0]) / rxs
        u = (qp[..., 0] * r[:, None, 1] - qp[..., 1] * r[:, None, 0]) / rxs
    return bool(np.any((rxs != 0) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)))


_DIRS = np.array(
    [[math.cos(a), math.sin(a)] for a in np.linspace(0, 2 * math.pi, 64, endpoint=False)]
)


def outline(points: np.ndarray) -> np.ndarray:
    """The convex outline of (N, 2) points, counterclockwise, for ``area_relation``. The
    points farthest out in 64 directions are kept first, so the outline has at most 64
    corners and lies within 0.12% of the outline's size inside the exact one. Andrew's
    monotone chain then orders them, which is quicker than Qhull."""
    pts = np.asarray(points, float)[:, :2]
    if len(pts) > 64:
        pts = pts[np.unique(np.argmax(pts @ _DIRS.T, axis=0))]
    pts = np.unique(np.round(pts, 3), axis=0)
    if len(pts) < 3:
        return pts
    p = pts.tolist()

    def half(seq):
        out: list = []
        for q in seq:
            while len(out) >= 2:
                (ax, ay), (bx, by) = out[-2], out[-1]
                if (bx - ax) * (q[1] - ay) - (by - ay) * (q[0] - ax) > 0:
                    break
                out.pop()
            out.append(q)
        return out

    lower, upper = half(p), half(reversed(p))
    return np.array(lower[:-1] + upper[:-1])


def area_relation(points: np.ndarray, area: np.ndarray, is_outline: bool = False) -> str:
    """ "inside", "partly" or "outside": where the outline of (N, 2) points lies against an
    area polygon, both in the same units. With ``is_outline`` the points are already a
    convex outline (``outline``), which saves working it out again for every area."""
    out = points if is_outline else outline(points)
    lo, hi = out.min(0), out.max(0)
    alo, ahi = area.min(0), area.max(0)
    if np.any(hi < alo) or np.any(lo > ahi):
        return "outside"
    inside = _in_polygon(out, area)
    crossing = _edges_cross(out, area)
    if inside.all() and not crossing:
        return "inside"
    if inside.any() or crossing or _in_polygon(area, out).any():
        return "partly"
    return "outside"


class FieldWorld(MujocoWorld):
    """A robot on an FLL field. The hub interface is MujocoWorld's: ``step(dt, refs)``,
    ``motor_angle``, ``poses`` and ``body_pose`` for the robot, and sensor reads through
    ``self.env``, an ``Environment`` with the field's mat.

    robot: a Mechanism, an Assembly or a TDL file.
    environment: a FieldEnvironment or an environment folder.
    start: the robot's start pose (x mm, y mm, heading deg) in mat coordinates. The
        middle of the robot's footprint goes to (x, y), and heading turns the robot
        counterclockwise from how it is built in its TDL file. The default is the middle
        of the mat. ``origin_pose`` gives the pose for a start that places the robot
        file's origin instead.
    setup: the match setup (docks and variant) for an environment folder. The default is
        the environment's default docks and variant. ``reset`` can change it.
    mat: the floor image the color sensor reads, as a ``Mat`` or an image file the size of
        the mat. It replaces the environment's mat image. ``set_mat`` changes it later.
    fold_idle: fold idle bodies into their neighbors and the held-rigid parts of each
        mission model into its root body (``BuildOptions.fold_idle``).
    split: give a hollow body, such as a basket, several hulls (``physics.collision``),
        and give each motor-driven arm contact pairs with the rest of the robot.
    equipment: team equipment on the field that isn't part of the robot, such as a push
        frame the robot leaves at a model (SIM-12): name -> (TDL file, Mechanism or
        Assembly, (x mm, y mm, heading deg)). Each is a free body whose FieldState body is
        ``<name>`` with kind "equipment", so the No Equipment Constraint sees it.
    team_pieces: team-built scoring pieces (SIM-13): slot -> (file in the project's pieces
        folder, (x, y, heading)), placed like a mission model. The body is ``piece:<slot>``
        with kind "team-piece".
    watch: log a "condition" event whenever a watched scoring condition of the environment
        changes, and a "home" event whenever the robot comes home or leaves (``watch``).
    sleep: let bodies at rest sleep, so a field of resting models costs little. MuJoCo
        wakes a sleeping body when something touches it. Results with sleep differ a
        little from results without it, so the setting is fixed per world and
        ``drawn_values`` reports it.
    """

    def __init__(
        self,
        robot,
        environment: FieldEnvironment | str | Path,
        changes: RandomChanges | None = None,
        seed: int = 0,
        start: tuple[float, float, float] | None = None,
        realism: Realism | None = None,
        setup=None,
        mat: Mat | str | Path | None = None,
        fold_idle: bool = True,
        sleep: bool = True,
        split: bool = True,
        equipment: dict | None = None,
        team_pieces: dict | None = None,
        watch: bool = True,
    ):
        self.field = (
            environment
            if isinstance(environment, FieldEnvironment)
            else load_field_environment(environment, setup)
        )
        self.base = realism or Realism()
        self.realism = dataclasses.replace(self.base)
        self.changes = changes or RandomChanges()
        self.fold_idle = bool(fold_idle)
        self.sleep = bool(sleep)
        self.split = bool(split)
        mat_w, mat_h = self.field.mat_size_mm
        self.start = start or (mat_w / 2, mat_h / 2, 0.0)
        self.env = Environment(None)
        self.env.world = self
        self.set_mat(mat if mat is not None else self.field.mat_image)
        self.time = 0.0
        self.max_drift = 0.0
        self.seed = int(seed)
        self._loaded: dict[Path, tuple] = {}  # model file -> (assembly, mechanism)
        self._model_parts: dict[tuple, tuple[Owner, object]] = {}
        self._extras = [
            (str(name), "equipment", src, tuple(at))
            for name, (src, at) in (equipment or {}).items()
        ] + [
            (f"piece:{slot}", "team-piece", src, tuple(at))
            for slot, (src, at) in (team_pieces or {}).items()
        ]
        self._removed: dict[str, np.ndarray] = {}
        self._watcher = None
        self._watch_every = 25
        self._set_robot_owner(_to_mechanism(robot))
        self._owners = [self._robot] + self._field_owners()
        self._compile(find_overlaps=True)
        self.watch(watch)
        self.reset(seed)

    # --- building -------------------------------------------------------------------------

    def _set_robot_owner(self, mech) -> None:
        self.mech = mech
        self.asm = mech.asm
        self.n = len(mech.bodies)
        self._x0 = np.tile(np.eye(4), (self.n, 1, 1))
        robot = Owner("robot", self.asm, mech, {}, "", kind="robot")
        # The robot file the mechanism was read from keys the cache, as a model file does.
        rkey = fieldcache.model_key(self.asm)
        robot.center = np.asarray(fieldcache.footprint(self.asm, mech, rkey), float)
        real = self.base
        opts = BuildOptions(
            free=True,
            hulls=True,
            skip_contained=True,
            switchable_lash=True,
            named=True,
            tire=TIRE,
            hull=ROBOT,
            hull_friction=real.friction["plastic-plastic"],
            fold_idle=self.fold_idle,
            split=self.split,
            split_fill=ROBOT_SPLIT_FILL,
            max_pieces=ROBOT_MAX_PIECES,
            shapes=assembly_shapes(self.asm),
        )
        part = fieldcache.mechanism_xml(self.asm, mech, real, opts, rkey)
        robot.names = part.names
        robot.outline = dict(part.names.get("outline") or {})
        robot.names["arm_pairs"] = self._arm_pairs(part) if self.split else []
        self._robot, self._robot_part = robot, part

    def _arm_pairs(self, part) -> list[tuple[str, str]]:
        """Geom name pairs between the robot's motor-driven arms and the rest of the robot
        (``collision.arm_pairs``), found on a model of the robot alone."""
        import mujoco

        names = part.names
        xml = "\n".join(
            [
                '<mujoco model="robot-sweep">',
                '  <default><geom contype="0" conaffinity="0"/></default>',
                "  <asset>",
                *part.assets,
                "  </asset>",
                "  <worldbody>",
                *part.body,
                "  </worldbody>",
                "</mujoco>",
            ]
        )
        model = mujoco.MjModel.from_xml_string(xml)
        geoms = [model.geom(n).id for _g, n in names["hull_geoms"]]
        wheels = [model.geom(n).id for n in list(names["tires"]) + names["balls"]]
        motors = [jn for jn, _s in names["motors"].values()]
        couplings = [(f"j{ga}", f"j{gb}") for _k, _e, _t, ga, gb, *_ in names["meshes"]]
        found = arm_pairs(model, motors, couplings, geoms, wheels)
        return [(model.geom(a).name, model.geom(b).name) for a, b in found]

    def _field_owners(self) -> list[Owner]:
        """One owner per placement, each with its MJCF part. Model files and parts are
        kept, so a new match setup or a new robot doesn't read or build them again."""
        owners, parts = [], []
        for k, pl in enumerate(self.field.models):
            loose = self.field.loose_parts(pl)
            # Parts that move: the environment's joints and physics.yaml's moving parts.
            moving = list(pl.joints)
            slides: dict = {}
            for mid in pl.ids:
                moving += [str(p) for p in self.field.model_physics(mid).get("moving") or []]
                slides.update(self.field.model_physics(mid).get("slides") or {})
            moving += [str(s["part"]) for s in slides.values()]
            # A joint's "touch" (physics.yaml joints): its moving part against those parts.
            touch: list[tuple[str, str]] = []
            for mid in pl.ids:
                entry = self.field.env.model(mid)
                conf = self.field.model_physics(mid).get("joints") or {}
                for jname, jc in conf.items():
                    pid = entry.joints.get(jname) if entry is not None else None
                    if not isinstance(jc, dict) or not jc.get("touch") or not pid:
                        continue
                    part = str(pid).strip().lstrip("-").strip()
                    touch += [(part, str(t)) for t in jc["touch"]]
            riders: list[str] = []
            for mid in pl.ids:
                riders += [str(p) for p in self.field.model_physics(mid).get("riders") or []]
            key = (
                k,
                pl.name,
                str(pl.file),
                pl.mount,
                tuple(moving),
                tuple(touch),
                tuple(riders),
                repr(sorted((n, sorted(s.items())) for n, s in slides.items())),
                tuple((n, tuple(ps)) for n, ps in loose.items()),
                self._held_part(pl),
            )
            if key not in self._model_parts:
                if pl.file not in self._loaded:
                    self._loaded[pl.file] = _load_file(pl.file)
                asm, mech = self._loaded[pl.file]
                if slides:
                    mech = add_slides(asm, mech, slides, pl.name)
                held = self._held_group(mech, pl)
                if held is not None:
                    mech = dataclasses.replace(mech, ground=held)
                for p in riders:
                    if (p, "main") not in mech.group_of:
                        raise ValueError(
                            f"physics.yaml: rider '{p}' of '{pl.name}' isn't in the model."
                        )
                mech = moving_only(mech, moving, riders)
                groups = self._loose_groups(mech, loose)
                if groups:
                    mech = without_loose(mech, [g for gs in groups.values() for g in gs])
                o = Owner(pl.name, asm, mech, {}, f"m{k}_", pl.mount, pl.at, loose=groups)
                o.kind = "piece" if pl.mount == "loose" else "model"
                mkey = self._model_key(pl.file, asm)
                low = fieldcache.footprint(asm, mech, mkey)[2]
                o.center = np.array([0.0, 0.0, low])  # TDL origin
                shapes = assembly_shapes(asm)
                for mid in pl.ids:
                    shapes.update(read_collision(self.field.model_physics(mid).get("collision")))
                for pa, pb in touch:
                    for pid in (pa, pb):
                        if (pid, "main") not in mech.group_of:
                            raise ValueError(
                                f"physics.yaml: a joint of '{pl.name}' touches '{pid}', "
                                "which isn't in the model."
                            )
                opts = dataclasses.replace(self._mount_xml(o, shapes), touch=tuple(touch))
                part = fieldcache.mechanism_xml(asm, mech, self.base, opts, mkey)
                o.names = part.names
                o.outline = dict(part.names.get("outline") or {})
                springs = {}
                for mid in pl.ids:
                    springs.update(self.field.model_physics(mid).get("springs") or {})
                o.names["springs"] = add_springs(o, part, springs)
                self._model_parts[key] = (o, part)
            o, part = self._model_parts[key]
            o.at = pl.at
            owners.append(o)
            parts.append(part)
        for k, (name, kind, src, at) in enumerate(self._extras):
            key = ("extra", name, str(src) if isinstance(src, (str, Path)) else id(src))
            if key not in self._model_parts:
                if isinstance(src, (str, Path)):
                    if Path(src) not in self._loaded:
                        self._loaded[Path(src)] = _load_file(src)
                    asm, mech = self._loaded[Path(src)]
                else:
                    mech = _to_mechanism(src)
                    asm = mech.asm
                mech = moving_only(mech, [])  # equipment moves as one rigid piece
                o = Owner(name, asm, mech, {}, f"e{k}_", "loose", at, kind=kind)
                mkey = self._model_key(src, asm) if isinstance(src, (str, Path)) else None
                o.center = np.array([0.0, 0.0, fieldcache.footprint(asm, mech, mkey)[2]])
                opts = self._mount_xml(o, assembly_shapes(asm))
                part = fieldcache.mechanism_xml(asm, mech, self.base, opts, mkey)
                o.outline = dict(part.names.get("outline") or {})
                o.names = part.names
                o.names["springs"] = []
                self._model_parts[key] = (o, part)
            o, part = self._model_parts[key]
            o.at = at
            owners.append(o)
            parts.append(part)
        self._field_parts = parts
        return owners

    def _held_part(self, pl) -> str | None:
        """The part physics.yaml's ``hold: {part: ...}`` names for a placement: the part
        the Dual Lock or dock holds."""
        for mid in pl.ids:
            part = (self.field.model_physics(mid).get("hold") or {}).get("part")
            if part:
                return str(part)
        return None

    def _held_group(self, mech, pl) -> int | None:
        """The body group of ``_held_part``, which becomes the model's root. With no part
        named, a held model with Dual Lock squares is held by the group under most of them:
        the tree's squares are under its beams, not its root brick, and the M10 snail's
        under a part that hinges on its root."""
        part = self._held_part(pl)
        if part is None and pl.mount in HELD_MOUNTS:
            _side, squares = self.field.duallock(pl.ids)
            counts: dict[int, int] = {}
            for _x, _z, on in squares:
                g = mech.group_of.get((on, "main"))
                if g is not None:
                    counts[g] = counts.get(g, 0) + 1
            if counts:
                return max(sorted(counts), key=lambda g: counts[g])
        if part is None:
            return None
        g = mech.group_of.get((part, "main"))
        if g is None:
            raise ValueError(
                f"physics.yaml: model '{pl.name}' holds part '{part}', which isn't in "
                f"{pl.file.name}."
            )
        return g

    def _model_key(self, path, asm) -> str | None:
        """``fieldcache.model_key`` of a model file, worked out once per world."""
        keys = self.__dict__.setdefault("_model_keys", {})
        path = Path(path)
        if path not in keys:
            keys[path] = fieldcache.model_key(asm, path)
        return keys[path]

    @staticmethod
    def _loose_groups(mech, loose: dict) -> dict[str, list[int]]:
        """Body groups of each loose body of a placement: every group that holds one of
        the body's parts. A group goes to the first body that names it. A body that would
        take every group of its model is left out, so the model keeps a root."""
        from robotbench.physics.fieldstate import _parse_part

        out: dict[str, list[int]] = {}
        taken: set[int] = set()
        for name, pids in loose.items():
            gs = set()
            for pid in pids:
                g = mech.group_of.get((_parse_part(pid)[0], "main"))
                if g is not None and g not in taken:
                    gs.add(g)
            if not gs or len(taken | gs) >= len(mech.bodies):
                continue
            taken |= gs
            out[name] = sorted(gs)
        return out

    def _compile(self, find_overlaps: bool) -> None:
        """Build the MuJoCo model from the owners' parts. With ``find_overlaps``, first find
        the model bodies that touch where the environment puts them, so they don't push
        each other apart. Without it, the body pairs found last time stay excluded."""
        import mujoco

        parts = [self._robot_part, *self._field_parts]
        if find_overlaps:
            model = mujoco.MjModel.from_xml_string(self._build_xml(parts, exclude=[]))
            self._exclude = self._overlapping(model)
        self.xml = self._build_xml(parts, exclude=self._exclude)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.names = self._owners[0].names
        self._adapter = None
        self._index()
        self._tracker = EventTracker(self)
        self._mech = ModelMechanics(self)
        self._geom_class = (self.model.geom_contype.copy(), self.model.geom_conaffinity.copy())
        # The driven gear's joint of each robot gear mesh, for the backlash jerk (SIM-49).
        mesh_dofs = []
        for k, _en, _tn, _ga, gb, *_ in self._owners[0].names["meshes"]:
            j = self.model.joint(f"j{gb}").id
            mesh_dofs.append((k, int(self.model.jnt_dofadr[j])))
        self._mesh_k = [k for k, _ in mesh_dofs]
        self._mesh_dofs = np.array([a for _, a in mesh_dofs], int)
        self._peaks()
        m = self.model
        self._owner_joints = {
            o.name: [j for j in range(m.njnt) if m.joint(j).name.startswith(o.prefix)]
            for o in self._owners[1:]
        }

    def _root_pose(self, o: Owner, at: tuple[float, float, float]):
        """Root body position and quaternion that put the owner's ``center`` at ``at``."""
        r = _rot_z(at[2])
        pos = np.array([at[0] / 1000, at[1] / 1000, 0.0]) - r @ o.center
        return pos, _quat_z(at[2])

    @staticmethod
    def _has_moving(o: Owner) -> bool:
        """Whether a field model keeps any joint that turns or slides."""
        return any(j.kind != "fixed" for j in o.mech.joints)

    def _mount_xml(self, o: Owner, shapes: dict | None = None) -> BuildOptions:
        pos, quat = self._root_pose(o, o.at)
        # dual-lock: the root has no joint, so it is welded to the world. SIM-8 changes this
        # to a free joint plus a weld equality that lets go above a force limit.
        return BuildOptions(
            prefix=o.prefix,
            free=o.mount in FREE_MOUNTS,
            root_pos=_fmt(pos),
            root_quat=_fmt(quat),
            hulls=True,
            primitives=False,
            skip_contained=True,
            switchable_lash=True,
            actuators=False,
            named=True,
            hull=HELD if o.mount in HELD_MOUNTS else FIELD,
            # Only the body the hold welds lets go of the mat. A part that turns on it,
            # such as a flap or a linkage, rests on the mat.
            moving_hull=FIELD,
            hull_friction=self.base.friction["plastic-plastic"],
            fold_idle=self.fold_idle,
            split=self.split,
            # A model with parts that turn is split at the robot's fill, so its links swing
            # past the real parts, not into the hull around them. M03's single base hull
            # filled the open frame its four-bar turns in and stopped the flag at 26 degrees.
            split_fill=ROBOT_SPLIT_FILL if self._has_moving(o) else None,
            keep_moving_hulls=True,
            shapes=shapes,
            detach=dict(o.loose) or None,
            detach_hull=FIELD,
            # A gripped body touches its model with no overlap, so it doesn't push on its
            # grip (``collision.separate``).
            detach_overlap={n: 0.0 for n in o.loose if self._gripped(n)},
        )

    def _gripped(self, name: str) -> bool:
        """Whether physics.yaml gives the loose body ``name`` a grip."""
        return (self.field.loose_settings().get(name) or {"grip": {}})["grip"] is not None

    def _new_data(self, model, offsets: dict | None = None):
        """A new MjData with every mission model and piece at its ``at``, moved by its
        offset (x mm, y mm, heading deg) from ``offsets``.

        A model held to the mat is moved in the model before the MjData is made, because
        with sleep on MuJoCo works out where a body welded to the world is only then.
        """
        import mujoco

        poses = {}
        for o in self._owners[1:]:
            dx, dy, dh = (offsets or {}).get(o.name, (0.0, 0.0, 0.0))
            poses[o.name] = self._root_pose(o, (o.at[0] + dx, o.at[1] + dy, o.at[2] + dh))
            if o.mount not in FREE_MOUNTS:
                root = model.body(f"{o.prefix}b{o.mech.ground}").id
                model.body_pos[root], model.body_quat[root] = poses[o.name]
        data = mujoco.MjData(model)
        for o in self._owners[1:]:
            if o.mount in FREE_MOUNTS:
                pos, quat = poses[o.name]
                adr = model.jnt_qposadr[model.joint(f"{o.prefix}root").id]
                # A loose piece starts 0.2 mm above the mat and drops onto it. A held model
                # doesn't touch the mat, so it stays where it is put.
                lift = 0.0002 if o.mount == "loose" else 0.0
                data.qpos[adr : adr + 3] = pos + [0, 0, lift]
                data.qpos[adr + 3 : adr + 7] = quat
            # A loose body split from the model starts where it sits on the model. Its frame
            # is at its center of mass (``LooseBody.frame``), turned with the model.
            for d in o.names.get("detached", {}).values():
                pos, quat = poses[o.name]
                r = np.zeros(9)
                mujoco.mju_quat2Mat(r, np.asarray(quat, float))
                frame = np.asarray(d.get("frame", np.zeros(3)), float)
                adr = model.jnt_qposadr[model.joint(d["joint"]).id]
                data.qpos[adr : adr + 3] = pos + r.reshape(3, 3) @ frame
                data.qpos[adr + 3 : adr + 7] = quat
        return data

    @staticmethod
    def _pivot_anchor(o: Owner, name: str, dd: dict, pivot) -> tuple[str, list[np.ndarray]]:
        """The body a loose body's pivot joins it to, and the pivot's points (m) in the loose
        body's frame: the center of the connector ``pivot`` names ("<part>.<connector>"),
        or for a hinge ({"at": ..., "axis": ...}) two points 10 LDU either side of it along
        the axis. The body the connector's part belongs to is the one the pivot rides on,
        so a pivot on a part that turns turns with it."""
        from robotbench.physics.world import LDU, TO_MJ, _mj

        ref = pivot["at"] if isinstance(pivot, dict) else pivot
        axis = pivot.get("axis") if isinstance(pivot, dict) else None
        iid, _, cname = ref.partition(".")
        inst = o.asm.instances.get(iid)
        if inst is None:
            raise ValueError(
                f"physics.yaml: the pivot of loose body '{name}' names part '{iid}', which "
                f"isn't in {o.name}'s model."
            )
        c = inst.part.connector(cname)
        if c is None:
            raise ValueError(
                f"physics.yaml: the pivot of loose body '{name}' names connector '{cname}', "
                f"which {inst.part.name} '{iid}' doesn't have."
            )
        g = o.mech.group_of[(iid, c.body)]
        if g in dd["groups"]:
            raise ValueError(
                f"physics.yaml: the pivot of loose body '{name}' is on '{iid}', which is part "
                "of the loose body. Name a connector on the part it hangs from."
            )
        point = _mj((inst.matrix @ np.r_[c.center, 1.0])[:3])
        frame = np.asarray(dd.get("frame", np.zeros(3)), float)
        if axis is None:
            return o.names["bodies"][g], [point - frame]
        u = inst.matrix[:3, :3] @ c.axis if axis == "hole" else np.asarray(axis, float)
        u = TO_MJ @ (u / np.linalg.norm(u))
        return o.names["bodies"][g], [point - frame - u * 10 * LDU, point - frame + u * 10 * LDU]

    def _build_xml(self, parts: list, exclude: list[tuple[str, str]]) -> str:
        sleep = '<flag sleep="enable"/>' if self.sleep else ""
        lines = [
            '<mujoco model="robotbench-field">',
            f'  <option timestep="{TIMESTEP}" integrator="implicitfast"'
            f' cone="elliptic" impratio="10">{sleep}</option>',
            '  <default><geom contype="0" conaffinity="0" rgba="0.6 0.6 0.6 1"/>'
            '<joint damping="0.0005" armature="0.00002"/></default>',
        ]
        assets = [a for p in parts for a in p.assets]
        if assets:
            lines += ["  <asset>"] + ["    " + a for a in assets] + ["  </asset>"]
        lines += self._world_xml(parts)
        lines += self._contact_xml(exclude)
        # A held model's weld. ``ModelMechanics.reset`` sets its anchor and pose.
        holds = [
            f'<weld name="{o.prefix}lock" body1="{o.prefix}b{o.mech.ground}" {WELD}/>'
            for o in self._owners[1:]
            if o.mount in HELD_MOUNTS
        ]
        # A loose body's grip on the body it rests on (``physics.fieldmodels``), or on the
        # body of the part its grip's ``on`` names.
        for o in self._owners[1:]:
            for name, dd in o.names.get("detached", {}).items():
                on = ((self.field.loose_settings().get(name) or {}).get("grip") or {}).get("on")
                if on:
                    g = o.mech.group_of.get((str(on), "main"))
                    if g is None or g in dd["groups"]:
                        raise ValueError(
                            f"physics.yaml: the grip of loose body '{name}' holds on to "
                            f"'{on}', which isn't a part of {o.name}'s model outside the body."
                        )
                    dd["rests_on_body"] = o.names["bodies"][g]
                if self._gripped(name):
                    holds.append(
                        f'<weld name="{o.prefix}grip{dd["groups"][0]}" body1="{dd["body"]}" '
                        f'body2="{dd["rests_on_body"]}" {WELD}/>'
                    )
                pivot = (self.field.loose_settings().get(name) or {}).get("pivot")
                if pivot:
                    body2, points = self._pivot_anchor(o, name, dd, pivot)
                    for k, a in enumerate(points):
                        holds.append(
                            f'<connect name="{o.prefix}pivot{dd["groups"][0]}_{k}" '
                            f'body1="{dd["body"]}" body2="{body2}" '
                            f'anchor="{a[0]:.6f} {a[1]:.6f} {a[2]:.6f}" {WELD}/>'
                        )
        for tag, items in (
            ("equality", [e for p in parts for e in p.equalities] + holds),
            ("tendon", [e for p in parts for e in p.tendons]),
            ("actuator", [e for p in parts for e in p.actuators]),
        ):
            if items:
                lines += [f"  <{tag}>"] + ["    " + e for e in items] + [f"  </{tag}>"]
        lines.append("</mujoco>")
        return "\n".join(lines) + "\n"

    WALLS = ("wall_bottom", "wall_top", "wall_left", "wall_right")

    def _world_xml(self, parts: list) -> list[str]:
        """The worldbody: the mat as the floor, the border walls and every mechanism."""
        real = self.base
        lines = ["  <worldbody>"]
        x0, y0, x1, y1 = (v / 1000 for v in self.field.walls_mm)
        lines.append(
            f'    <geom name="floor" type="plane" pos="{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} 0" '
            f'size="{(x1 - x0) / 2 + 0.5:.4f} {(y1 - y0) / 2 + 0.5:.4f} 0.1" {FLOOR_ATTRS} '
            f'friction="{real.friction["plastic-mat"]} 0.005 0.0001" '
            f'solref="0.004 1" rgba="0.9 0.9 0.9 1"/>'
        )
        t = self.field.wall_thickness_mm / 2000
        h = self.field.wall_height_mm / 2000
        walls = (
            ((x0 + x1) / 2, y0 - t, (x1 - x0) / 2 + 2 * t, t),
            ((x0 + x1) / 2, y1 + t, (x1 - x0) / 2 + 2 * t, t),
            (x0 - t, (y0 + y1) / 2, t, (y1 - y0) / 2),
            (x1 + t, (y0 + y1) / 2, t, (y1 - y0) / 2),
        )
        for name, (cx, cy, sx, sy) in zip(self.WALLS, walls, strict=True):
            lines.append(
                f'    <geom name="{name}" type="box" pos="{cx:.4f} {cy:.4f} {h:.4f}" '
                f'size="{sx:.4f} {sy:.4f} {h:.4f}" {WALL.attrs()} '
                f'friction="{real.friction["plastic-wood"]} 0.005 0.0001" '
                f'rgba="0.55 0.4 0.25 1"/>'
            )
        for p in parts:
            lines += p.body
        lines.append("  </worldbody>")
        return lines

    def _contact_xml(self, exclude: list[tuple[str, str]]) -> list[str]:
        """Explicit pairs for tires and casters on plastic, and excluded body pairs."""
        real = self.base
        field_geoms = list(self.WALLS) + [
            gname for o in self._owners[1:] for _g, gname in o.names["hull_geoms"]
        ]
        robot = self._owners[0].names
        pairs = []
        # A motor-driven arm against the rest of the robot, which MuJoCo skips otherwise.
        mu = real.friction["plastic-plastic"]
        for a, b in robot.get("arm_pairs", []):
            pairs.append(
                f'<pair geom1="{a}" geom2="{b}" condim="3" '
                f'friction="{mu} {mu} 0.005 0.0001 0.0001" '
                f'solref="{HARD_SOLREF}" solimp="{HARD_SOLIMP}"/>'
            )
        for gname in list(robot["tires"]) + robot["balls"]:
            for other in field_geoms:
                mu = real.friction[_pair_material(gname in robot["tires"], other in self.WALLS)]
                pairs.append(
                    f'<pair geom1="{gname}" geom2="{other}" condim="3" '
                    f'friction="{mu} {mu} 0.005 0.0001 0.0001" '
                    f'solref="{HARD_SOLREF}" solimp="{HARD_SOLIMP}"/>'
                )
        # A tilting slide against the parts of its parent it rests on or slides under.
        mu = real.friction["plastic-plastic"]
        for o in self._owners[1:]:
            for a, b in o.names.get("touch", []):
                pairs.append(
                    f'<pair geom1="{a}" geom2="{b}" condim="3" '
                    f'friction="{mu} {mu} 0.005 0.0001 0.0001" '
                    f'solref="{HARD_SOLREF}" solimp="{HARD_SOLIMP}"/>'
                )
        excludes = [f'<exclude body1="{a}" body2="{b}"/>' for a, b in exclude]
        for o in self._owners[1:]:
            for ga, gb in o.names["loops"]:
                excludes.append(f'<exclude body1="{o.prefix}b{ga}" body2="{o.prefix}b{gb}"/>')
        contact = pairs + sorted(set(excludes))
        if not contact:
            return []
        return ["  <contact>"] + ["    " + c for c in contact] + ["  </contact>"]

    def _overlapping(self, model) -> list[tuple[str, str]]:
        """Body pairs of mission models and pieces whose hulls overlap as built by more than
        ``OVERLAP_MM``, within one model or between two, so models placed close together
        don't start pushed apart. Parts that only rest against each other as built, such as
        M13's young trees leaning on its end frames, keep their contact: excluding every
        pair within the margin let the trees fall through the frames."""
        import mujoco

        data = self._new_data(model)
        model.geom_margin[:] = 0.0005
        mujoco.mj_forward(model, data)
        # A loose body rests on its own model, and its hulls were cut to touch it.
        loose = {d["body"] for o in self._owners[1:] for d in o.names.get("detached", {}).values()}
        out = set()
        for c in data.contact[: data.ncon] if data.ncon else []:
            b1 = model.body(model.geom_bodyid[c.geom1]).name
            b2 = model.body(model.geom_bodyid[c.geom2]).name
            p1, p2 = b1.split("_")[0], b2.split("_")[0]
            if p1 == p2 and (b1 in loose or b2 in loose):
                continue
            if c.dist > -OVERLAP_MM / 1000:
                continue  # touching or resting, not overlapping
            if b1 != b2 and p1.startswith("m") and p2.startswith("m"):
                out.add(tuple(sorted((b1, b2))))
        return sorted(out)

    def _index(self) -> None:
        import mujoco

        m = self.model
        robot = self._owners[0]
        names = robot.names
        self._jadr = {
            mo: (m.jnt_qposadr[m.joint(jn).id], m.jnt_dofadr[m.joint(jn).id], s)
            for mo, (jn, s) in names["motors"].items()
        }
        self._act = {mo: m.actuator(f"m_{mo}").id for mo in names["motors"]}
        for o in self._owners:
            o.root = m.body(f"{o.prefix}b{o.mech.ground}").id
            o.bodies = {g: m.body(n).id for g, n in o.names["bodies"].items()}
            if o.outline:
                continue  # an owner kept from an earlier build
            # Outlines for the area checks: every part, wheels included.
            for g in set(o.names["hulls"]) | {o.mech.ground}:
                h = hull_points(group_points(o.asm, o.mech, g), 32)
                if h is not None:
                    o.outline[g] = h
        # The robot never sleeps: its motors hold it, and a program can start them at any
        # tick.
        robot_tree = m.body_treeid[self._owners[0].root]
        if robot_tree >= 0:
            m.tree_sleep_policy[robot_tree] = mujoco.mjtSleepPolicy.mjSLEEP_NEVER
        self._field_index = np.array(
            [b for o in self._owners[1:] for _g, b in sorted(o.bodies.items())], int
        )
        self._loose: dict[str, LooseBody] = {}
        for o in self._owners[1:]:
            for name, dd in o.names.get("detached", {}).items():
                j = m.joint(dd["joint"]).id
                groups = list(dd["groups"])
                mine = set(groups)
                pts = np.vstack([group_points(o.asm, o.mech, g) for g in groups])
                lo, hi = pts.min(0), pts.max(0)
                self._loose[name] = LooseBody(
                    name,
                    o,
                    groups,
                    m.body(dd["body"]).id,
                    int(m.jnt_qposadr[j]),
                    int(m.jnt_dofadr[j]),
                    [m.geom(gn).id for g, gn in o.names["hull_geoms"] if g in mine],
                    np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]),
                    np.asarray(dd.get("frame", np.zeros(3)), float),
                )
                pivot = f"{o.prefix}pivot{groups[0]}_"
                self._loose[name].pivot = [
                    i
                    for i in range(m.neq)
                    if (m.equality(i).name or "").startswith(pivot)
                    and m.equality(i).name[len(pivot) :].isdigit()
                ]
        # Loose bodies whose frame isn't at their model's origin, for ``model_xpos``.
        self._offset = {lb.body: lb.frame for lb in self._loose.values() if lb.frame.any()}
        self._offset_ids = np.array(sorted(self._offset), int)
        self._offset_vecs = np.array([self._offset[b] for b in self._offset_ids]).reshape(-1, 3)
        root = m.joint("root")
        self._root_q = m.jnt_qposadr[root.id]
        self._root_v = m.jnt_dofadr[root.id]
        self._tires = {m.geom(g).id: iid for g, iid in names["tires"].items()}
        self._tire_size0 = {gid: m.geom_size[gid].copy() for gid in self._tires}
        self._balls = [m.geom(g).id for g in names["balls"]]
        self._robot_hulls = [m.geom(g).id for _g, g in names["hull_geoms"]]
        field_ids = [m.geom(w).id for w in self.WALLS]
        for o in self._owners[1:]:
            field_ids += [m.geom(g).id for _g, g in o.names["hull_geoms"]]
        self._field_geoms = field_ids
        self._floor = m.geom("floor").id
        robot_geoms = set(self._tires) | set(self._balls) | set(self._robot_hulls)
        self._is_robot = np.zeros(m.ngeom, bool)
        self._is_robot[list(robot_geoms)] = True
        self._is_field = np.zeros(m.ngeom, bool)
        self._is_field[field_ids] = True
        self._walls = [m.geom(w).id for w in self.WALLS]
        # MuJoCo may store either geom of a pair first, so look at both.
        self._pair_tire = []
        for i in range(m.npair):
            g = (int(m.pair_geom1[i]), int(m.pair_geom2[i]))
            iid = self._tires.get(g[0], self._tires.get(g[1]))
            self._pair_tire.append((i, iid, g[0] in self._walls or g[1] in self._walls))
        self._lash = []
        for k, en, tn, *_ in names["meshes"]:
            eq = m.equality(en).id if en else None
            self._lash.append((k, eq, m.tendon(tn).id if tn else None))
        self._model_lash = [
            (m.equality(en).id, m.tendon(tn).id)
            for o in self._owners[1:]
            for _k, en, tn, *_ in o.names["meshes"]
            if en and tn
        ]
        hubs = [i.id for i in self.asm.placed() if i.part.kind == "hub"]
        self.hub_id = hubs[0] if hubs else None

    # --- reset and random changes ---------------------------------------------------------

    def _draw(self, seed: int, ch: RandomChanges) -> dict:
        """Draw every random value for one reset. Each draw happens whether its change is
        on or off, in a fixed order."""
        rng = np.random.default_rng(seed)
        start = rng.uniform(-1, 1, 3) * [ch.start_xy_mm, ch.start_xy_mm, ch.start_heading_deg]
        models = {
            o.name: (
                rng.uniform(-1, 1, 3) * [ch.model_xy_mm, ch.model_xy_mm, ch.model_heading_deg]
            ).tolist()
            for o in self._owners[1:]
            if o.kind in ("model", "piece")
        }
        tire_ids = sorted(set(self._tires.values()))
        weak = int(rng.integers(len(tire_ids))) if tire_ids else 0
        tilt_dir = float(rng.uniform(0.0, 360.0))
        meshes = len(self.mech.meshes)
        lash_u = rng.uniform(0, 1, meshes)
        fric_u = rng.uniform(0, 1, len(FRICTION))
        base = self.base
        tire_mu = {iid: base.tire(iid) * ch.tire_grip for iid in tire_ids}
        if tire_ids and ch.one_tire_loss:
            tire_mu[tire_ids[weak]] *= 1.0 - ch.one_tire_loss
        if ch.backlash_mm is not None:
            lo, hi = ch.backlash_mm
            lash = (lo + lash_u * (hi - lo)).tolist()
        else:
            lash = [base.lash(k) for k in range(meshes)]
        friction = dict(base.friction)
        rubber_mat = 1.0
        if ch.contact_friction:
            for (key, r), u in zip(FRICTION.items(), fric_u, strict=True):
                value = r.low + u * (r.high - r.low)
                if key == "rubber-mat":
                    rubber_mat = value / base.tire_mu
                else:
                    friction[key] = value
            tire_mu = {k: v * rubber_mat for k, v in tire_mu.items()}
        return {
            "seed": int(seed),
            "start_offset": [float(v) for v in start],
            "model_offsets": models,
            "tire_mu": tire_mu,
            "tilt_deg": float(ch.tilt_deg) if ch.tilt_deg else base.gravity_tilt_deg,
            "tilt_toward_deg": tilt_dir if ch.tilt_deg else base.gravity_tilt_toward_deg,
            "motor_torque_scale": base.motor_torque_scale * ch.motor_scale,
            "motor_speed_scale": base.motor_speed_scale * ch.motor_scale,
            "backlash_mm": lash,
            "wheel_radius_scale": base.wheel_radius_scale * ch.wheel_radius_scale,
            "friction": friction,
            **draw_sensors(seed, ch, base),
        }

    def _apply(self, d: dict) -> None:
        m = self.model
        self.realism = dataclasses.replace(
            self.base,
            tire_mu_each=dict(d["tire_mu"]),
            mesh_backlash_mm=list(d["backlash_mm"]),
            wheel_radius_scale=d["wheel_radius_scale"],
            motor_torque_scale=d["motor_torque_scale"],
            motor_speed_scale=d["motor_speed_scale"],
            gravity_tilt_deg=d["tilt_deg"],
            gravity_tilt_toward_deg=d["tilt_toward_deg"],
            friction=dict(d["friction"]),
            **{k: float(d[k]) for k in SENSOR_KEYS},
        )
        r = self.realism
        m.opt.gravity[:] = r.gravity()
        f = r.friction
        m.geom_friction[self._floor, 0] = f["plastic-mat"]
        for gid in self._robot_hulls + self._field_geoms:
            m.geom_friction[gid, 0] = f["plastic-plastic"]
        for gid in self._walls:
            m.geom_friction[gid, 0] = f["plastic-wood"]
        for gid, iid in self._tires.items():
            m.geom_friction[gid, 0] = r.tire(iid)
            size = self._tire_size0[gid].copy()
            size[0] *= r.wheel_radius_scale
            m.geom_size[gid] = size
            m.geom_rbound[gid] = math.hypot(size[0], size[1])
            m.geom_aabb[gid, 3:] = [size[0], size[0], size[1]]
        for gid in self._balls:
            m.geom_friction[gid, 0] = r.caster_mu
        for i, iid, wall in self._pair_tire:
            mu = f[_pair_material(iid is not None, wall)]
            if iid is not None:
                mu *= r.tire(iid) / self.base.tire_mu
            m.pair_friction[i, :2] = mu
        set_tooth_bounce(m, r.gear_restitution)
        for k, eq, tendon in self._lash:
            self._set_lash(eq, tendon, r.lash(k))
        for eq, tendon in self._model_lash:
            self._set_lash(eq, tendon, self.base.backlash_mm)
        for mo, a in self._act.items():
            stall, _ = self._motor_limits(mo)
            m.actuator_ctrlrange[a] = (-stall, stall)

    def _set_lash(self, eq: int | None, tendon: int | None, lash: float) -> None:
        if eq is None or tendon is None:
            return
        half = lash / 0.4 / 2 * LDU
        self.model.eq_active0[eq] = lash <= 0
        self.model.tendon_range[tendon] = (-1.0, 1.0) if lash <= 0 else (-half, half)

    def reset(
        self,
        seed: int | None = None,
        changes: RandomChanges | None = None,
        start: tuple[float, float, float] | None = None,
        values: dict | None = None,
        docks: dict | None = None,
        variant: str | None = None,
    ) -> dict:
        """Put the field back to its start state with new random changes, and return the
        values drawn. The same seed and changes give the same world.

        values: drawn values to use instead of the ones the seed gives, with the keys of
            ``drawn_values``. ``model_offsets`` and ``tire_mu`` replace only the models and
            tires they name. The test runner draws its own values and passes them here.
        docks: dock id -> model id for the docks this reset changes, over the
            environment's default docks. None keeps the docks of the last reset.
        variant: the environment variant. None keeps the variant of the last reset.

        A new dock choice that only moves models takes effect at once. One that changes
        which models are on the field, or how they are mounted, builds the MuJoCo model
        again from the model files already read, which takes a few seconds.
        """
        if docks is not None or variant is not None:
            self._set_setup(docks, variant)
        if changes is not None:
            self.changes = changes
        if start is not None:
            self.start = start
        if seed is not None:
            self.seed = int(seed)
        self._drawn = self._draw(self.seed, self.changes)
        for key, v in (values or {}).items():
            if key not in self._drawn:
                raise KeyError(f"{key} isn't a drawn value. Use one of {', '.join(self._drawn)}.")
            if key in ("model_offsets", "tire_mu"):
                self._drawn[key].update({k: v[k] for k in v if k in self._drawn[key]})
            else:
                self._drawn[key] = v
        self._apply(self._drawn)
        # A new MjData rather than mj_resetData, so nothing of the last run (sleep state,
        # warm starts) carries into this one and a replay after a rebuild matches.
        self.data = self._new_data(self.model, self._drawn["model_offsets"])
        dx, dy, dh = self._drawn["start_offset"]
        sx, sy, sh = self.start
        self.place_robot((sx + dx, sy + dy, sh + dh))
        self._removed = {}
        self.model.geom_contype[:], self.model.geom_conaffinity[:] = self._geom_class
        self._mech.reset()
        self.time = 0.0
        self._ticks = 0
        self._home = None
        self.peak_overlap = 0.0
        self._events: list[dict] = []
        self._refs: dict = {}
        self._tracker.reset()
        self._peaks()
        # Where every body is after the referee setup, for "in its starting position".
        self.start_xpos = self.model_xpos().copy()
        self.start_xmat = self.data.xmat.copy()
        return self.drawn_values()

    def _set_setup(self, docks: dict | None, variant: str | None) -> None:
        """Change the match setup (docks and variant) for the next reset."""
        from robotbench.physics.field_env import from_loaded

        old = self.field.setup
        env = self.field.env
        if docks is not None:
            merged = dict(env.default_docks()) | {str(k): str(v) for k, v in docks.items()}
        else:
            merged = dict(old.docks)
        setup = dataclasses.replace(
            old, docks=merged, variant=old.variant if variant is None else variant
        )
        if setup == old:
            return
        new = from_loaded(self.field.loaded, setup)

        def shape(fe):
            return [(p.name, str(p.file), p.mount, tuple(p.joints)) for p in fe.models]

        same = shape(new) == shape(self.field)
        self.field = new
        self.watch(self._watch_on, self._watch_every)
        if not same:
            self._owners = [self._robot] + self._field_owners()
            self._compile(find_overlaps=True)
            return
        import mujoco

        for o, pl in zip(self._owners[1 : 1 + len(new.models)], new.models, strict=True):
            o.at = pl.at
        # The models moved, so check again which of them touch where they now stand.
        parts = [self._robot_part, *self._field_parts]
        probe = mujoco.MjModel.from_xml_string(self._build_xml(parts, exclude=[]))
        exclude = self._overlapping(probe)
        if exclude != self._exclude:
            self._exclude = exclude
            self._compile(find_overlaps=False)

    def drawn_values(self) -> dict:
        """The random values the last reset drew (SIM-30), as plain data, and ``sleep``,
        whether bodies at rest sleep in this world."""
        import copy

        return {**copy.deepcopy(self._drawn), "sleep": self.sleep}

    def settle_field(self, seconds: float, still: float = 1e-3) -> float:
        """Step the world with the motors off for at most ``seconds`` until every joint of
        the field's models, pieces and equipment moves slower than ``still`` (m/s or rad/s),
        and return the seconds it took. A match uses it for the change between launches,
        so a piece the robot pushed just before it got home comes to rest, as it does on
        a real table while the team changes attachments."""
        m = self.model
        prefixes = tuple(o.prefix for o in self._owners[1:])
        dofs = []
        for j in range(m.njnt):
            if prefixes and m.joint(j).name.startswith(prefixes):
                nv = {0: 6, 1: 3, 2: 1, 3: 1}[int(m.jnt_type[j])]
                dofs += range(int(m.jnt_dofadr[j]), int(m.jnt_dofadr[j]) + nv)
        dofs = np.asarray(dofs, int)
        t = 0.0
        while t < seconds - 1e-9:
            if not len(dofs) or np.abs(self.data.qvel[dofs]).max() < still:
                break
            step = min(0.1, seconds - t)
            self.step(step, {})
            t += step
        return t

    def place_robot(self, pose: tuple[float, float, float], attachments=None) -> None:
        """Lift the robot and set it down at pose (x mm, y mm, heading deg), standing on
        the mat and at rest. The field stays as it is (SIM-37).

        attachments: the robot with the attachments for the next run mounted on it, as a
            Mechanism, an Assembly or a TDL file. The MuJoCo model is built again with the
            new robot and the field parts already built, and every mission model and piece
            keeps its place, its joint angles and its speed. The random values the last
            reset drew stay, except the tire grips and gear backlash, which are drawn again
            for the new robot's tires and gears.
        """
        import mujoco

        if attachments is not None:
            self._swap_robot(_to_mechanism(attachments))
        d = self.data
        robot = self._owners[0]
        pos, quat = self._root_pose(robot, pose)
        q, v = self._root_q, self._root_v
        d.qpos[q : q + 3] = pos
        d.qpos[q + 3 : q + 7] = quat
        d.qvel[v : v + 6] = 0.0
        for _qa, da, _s in self._jadr.values():
            d.qvel[da] = 0.0
        mujoco.mj_forward(self.model, d)
        d.qpos[q + 2] -= self._lowest() - 0.0002
        mujoco.mj_forward(self.model, d)

    def _swap_robot(self, mech) -> None:
        """Build the world again with another robot, keeping the field's state."""
        import mujoco

        if mech is self.mech:
            return
        m, d = self.model, self.data
        prefixes = tuple(o.prefix for o in self._owners[1:])
        qsize = {0: (7, 6), 1: (4, 3), 2: (1, 1), 3: (1, 1)}
        joints = {}
        for j in range(m.njnt):
            name = m.joint(j).name
            if prefixes and name.startswith(prefixes):
                nq, nv = qsize[int(m.jnt_type[j])]
                qa, da = m.jnt_qposadr[j], m.jnt_dofadr[j]
                joints[name] = (d.qpos[qa : qa + nq].copy(), d.qvel[da : da + nv].copy())
        roots = {
            o.name: (m.body_pos[o.root].copy(), m.body_quat[o.root].copy())
            for o in self._owners[1:]
            if o.mount not in FREE_MOUNTS
        }
        holds = self._mech.save()
        start = {
            m.body(b).name: (self.start_xpos[b].copy(), self.start_xmat[b].copy())
            for b in range(m.nbody)
        }
        sim_time = float(d.time)
        self._set_robot_owner(mech)
        self._owners[0] = self._robot
        self._compile(find_overlaps=False)
        m = self.model
        fresh = self._draw(self.seed, self.changes)
        self._drawn = {
            **self._drawn,
            "tire_mu": fresh["tire_mu"],
            "backlash_mm": fresh["backlash_mm"],
        }
        self._apply(self._drawn)
        for o in self._owners[1:]:
            if o.name in roots:  # before the MjData, as in _new_data
                m.body_pos[o.root], m.body_quat[o.root] = roots[o.name]
        d = self.data = mujoco.MjData(m)
        d.time = sim_time
        for name, (qp, qv) in joints.items():
            j = m.joint(name).id
            qa, da = m.jnt_qposadr[j], m.jnt_dofadr[j]
            d.qpos[qa : qa + len(qp)] = qp
            d.qvel[da : da + len(qv)] = qv
        self._mech.load(holds)
        mujoco.mj_forward(m, d)
        self.start_xpos = self.model_xpos(d).copy()
        self.start_xmat = d.xmat.copy()
        for b in range(m.nbody):
            kept = start.get(m.body(b).name)
            if kept is not None and not m.body(b).name.startswith(("b", "world")):
                self.start_xpos[b], self.start_xmat[b] = kept

    def _lowest(self) -> float:
        """Lowest point (m) of the robot's collision geometry."""
        m, d = self.model, self.data
        low = math.inf
        for gid in self._tires:
            r, half = m.geom_size[gid][:2]
            az = d.geom_xmat[gid].reshape(3, 3)[2, 2]
            z = d.geom_xpos[gid][2] - r * math.sqrt(max(0.0, 1 - az * az)) - half * abs(az)
            low = min(low, z)
        for gid in self._balls:
            low = min(low, d.geom_xpos[gid][2] - m.geom_size[gid][0])
        robot = self._owners[0]
        for g, pts in robot.names["hull_points"].items():
            b = robot.bodies[g]
            z = pts @ d.xmat[b].reshape(3, 3)[2] + d.xpos[b][2]
            low = min(low, float(z.min()))
        return low

    # --- stepping -------------------------------------------------------------------------

    def step(self, dt: float, refs: dict[str, tuple[float, float]]) -> None:
        """Advance dt seconds, as ``MujocoWorld.step``. The motor references are kept for
        the snag check."""
        self._refs = refs
        super().step(dt, refs)

    def _after_tick(self) -> None:
        """Read the contacts once per hub tick, for the events of ``physics.fieldevents``.
        ``peak_overlap`` is the deepest overlap between the robot and the field at the end
        of any tick, so an overlap that comes and goes within one 10 ms tick isn't seen."""
        self._mech.tick()
        self._tracker.tick()
        if self._removed:
            self._removed_pins()
        self._ticks += 1
        if self._ticks % self._watch_every == 0:
            self._watch_tick()

    def _substep(self) -> None:
        import mujoco

        mech = self._mech
        if mech.detents:
            mech.before_step()
        mujoco.mj_step(self.model, self.data)
        if mech.holds:
            mech.after_step()
        self._tracker.substep()
        d = self.data
        if len(self._mesh_dofs):
            np.maximum(self._mesh_peak, np.abs(d.qacc[self._mesh_dofs]), out=self._mesh_peak)
        # The root's speed change over the last HUB_WINDOW substeps: a tooth impact lasts a
        # few ms, so one substep's change depends on where the impact falls between steps.
        k = self._hub_k % HUB_WINDOW
        v = d.qvel[self._root_v : self._root_v + 3]
        if self._hub_k >= HUB_WINDOW:
            dv = v - self._hub_v[k]
            a = math.sqrt(float(dv @ dv)) / (HUB_WINDOW * self.model.opt.timestep)
            if a > self._hub_peak:
                self._hub_peak = a
        self._hub_v[k] = v
        self._hub_k += 1

    def _peaks(self) -> None:
        """Clear the backlash jerk peaks that ``state()["jerk"]`` reports."""
        self._mesh_peak = np.zeros(len(self._mesh_dofs))
        self._hub_peak = 0.0
        self._hub_v = np.zeros((HUB_WINDOW, 3))
        self._hub_k = 0

    def awake_data(self):
        """The data with everything worked out as if no body slept, for reading the state.

        With sleep on, MuJoCo doesn't check two sleeping bodies, or a sleeping body and the
        mat, for contact. It also works out where a body welded to the world is only when
        an MjData is made, so a model moved by hand through ``model.body_pos`` keeps its
        old place in ``data.xpos``. This runs ``mj_forward`` without sleep on a copy of the
        data, so reading it doesn't change the run. Without sleep it is ``data`` itself.
        """
        import copy

        import mujoco

        m, d = self.model, self.data
        if not self.sleep:
            return d
        scratch = copy.copy(d)
        flags = m.opt.enableflags
        m.opt.enableflags = flags & ~int(mujoco.mjtEnableBit.mjENBL_SLEEP)
        try:
            mujoco.mj_forward(m, scratch)
        finally:
            m.opt.enableflags = flags
        return scratch

    def contact_geoms(self, data=None) -> np.ndarray:
        """(N, 2) geom ids of every contact now, sleeping bodies included, from
        ``awake_data`` or the data given."""
        d = self.awake_data() if data is None else data
        n = d.ncon
        return np.stack([d.contact.geom1[:n], d.contact.geom2[:n]], axis=1).astype(int)

    def ray(self, pos: np.ndarray, direction: np.ndarray) -> float | None:
        """Distance to the nearest geom along a ray, skipping the robot's own hulls."""
        import mujoco

        geomid = np.zeros(1, np.int32)
        groups = np.array([1, 1, 1, 0, 1, 1], np.uint8)
        dist = mujoco.mj_ray(
            self.model,
            self.data,
            pos,
            direction / np.linalg.norm(direction),
            groups,
            1,
            self._owners[0].root,
            geomid,
        )
        return None if dist < 0 else float(dist)

    # --- reading the state ----------------------------------------------------------------

    def _up_rotation(self) -> np.ndarray:
        """Rotation that turns the tilted gravity's "up" into +z."""
        g = self.model.opt.gravity
        u = -g / np.linalg.norm(g)
        axis = np.cross(u, [0, 0, 1.0])
        s, c = np.linalg.norm(axis), float(u[2])
        if s < 1e-12:
            return np.eye(3)
        k = axis / s
        kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        return np.eye(3) + s * kx + (1 - c) * kx @ kx

    def hub_rotation(self, iid: str) -> np.ndarray:
        """The hub's rotation from how it was built, in LDraw axes, measured against the
        tilted gravity the way the hub's own sensor measures it (SIM-17)."""
        g = self.mech.group_of[(iid, "main")]
        r_mj = self._up_rotation() @ self.data.xmat[self._owners[0].bodies[g]].reshape(3, 3)
        return TO_MJ.T @ r_mj @ TO_MJ

    def hub_angles(self) -> dict:
        """Yaw, pitch, roll and total tilt of the hub, degrees."""
        if self.hub_id is None:
            return {"yaw_deg": 0.0, "pitch_deg": 0.0, "roll_deg": 0.0, "tilt_deg": 0.0}
        r = self.hub_rotation(self.hub_id)
        yaw, pitch, roll = tilt_angles(r)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(r[1, 1])))))
        return {"yaw_deg": yaw, "pitch_deg": pitch, "roll_deg": roll, "tilt_deg": tilt}

    def _body_pose(self, b: int) -> dict:
        pos = self._origin(b) * 1000
        xm = self.data.xmat[b].reshape(3, 3)
        return {
            "pos_mm": [float(v) for v in pos],
            "heading_deg": math.degrees(math.atan2(xm[1, 0], xm[0, 0])),
            "quat": [float(v) for v in self.data.xquat[b]],
        }

    def model_xpos(self, d=None) -> np.ndarray:
        """``data.xpos`` with each loose body at its model's origin instead of at its
        center of mass, where its MuJoCo frame sits (``LooseBody.frame``). Points of a
        body in its model's frame, such as hull outlines and part matrices, go to the
        field through this and ``data.xmat``."""
        d = self.data if d is None else d
        ids = self._offset_ids
        if not len(ids):
            return d.xpos
        out = d.xpos.copy()
        out[ids] -= np.einsum("nij,nj->ni", d.xmat[ids].reshape(-1, 3, 3), self._offset_vecs)
        return out

    def _origin(self, b: int, d=None) -> np.ndarray:
        """``model_xpos`` of one body."""
        d = self.data if d is None else d
        off = self._offset.get(b)
        if off is None:
            return d.xpos[b]
        return d.xpos[b] - d.xmat[b].reshape(3, 3) @ off

    def pose_of(self, name: str = "robot") -> tuple[float, float, float]:
        """Where the robot, a model or a loose body is now, as (x mm, y mm, heading deg) in
        the same terms as ``place_robot`` and the environment's ``at``. A loose body split
        from a model (``loose_bodies``) gives the middle of its footprint as built, and the
        heading of its model's frame as it moved with the body."""
        lb = self._loose.get(name)
        if lb is not None:
            b, center = lb.body, lb.center
        else:
            o = next(o for o in self._owners if o.name == name)
            b, center = o.root, o.center
        xm = self.data.xmat[b].reshape(3, 3)
        c = (self._origin(b) + xm @ center) * 1000
        return float(c[0]), float(c[1]), math.degrees(math.atan2(xm[1, 0], xm[0, 0]))

    def robot_center(self) -> np.ndarray:
        """The point of the robot as built that a pose's (x, y) goes to: the middle of its
        footprint, with its lowest z, in meters and MuJoCo axes of the robot file."""
        return np.array(self._owners[0].center, float)

    def origin_pose(self, x: float, y: float, heading: float) -> tuple[float, float, float]:
        """The ``place_robot`` and ``reset`` pose that puts the robot file's origin at
        (x mm, y mm) on the mat, with the robot turned heading degrees counterclockwise
        from how it is built."""
        c = self._owners[0].center
        a = math.radians(heading)
        px = x + 1000 * (math.cos(a) * c[0] - math.sin(a) * c[1])
        py = y + 1000 * (math.sin(a) * c[0] + math.cos(a) * c[1])
        return (px, py, heading)

    def set_mat(self, mat: Mat | str | Path | None) -> None:
        """Change the floor image the color sensor reads: a ``Mat``, an image file the
        size of the environment's mat, or None for no image."""
        if mat is not None and not isinstance(mat, Mat):
            w, h = self.field.mat_size_mm
            mat = Mat.load(mat, (w, h))
            mat.origin_mm = (0.0, h)
        self.env.mat = mat

    def field_models(self) -> list[Owner]:
        """The mission models and pieces in the order they were built. Each one's ``name``,
        ``at``, ``asm``, ``mech`` and ``bodies`` (body group -> MuJoCo body id) are what
        the app needs to draw it. A model rebuilt by ``reset`` with new docks gives new
        records, so read this again after such a reset."""
        return list(self._owners[1:])

    def field_bodies(self) -> list[tuple[str, int, int]]:
        """(model name, body group, MuJoCo body id) for every body group of every mission
        model and piece, by model in ``field_models`` order and by group within a model.
        Folded groups share their host's body id."""
        return [(o.name, g, b) for o in self._owners[1:] for g, b in sorted(o.bodies.items())]

    def field_body_poses(self) -> np.ndarray:
        """(N, 4, 4) transforms, one per ``field_bodies`` entry, in LDraw axes and LDU: each
        takes the group's parts from where the model file puts them to where they are on
        the field now, so a part's pose is the transform times its ``inst.matrix``. It reads
        every body at once, so it is cheap enough to call for every frame."""
        ids = self._field_index
        d = self.data
        cur = np.zeros((len(ids), 4, 4))
        cur[:, :3, :3] = d.xmat[ids].reshape(-1, 3, 3)
        cur[:, :3, 3] = self.model_xpos(d)[ids]
        cur[:, 3, 3] = 1.0
        c, ci, _ = self._pose_frame()
        return ci @ cur @ c

    def _outline_xy(self, o: _Owner) -> np.ndarray:
        pts = []
        for g, h in o.outline.items():
            b = o.bodies[g]
            pts.append(h @ self.data.xmat[b].reshape(3, 3).T + self._origin(b))
        return np.vstack(pts)[:, :2] * 1000

    def state(self) -> dict:
        """What the scoring and the app read at a hub tick, as plain data.

        bodies: pose of the robot's root body and of every mission model body.
        joints: angle (deg) of each hinge or travel (mm) of each slide in the mission
            models, and the angle of each robot motor.
        hub: yaw, pitch, roll and tilt in degrees. tipped: tilt past 45 degrees.
        areas: for the robot and each model or piece, "inside", "partly" or "outside"
            for each area of the environment.
        contacts: each robot contact with the field going on now, with ``bodies`` (robot
            part, field body), ``model``, ``since_s`` and ``peak_force_n`` (SIM-31).
        stuck: the robot is stuck now (``physics.fieldevents``).
        owners: for each mission model, piece and loose body, its ``kind`` and how far its
            root moved (mm) and turned (degrees) from where the reset put it. A loose body
            split from a model has kind "piece", and ``gripped`` when it has a grip: whether
            the grip still holds it.
        home: the home section holding the robot and everything it touches, or None.
        jerk: the backlash jerk since the reset (SIM-49): ``hub_peak_mps2``, the largest
            acceleration of the robot's root body averaged over 5 ms, and ``meshes``,
            the largest angular acceleration (rad/s^2) of the driven gear of each robot
            gear mesh, by mesh index.
        events: the events not yet taken with ``events``.
        """
        d = self.data
        bodies = {"robot": self._body_pose(self._owners[0].root)}
        bodies["robot"]["at"] = list(self.pose_of("robot"))
        joints = {}
        for o in self._owners[1:]:
            for g, b in o.bodies.items():
                bodies[f"{o.name}/{o.mech.group_name(g)}"] = self._body_pose(b)
            for g, jn in o.names["joints"].items():
                j = self.model.joint(jn)
                q = float(d.qpos[self.model.jnt_qposadr[j.id]])
                if j.type == 3:  # hinge
                    joints[f"{o.name}/{o.mech.group_name(g)}"] = math.degrees(q)
                elif j.type == 2:  # slide
                    joints[f"{o.name}/{o.mech.group_name(g)}"] = q * 1000
        for mo in self._jadr:
            joints[f"robot/{mo}"] = self.motor_angle(mo)[0]
        hub = self.hub_angles()
        areas = {}
        for o in self._owners:
            xy = outline(self._outline_xy(o))
            areas[o.name] = {
                a: area_relation(xy, poly, True) for a, poly in self.field.areas.items()
            }
        return {
            "time": self.time,
            "bodies": bodies,
            "joints": joints,
            "hub": hub,
            "tipped": hub["tilt_deg"] > TIP_DEG,
            "stuck": self._tracker.stuck,
            "areas": areas,
            "contacts": [
                {
                    "bodies": list(e["bodies"]),
                    "model": e["model"],
                    "since_s": e["time_s"],
                    "peak_force_n": e["peak_force_n"],
                }
                for e in self._tracker.open.values()
            ],
            "owners": self._owner_moves(),
            "home": self.robot_home(),
            "jerk": {
                "hub_peak_mps2": float(self._hub_peak),
                "meshes": {k: float(v) for k, v in zip(self._mesh_k, self._mesh_peak, strict=True)},
            },
            "events": list(self._events),
            "peak_overlap_mm": self.peak_overlap * 1000,
        }

    def _owner_moves(self) -> dict:
        d = self.data
        out = {}
        items = [(o.name, o.root, o.kind) for o in self._owners[1:]]
        items += [(lb.name, lb.body, "piece") for lb in self._loose.values()]
        for name, b, kind in items:
            moved = float(np.linalg.norm(self._origin(b, d) - self.start_xpos[b])) * 1000
            r = self.start_xmat[b].reshape(3, 3).T @ d.xmat[b].reshape(3, 3)
            turned = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2))))
            out[name] = {"kind": kind, "moved_mm": moved, "turned_deg": turned}
        for h in self._mech.holds:
            if h.grip:
                out[h.name]["gripped"] = bool(h.active)
        return out

    def events(self, flush: bool = False) -> list[dict]:
        """Events since the last call, as plain dicts (``physics.fieldevents`` lists the
        kinds and keys). A contact is logged when it ends. ``flush`` logs the contacts still
        going on as if they ended now, for the end of a run."""
        if flush:
            self._tracker.flush()
        out, self._events = self._events, []
        return out

    def _state_adapter(self):
        from robotbench.physics.fieldstate import FieldStateAdapter

        if getattr(self, "_adapter", None) is None or self._adapter.robot is not self._owners[0]:
            self._adapter = FieldStateAdapter(self)
        return self._adapter

    def field_state(self):
        """The field now as a ``robotbench.environment.state.FieldState``, with the body and
        joint names of environment.yaml, for scoring (``physics.fieldstate``). It works out
        every body, area and contact, which takes 0.1 s or more on a full field;
        ``robot_boxes`` and ``robot_areas`` are the fast calls for the robot alone."""
        return self._state_adapter().state()

    def robot_boxes(self) -> list:
        """The robot's box, then the box of every mission model body, piece or piece of
        equipment touching it, as ``robotbench.environment.geometry.Box`` items in mat
        coordinates, for the home and launch rules (``rules.home_status``). It reads only
        the robot and its contacts, so it is cheap enough for every tick."""
        return self._state_adapter().robot_boxes()

    def robot_part_boxes(self) -> list:
        """Like ``robot_boxes``, but with one box per rigid part group of the robot instead of
        one box around it all, each named after its most telling part. Use it for a rule
        that reports which part is outside an area, such as the launch-area check."""
        return self._state_adapter().robot_part_boxes()

    def robot_areas(self, areas: list[str] | None = None) -> dict[str, str]:
        """For each area of the environment, or each one named: "completely", "partly" or
        "outside", for the robot together with everything it touches."""
        return self._state_adapter().robot_areas(areas)

    def robot_home(self) -> str | None:
        """The home section that holds the robot and everything it touches completely
        (SIM-33), or None."""
        homes = [h for h in self.field.env.homes() if h in self.field.areas]
        rel = self.robot_areas(homes)
        return next((h for h in homes if rel.get(h) == "completely"), None)

    # --- watched conditions and home ------------------------------------------------------

    def watch(self, on: bool = True, every_ticks: int = 25) -> None:
        """Check the environment's watched scoring conditions ("at any time" conditions,
        ``scoring.watched``) and the robot's home section every ``every_ticks`` hub ticks.
        A "condition" event (``key``, ``value``) is logged whenever a condition becomes true
        or false again, and a "home" event (``key`` the home section, ``value``) whenever
        the robot comes home or leaves (SIM-32, SIM-33). A condition check works out a whole
        FieldState, so ``every_ticks`` trades speed against missing a condition that holds
        for a shorter time. ``on=False`` stops both."""
        from robotbench.environment.scoring import Watcher, watched

        env = self.field.env
        self._watch_on = bool(on)
        self._watch_every = max(1, int(every_ticks))
        self._watcher = Watcher(env, self.field.setup) if on and watched(env) else None
        self._watch_home = bool(on and env.homes())

    def _watch_tick(self) -> None:
        if self._watch_home:
            home = self.robot_home()
            if home != self._home:
                t = float(self.time)
                if self._home is not None:
                    self._events.append(
                        {"kind": "home", "time_s": t, "key": self._home, "value": False}
                    )
                if home is not None:
                    self._events.append({"kind": "home", "time_s": t, "key": home, "value": True})
                self._home = home
        if self._watcher is not None:
            for e in self._watcher.observe(self.field_state()):
                self._events.append(
                    {"kind": "condition", "time_s": e.time_s, "key": e.key, "value": e.value}
                )

    # --- moving and removing field bodies -------------------------------------------------

    def _owner(self, name: str) -> Owner:
        o = next((o for o in self._owners[1:] if o.name == name), None)
        if o is not None:
            return o
        model = name.split(".", 1)[0]
        o = next((o for o in self._owners[1:] if o.name == model), None)
        if o is None:
            known = ", ".join(self.owner_names()[1:])
            raise KeyError(f"'{name}' isn't on the field. Use one of {known}.")
        names = {b.name for b in self._state_adapter().bodies if b.owner is o}
        if names - {name}:
            others = ", ".join(sorted(names - {name}))
            raise ValueError(
                f"'{name}' is part of the model '{o.name}', which moves as one piece with "
                f"{others}. To move it on its own, give it its own model entry in "
                "environment.yaml with mount: loose."
            )
        return o

    def _free_adr(self, o: Owner) -> tuple[int, int]:
        j = self.model.joint(f"{o.prefix}root").id
        return int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])

    def move_body(self, name: str, pose: tuple[float, float, float], start: bool = True) -> None:
        """Move a mission model, piece or piece of equipment to pose (x mm, y mm, heading
        deg) in the terms of its ``at``, at rest, as a referee setup does. ``name`` is a
        model id, a piece's name, a body name that is the whole of its model, or a loose
        body split from a model (``loose_bodies``). A model held by Dual Lock or a dock is
        held again where it now stands, and its loose bodies move with it. A loose body
        takes its pose in ``pose_of``'s terms and keeps its height on the model. With
        ``start``, the new pose is also its start pose, for "at its start position"
        checks."""
        import mujoco

        if name in self._loose:
            self._move_loose(self._loose[name], pose, start)
            return
        o = self._owner(name)
        m, d = self.model, self.data
        carried = self._carry(o)
        pos, quat = self._root_pose(o, pose)
        if o.mount in FREE_MOUNTS:
            q, _v = self._free_adr(o)
            d.qpos[q : q + 3] = pos + [0, 0, 0.0002 if o.mount == "loose" else 0.0]
            d.qpos[q + 3 : q + 7] = quat
            for j in self._owner_joints[o.name]:
                n = 6 if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
                d.qvel[m.jnt_dofadr[j] : m.jnt_dofadr[j] + n] = 0.0
        else:
            m.body_pos[o.root], m.body_quat[o.root] = pos, quat
        self._fresh_data()
        carried(pos, quat)
        hold = next((h for h in self._mech.holds if h.owner is o), None)
        if hold is not None and hold.active:
            self._mech.anchor(hold)
            mujoco.mj_forward(m, self.data)
        if start:
            for b in o.bodies.values():
                self.start_xpos[b] = self._origin(b)
                self.start_xmat[b] = self.data.xmat[b]

    def _carry(self, o: Owner):
        """A function that moves the loose bodies of model o that aren't removed along with
        its root, from where the root is now to a new root (pos, quat)."""
        import mujoco

        d = self.data
        loose = [
            lb for lb in self._loose.values() if lb.owner is o and lb.name not in self._removed
        ]
        if not loose:
            return lambda pos, quat: None
        r0 = d.xmat[o.root].reshape(3, 3).copy()
        p0 = d.xpos[o.root].copy()
        rel = []
        for lb in loose:
            q = d.qpos[lb.qadr : lb.qadr + 7]
            rb = np.zeros(9)
            mujoco.mju_quat2Mat(rb, q[3:])
            rel.append((r0.T @ (q[:3] - p0), r0.T @ rb.reshape(3, 3)))

        def move(pos, quat) -> None:
            r1 = np.zeros(9)
            mujoco.mju_quat2Mat(r1, np.asarray(quat, float))
            r1 = r1.reshape(3, 3)
            dd = self.data
            for lb, (p, r) in zip(loose, rel, strict=True):
                q = np.zeros(4)
                mujoco.mju_mat2Quat(q, (r1 @ r).ravel())
                dd.qpos[lb.qadr : lb.qadr + 3] = np.asarray(pos, float) + r1 @ p
                dd.qpos[lb.qadr + 3 : lb.qadr + 7] = q
                dd.qvel[lb.dadr : lb.dadr + 6] = 0.0
            mujoco.mj_forward(self.model, dd)

        return move

    def _move_loose(self, lb: LooseBody, pose, start: bool) -> None:
        import mujoco

        o = lb.owner
        # The height the body has on its model where the environment puts the model.
        z = (self._root_pose(o, o.at)[0] + lb.center)[2]
        r = _rot_z(pose[2])
        # qpos is where the body's frame goes, at its center of mass (``LooseBody.frame``).
        pos = np.array([pose[0] / 1000, pose[1] / 1000, z]) - r @ (lb.center - lb.frame)
        d = self.data
        d.qpos[lb.qadr : lb.qadr + 3] = pos
        d.qpos[lb.qadr + 3 : lb.qadr + 7] = _quat_z(pose[2])
        d.qvel[lb.dadr : lb.dadr + 6] = 0.0
        self._fresh_data()
        grip = next((h for h in self._mech.holds if h.name == lb.name), None)
        if grip is not None and grip.active:
            self._mech.anchor(grip)
        mujoco.mj_forward(self.model, self.data)
        if start:
            self.start_xpos[lb.body] = self._origin(lb.body)
            self.start_xmat[lb.body] = self.data.xmat[lb.body]

    def remove_body(self, name: str) -> None:
        """Take a mission model, piece, piece of equipment or loose body (``loose_bodies``)
        off the field, as the referee does with pieces after an interruption. It stops
        touching anything, a free one is parked 1 m under the table, and FieldStates leave
        it out. ``reset`` puts it back."""
        lb = self._loose.get(name)
        if lb is not None:
            m = self.model
            m.geom_contype[lb.geoms] = 0
            m.geom_conaffinity[lb.geoms] = 0
            grip = next((h for h in self._mech.holds if h.name == name), None)
            if grip is not None:
                self.data.eq_active[grip.eq] = 0
                grip.active = False
            for e in lb.pivot:
                self.data.eq_active[e] = 0
            park = self.data.qpos[lb.qadr : lb.qadr + 7].copy()
            park[2] = -1.0
            self._removed[name] = park
            self._fresh_data()
            return
        o = self._owner(name)
        m = self.model
        gids = [m.geom(g).id for _g, g in o.names["hull_geoms"]]
        m.geom_contype[gids] = 0
        m.geom_conaffinity[gids] = 0
        hold = next((h for h in self._mech.holds if h.owner is o), None)
        if hold is not None:
            self.data.eq_active[hold.eq] = 0
            hold.active = False
        park = np.zeros(7)
        if o.mount in FREE_MOUNTS:
            q, _v = self._free_adr(o)
            park = self.data.qpos[q : q + 7].copy()
            park[2] = -1.0
        self._removed[o.name] = park
        self._fresh_data()

    def removed_bodies(self) -> list[str]:
        """The models, pieces and loose bodies ``remove_body`` took off the field since the
        last reset."""
        return list(self._removed)

    def loose_bodies(self) -> list[str]:
        """The environment names of the loose bodies split from held models
        (``physics.yaml``'s ``loose_bodies``), such as "m02.seed-1". Each is a free body
        that ``move_body``, ``remove_body`` and ``pose_of`` take by name, and FieldStates
        report it with kind "piece"."""
        return list(self._loose)

    def _removed_pins(self) -> None:
        d = self.data
        for name, park in self._removed.items():
            lb = self._loose.get(name)
            if lb is not None:
                d.qpos[lb.qadr : lb.qadr + 7] = park
                d.qvel[lb.dadr : lb.dadr + 6] = 0.0
                continue
            o = self._owner(name)
            if o.mount in FREE_MOUNTS:
                q, v = self._free_adr(o)
                d.qpos[q : q + 7] = park
                d.qvel[v : v + 6] = 0.0

    def _fresh_data(self) -> None:
        """A new MjData with this one's state, so bodies welded to the world that were moved
        in the model, and sleeping bodies, are worked out again."""
        import mujoco

        m, old = self.model, self.data
        d = mujoco.MjData(m)
        d.time = old.time
        d.qpos[:], d.qvel[:], d.act[:] = old.qpos, old.qvel, old.act
        d.qfrc_applied[:], d.xfrc_applied[:] = old.qfrc_applied, old.xfrc_applied
        d.eq_active[:] = old.eq_active
        d.ctrl[:] = old.ctrl
        if m.nmocap:
            d.mocap_pos[:], d.mocap_quat[:] = old.mocap_pos, old.mocap_quat
        self.data = d
        self._removed_pins()
        mujoco.mj_forward(m, d)

    # --- field state between runs (SIM-37) ------------------------------------------------

    def export_state(self) -> dict:
        """The field as plain data, for ``import_state`` in this world or another one built
        from the same environment and match setup: every mission model's, piece's and
        equipment's joint positions and speeds, where the fixed ones stand, which holds
        still hold, which bodies were removed, and the start poses. The robot isn't in it."""
        m, d = self.model, self.data
        bodies = {}
        for o in self._owners[1:]:
            joints = {}
            for j in self._owner_joints[o.name]:
                name = m.joint(j).name[len(o.prefix) :]
                nq = {0: 7, 1: 4}.get(int(m.jnt_type[j]), 1)
                nv = {0: 6, 1: 3}.get(int(m.jnt_type[j]), 1)
                qa, da = m.jnt_qposadr[j], m.jnt_dofadr[j]
                joints[name] = {
                    "qpos": [float(v) for v in d.qpos[qa : qa + nq]],
                    "qvel": [float(v) for v in d.qvel[da : da + nv]],
                }
            bodies[o.name] = {
                "joints": joints,
                "root": [float(v) for v in np.r_[m.body_pos[o.root], m.body_quat[o.root]]],
                "start": {
                    str(g): [float(v) for v in np.r_[self.start_xpos[b], self.start_xmat[b]]]
                    for g, b in o.bodies.items()
                },
                "removed": o.name in self._removed,
            }
        return {
            "format": 1,
            "bodies": bodies,
            "holds": self._mech.export(),
            "removed_loose": [n for n in self._removed if n in self._loose],
        }

    def import_state(self, state: dict) -> None:
        """Put the field as ``export_state`` gave it, keeping the robot where it is. Models
        the state doesn't name stay as they are."""
        import mujoco

        if int(state.get("format", 1)) != 1:
            raise ValueError("This field state is from a newer version of the app.")
        m, d = self.model, self.data
        names = {o.name: o for o in self._owners[1:]}
        for name, b in state.get("bodies", {}).items():
            o = names.get(name)
            if o is None:
                continue
            if o.mount not in FREE_MOUNTS:
                root = np.asarray(b["root"], float)
                m.body_pos[o.root], m.body_quat[o.root] = root[:3], root[3:]
            for jname, jv in b.get("joints", {}).items():
                try:
                    j = m.joint(o.prefix + jname).id
                except KeyError:
                    continue
                qa, da = m.jnt_qposadr[j], m.jnt_dofadr[j]
                d.qpos[qa : qa + len(jv["qpos"])] = jv["qpos"]
                d.qvel[da : da + len(jv["qvel"])] = jv["qvel"]
        self._fresh_data()
        self._mech.restore(state.get("holds", {}))
        mujoco.mj_forward(m, self.data)
        for name, b in state.get("bodies", {}).items():
            o = names.get(name)
            if o is None:
                continue
            for g, v in b.get("start", {}).items():
                body = o.bodies.get(int(g))
                if body is not None:
                    self.start_xpos[body] = v[:3]
                    self.start_xmat[body] = v[3:]
            if b.get("removed") and o.name not in self._removed:
                self.remove_body(o.name)
        for name in state.get("removed_loose", []):
            if name in self._loose and name not in self._removed:
                self.remove_body(name)

    def field_events(self) -> list:
        """``events`` as ``robotbench.environment.state.FieldEvent`` items."""
        from robotbench.physics.fieldstate import field_events

        return field_events(self.events())

    def part_poses(self) -> dict[str, np.ndarray]:
        """World transform (LDU, LDraw axes) of every part instance, keyed "robot/<id>" or
        "<model>/<id>", for the browser view."""
        c = np.eye(4)
        c[:3, :3] = TO_MJ * LDU
        ci = np.linalg.inv(c)
        out = {}
        for o in self._owners:
            for iid, inst in o.asm.instances.items():
                if inst.matrix is None:
                    continue
                g = o.mech.group_of.get((iid, "main"))
                if g is None:
                    continue
                b = o.bodies[g]
                cur = np.eye(4)
                cur[:3, :3] = self.data.xmat[b].reshape(3, 3)
                cur[:3, 3] = self._origin(b)
                out[f"{o.name}/{iid}"] = ci @ cur @ c @ inst.matrix
        return out

    def owner_names(self) -> list[str]:
        """The robot, every mission model, piece and piece of equipment, then every loose
        body split from a model (``loose_bodies``)."""
        return [o.name for o in self._owners] + list(self._loose)
