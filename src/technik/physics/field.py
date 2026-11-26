"""A robot on an FLL field in MuJoCo: the mat, the border walls, mission models and pieces.

``FieldWorld`` builds one MuJoCo model from a robot and an environment folder, which it reads
with ``technik.environment.load.load`` through ``physics.field_env``. The world frame is the
mat frame, in meters: the origin is the mat's bottom-left corner, x runs along the long
side, y away from the bottom wall, z up, and the mat surface is the floor at z = 0.

A mission model's ``at`` puts the origin of its TDL file at (x, y), with its lowest point on
the mat (``physics.field_env`` has the details). ``pose_of`` reports models in the same
terms. The robot's start pose puts the middle of the robot's footprint at (x, y) instead,
because a robot file's origin can be anywhere on the robot.

``field_state`` gives the ``technik.environment.state.FieldState`` that scoring reads, with
the body and joint names of ``environment.yaml``. ``physics.fieldstate`` builds it.

Every rigid body gets one convex hull for collisions (SIM-4), simplified to at most
``MAX_HULL_VERTS`` vertices. A hull that lies inside another body's hull, such as a pin in
a beam, is left out. The robot keeps its tire cylinders and caster spheres. Four
contact classes decide what touches what:

| Class | Touches |
|---|---|
| floor | robot hulls, tires and casters, field hulls |
| robot hulls | floor, field hulls and walls |
| tires and casters | floor, and field hulls and walls through explicit pairs |
| field hulls and walls | floor, robot hulls, other field hulls |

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
the parts a mission moves. Every other joint in it is held rigid, as friction pins and
axles hold a real model together. The imported BIOGLOW models have hundreds of hinges
on pins whose connections the import couldn't check. With every hinge free, the M02 model
gave MuJoCo infinite joint speeds 2 ms into the first step.

A ``dual-lock`` model's root body is welded to the world, so it doesn't move. A
``loose`` model or piece is a free body. SIM-8 will replace the weld for Dual Lock with a
free joint held by a weld equality that turns off above a force limit, in
``FieldWorld._mount_xml``.

Random changes are drawn at every reset from the reset's seed, and every value is drawn
in the same order whether its change is on or off, so turning one change on doesn't
change the values drawn for the others.

Speed. Each mechanism is built with ``BuildOptions.fold_idle``: idle pins and axles go
into a neighbor's body, and the held-rigid parts of a mission model go into its root body,
so the BIOGLOW field has 35 MuJoCo bodies instead of about 1,600. Bodies at rest sleep
(MuJoCo's sleep), and the robot never does. MuJoCo doesn't check two sleeping bodies, or a
sleeping body and the mat, for contact, so ``data.contact`` leaves those contacts out.
``awake_data`` and ``contact_geoms`` give all of them, and ``field_state`` reads them.
Contacts between the robot and the field are read once per hub tick for ``peak_overlap``.
``reset`` makes a new ``MjData``, so a replay with the same seed matches after a rebuild.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from technik.physics.field_env import FieldEnvironment, load_field_environment
from technik.physics.world import (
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
    mechanism_xml,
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


def _pair_material(tire: bool, wall: bool) -> str:
    """The FRICTION key for a tire (or caster) touching a wall or a field part."""
    if wall:
        return "rubber-wood" if tire else "plastic-wood"
    return "rubber-plastic" if tire else "plastic-plastic"


TIP_DEG = 45.0  # a hub tilted further than this has tipped over (SIM-34, SIM-47)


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


_Owner = Owner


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
    from technik.solve.mechanism import Mechanism, analyze

    if isinstance(robot, Mechanism):
        return robot
    if isinstance(robot, (str, Path)):
        from technik.tdl.assemble import load

        robot = load(robot)
    return analyze(robot)


def moving_only(mech, parts: list[str]):
    """The mechanism with only the joints of the rigid groups that hold these parts. Every
    other joint is held rigid, so its bodies weld to the model's base or to the moving
    group they hang from."""
    groups = {mech.group_of[(p, "main")] for p in parts if (p, "main") in mech.group_of}
    keep = [j for j in mech.joints if mech.group_of[j.a] in groups or mech.group_of[j.b] in groups]
    return dataclasses.replace(mech, joints=keep)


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


def area_relation(points: np.ndarray, area: np.ndarray) -> str:
    """ "inside", "partly" or "outside": where the outline of (N, 2) points lies against an
    area polygon, both in the same units."""
    from scipy.spatial import ConvexHull

    try:
        outline = points[ConvexHull(points).vertices]
    except Exception:
        outline = points
    inside = _in_polygon(outline, area)
    crossing = _edges_cross(outline, area)
    if inside.all() and not crossing:
        return "inside"
    if inside.any() or crossing or _in_polygon(area, outline).any():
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
        self._set_robot_owner(_to_mechanism(robot))
        self._owners = [self._robot] + self._field_owners()
        self._compile(find_overlaps=True)
        self.reset(seed)

    # --- building -------------------------------------------------------------------------

    def _set_robot_owner(self, mech) -> None:
        self.mech = mech
        self.asm = mech.asm
        self.n = len(mech.bodies)
        self._x0 = np.tile(np.eye(4), (self.n, 1, 1))
        robot = Owner("robot", self.asm, mech, {}, "")
        robot.center = _footprint(self.asm, mech)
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
        )
        part = mechanism_xml(self.asm, mech, real, opts)
        robot.names = part.names
        self._robot, self._robot_part = robot, part

    def _field_owners(self) -> list[Owner]:
        """One owner per placement, each with its MJCF part. Model files and parts are
        kept, so a new match setup or a new robot doesn't read or build them again."""
        from technik.solve.mechanism import analyze
        from technik.tdl.assemble import load

        owners, parts = [], []
        for k, pl in enumerate(self.field.models):
            key = (k, pl.name, str(pl.file), pl.mount, tuple(pl.joints))
            if key not in self._model_parts:
                if pl.file not in self._loaded:
                    asm = load(pl.file)
                    self._loaded[pl.file] = (asm, analyze(asm))
                asm, mech = self._loaded[pl.file]
                mech = moving_only(mech, pl.joints)
                o = Owner(pl.name, asm, mech, {}, f"m{k}_", pl.mount, pl.at)
                o.center = np.array([0.0, 0.0, _footprint(asm, mech)[2]])  # TDL origin
                part = mechanism_xml(asm, mech, self.base, self._mount_xml(o))
                o.names = part.names
                self._model_parts[key] = (o, part)
            o, part = self._model_parts[key]
            o.at = pl.at
            owners.append(o)
            parts.append(part)
        self._field_parts = parts
        return owners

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

    def _root_pose(self, o: Owner, at: tuple[float, float, float]):
        """Root body position and quaternion that put the owner's ``center`` at ``at``."""
        r = _rot_z(at[2])
        pos = np.array([at[0] / 1000, at[1] / 1000, 0.0]) - r @ o.center
        return pos, _quat_z(at[2])

    def _mount_xml(self, o: Owner) -> BuildOptions:
        pos, quat = self._root_pose(o, o.at)
        # dual-lock: the root has no joint, so it is welded to the world. SIM-8 changes this
        # to a free joint plus a weld equality that lets go above a force limit.
        return BuildOptions(
            prefix=o.prefix,
            free=o.mount == "loose",
            root_pos=_fmt(pos),
            root_quat=_fmt(quat),
            hulls=True,
            primitives=False,
            skip_contained=True,
            switchable_lash=True,
            actuators=False,
            named=True,
            hull=FIELD,
            hull_friction=self.base.friction["plastic-plastic"],
            fold_idle=self.fold_idle,
        )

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
            if o.mount != "loose":
                root = model.body(f"{o.prefix}b{o.mech.ground}").id
                model.body_pos[root], model.body_quat[root] = poses[o.name]
        data = mujoco.MjData(model)
        for o in self._owners[1:]:
            if o.mount == "loose":
                pos, quat = poses[o.name]
                adr = model.jnt_qposadr[model.joint(f"{o.prefix}root").id]
                data.qpos[adr : adr + 3] = pos + [0, 0, 0.0002]
                data.qpos[adr + 3 : adr + 7] = quat
        return data

    def _build_xml(self, parts: list, exclude: list[tuple[str, str]]) -> str:
        sleep = '<flag sleep="enable"/>' if self.sleep else ""
        lines = [
            '<mujoco model="technik-field">',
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
        for tag, items in (
            ("equality", [e for p in parts for e in p.equalities]),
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
            gname for o in self._owners[1:] for gname in o.names["hulls"].values()
        ]
        robot = self._owners[0].names
        pairs = []
        for gname in list(robot["tires"]) + robot["balls"]:
            for other in field_geoms:
                mu = real.friction[_pair_material(gname in robot["tires"], other in self.WALLS)]
                pairs.append(
                    f'<pair geom1="{gname}" geom2="{other}" condim="3" '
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
        """Body pairs of mission models and pieces whose hulls touch as built, within one
        model or between two, so models placed close together don't start pushed apart."""
        import mujoco

        data = self._new_data(model)
        model.geom_margin[:] = 0.0005
        mujoco.mj_forward(model, data)
        out = set()
        for c in data.contact[: data.ncon] if data.ncon else []:
            b1 = model.body(model.geom_bodyid[c.geom1]).name
            b2 = model.body(model.geom_bodyid[c.geom2]).name
            p1, p2 = b1.split("_")[0], b2.split("_")[0]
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
        root = m.joint("root")
        self._root_q = m.jnt_qposadr[root.id]
        self._root_v = m.jnt_dofadr[root.id]
        self._tires = {m.geom(g).id: iid for g, iid in names["tires"].items()}
        self._tire_size0 = {gid: m.geom_size[gid].copy() for gid in self._tires}
        self._balls = [m.geom(g).id for g in names["balls"]]
        self._robot_hulls = [m.geom(g).id for g in names["hulls"].values()]
        field_ids = [m.geom(w).id for w in self.WALLS]
        for o in self._owners[1:]:
            field_ids += [m.geom(g).id for g in o.names["hulls"].values()]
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
        self.time = 0.0
        self.peak_overlap = 0.0
        self._events: list[dict] = []
        # Where every body is after the referee setup, for "in its starting position".
        self.start_xpos = self.data.xpos.copy()
        self.start_xmat = self.data.xmat.copy()
        return self.drawn_values()

    def _set_setup(self, docks: dict | None, variant: str | None) -> None:
        """Change the match setup (docks and variant) for the next reset."""
        from technik.physics.field_env import from_loaded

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
        if not same:
            self._owners = [self._robot] + self._field_owners()
            self._compile(find_overlaps=True)
            return
        import mujoco

        for o, pl in zip(self._owners[1:], new.models, strict=True):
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
            if o.mount != "loose"
        }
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
        mujoco.mj_forward(m, d)
        self.start_xpos = d.xpos.copy()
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

    def _after_tick(self) -> None:
        """Read the contacts once per hub tick. ``peak_overlap`` is the deepest overlap
        between the robot and the field at the end of any tick, so an overlap that comes
        and goes within one 10 ms tick isn't seen."""
        n = self.data.ncon
        if n:
            c = self.data.contact
            g1, g2 = c.geom1[:n], c.geom2[:n]
            rob, fld = self._is_robot, self._is_field
            hit = (rob[g1] & fld[g2]) | (fld[g1] & rob[g2])
            if hit.any():
                self.peak_overlap = max(self.peak_overlap, float(-c.dist[:n][hit].min()))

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
        pos = self.data.xpos[b] * 1000
        xm = self.data.xmat[b].reshape(3, 3)
        return {
            "pos_mm": [float(v) for v in pos],
            "heading_deg": math.degrees(math.atan2(xm[1, 0], xm[0, 0])),
            "quat": [float(v) for v in self.data.xquat[b]],
        }

    def pose_of(self, name: str = "robot") -> tuple[float, float, float]:
        """Where the robot or a model is now, as (x mm, y mm, heading deg) in the same
        terms as ``place_robot`` and the environment's ``at``."""
        o = next(o for o in self._owners if o.name == name)
        xm = self.data.xmat[o.root].reshape(3, 3)
        c = (self.data.xpos[o.root] + xm @ o.center) * 1000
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
        cur[:, :3, 3] = d.xpos[ids]
        cur[:, 3, 3] = 1.0
        c, ci, _ = self._pose_frame()
        return ci @ cur @ c

    def _outline_xy(self, o: _Owner) -> np.ndarray:
        pts = []
        for g, h in o.outline.items():
            b = o.bodies[g]
            pts.append(h @ self.data.xmat[b].reshape(3, 3).T + self.data.xpos[b])
        return np.vstack(pts)[:, :2] * 1000

    def state(self) -> dict:
        """What the scoring and the app read at a hub tick, as plain data.

        bodies: pose of the robot's root body and of every mission model body.
        joints: angle (deg) of each hinge or travel (mm) of each slide in the mission
            models, and the angle of each robot motor.
        hub: yaw, pitch, roll and tilt in degrees. tipped: tilt past 45 degrees.
        areas: for the robot and each model or piece, "inside", "partly" or "outside"
            for each area of the environment.
        contacts, events: empty until the contact report of SIM-31 and SIM-47.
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
            xy = self._outline_xy(o)
            areas[o.name] = {a: area_relation(xy, poly) for a, poly in self.field.areas.items()}
        return {
            "time": self.time,
            "bodies": bodies,
            "joints": joints,
            "hub": hub,
            "tipped": hub["tilt_deg"] > TIP_DEG,
            "areas": areas,
            "contacts": [],
            "events": list(self._events),
            "peak_overlap_mm": self.peak_overlap * 1000,
        }

    def events(self) -> list[dict]:
        """Events since the last call. Contact, stuck and tip events (SIM-47) go here."""
        out, self._events = self._events, []
        return out

    def field_state(self):
        """The field now as a ``technik.environment.state.FieldState``, with the body and
        joint names of environment.yaml, for scoring (``physics.fieldstate``)."""
        from technik.physics.fieldstate import FieldStateAdapter

        if getattr(self, "_adapter", None) is None:
            self._adapter = FieldStateAdapter(self)
        return self._adapter.state()

    def field_events(self) -> list:
        """``events`` as ``technik.environment.state.FieldEvent`` items."""
        from technik.physics.fieldstate import field_events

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
                cur[:3, 3] = self.data.xpos[b]
                out[f"{o.name}/{iid}"] = ci @ cur @ c @ inst.matrix
        return out

    def owner_names(self) -> list[str]:
        return [o.name for o in self._owners]
