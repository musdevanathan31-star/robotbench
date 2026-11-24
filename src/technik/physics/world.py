"""Dynamics with MuJoCo: MJCF export, motor models, sensors and floor mats.

The model is built from the mechanism's rigid bodies. A spanning tree of the joint graph
becomes the MuJoCo body tree, and every joint left over closes a loop through two
``connect`` equality constraints on its axis. Coordinates convert from LDraw (LDU, -Y up)
to MuJoCo (meters, +Z up) as (x, z, -y) * 0.0004.

Only wheels, tires, balls and the floor collide. Connected parts touch everywhere, and
contacts between them add nothing but cost. Masses come from each part's mesh hull at ABS
density with a fill factor, except electronics, which use their measured masses.

Motors are torque actuators. Each hub tick (10 ms) a PD controller tracks the position and
speed the hub's motion profile asks for, limited by a straight torque-speed line from the
LEGO fact sheets: stall torque at standstill, falling to zero at the no-load speed.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from technik.solve.mechanism import Mechanism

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


@dataclass
class Realism:
    """Effects that make a simulated robot behave like a real one, so designs can be
    tested for robustness. Zero values give an ideal machine.

    backlash_mm: circular backlash per gear mesh, along the pitch circle. No measured value
        exists for LEGO gears; 0.1 mm is a placeholder until someone measures it.
    tire_mu: sliding friction of tires on the mat. 0.85 is soft rubber on a dry hard floor.
    caster_mu: sliding friction of a caster ball.
    """

    backlash_mm: float = 0.1
    tire_mu: float = 0.85
    caster_mu: float = 0.1


IDEAL = Realism(backlash_mm=0.0, tire_mu=1.0, caster_mu=0.1)


def _mj(p: np.ndarray) -> np.ndarray:
    return (TO_MJ @ p) * LDU


@dataclass
class Body:
    group: int
    parent: int | None
    joint: object | None  # mechanism Joint linking to the parent
    children: list[int] = field(default_factory=list)


def _tree(mech: Mechanism) -> tuple[dict[int, Body], list]:
    root = mech.ground
    bodies = {root: Body(root, None, None)}
    loops = []
    adj: dict[int, list] = {}
    for j in mech.joints:
        a, b = mech.group_of[j.a], mech.group_of[j.b]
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
    for g in range(len(mech.bodies)):
        if g not in bodies:
            bodies[g] = Body(g, root, None)  # unconnected: weld to the root
            bodies[root].children.append(g)
    return bodies, loops


def _part_inertia(asm, iid: str, bname: str, cat):
    """Mass (kg), center (m, MuJoCo world) and inertia about the center (kg m^2)."""
    inst = asm.instances[iid]
    body = inst.part.body(bname)
    mesh = cat.meshes.get(body.ldraw)
    m = inst.matrix @ body.matrix
    pts = mesh.positions.astype(float) @ m[:3, :3].T + m[:3, 3]
    pm = np.array([_mj(p) for p in pts]) if len(pts) else np.zeros((1, 3))
    lo, hi = pm.min(0), pm.max(0)
    ext = np.maximum(hi - lo, 1e-4)
    if inst.part.name in MASS_KG:
        mass = MASS_KG[inst.part.name] * (0.85 if bname == "main" else 0.15)
    else:
        try:
            from scipy.spatial import ConvexHull

            vol = ConvexHull(pm).volume
        except Exception:
            vol = float(np.prod(ext))
        mass = max(vol * ABS_DENSITY * FILL, 1e-4)
    c = (lo + hi) / 2
    inertia = (
        mass
        / 12.0
        * np.diag([ext[1] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[1] ** 2])
    )
    return mass, c, inertia


def _group_inertia(asm, mech: Mechanism, g: int):
    total, mc, items = 0.0, np.zeros(3), []
    for iid, bname in mech.bodies[g]:
        mass, c, i = _part_inertia(asm, iid, bname, asm.catalog)
        items.append((mass, c, i))
        total += mass
        mc += mass * c
    com = mc / max(total, 1e-9)
    inert = np.zeros((3, 3))
    for mass, c, i in items:
        d = c - com
        inert += i + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total, com, inert


def _colliders(asm, mech: Mechanism, g: int, real: Realism | None = None) -> list[str]:
    """Collision geoms (MJCF) for wheels, tires and balls in body group g."""
    real = real or Realism()
    out = []
    for iid, bname in mech.bodies[g]:
        inst = asm.instances[iid]
        kind = inst.part.kind
        if kind not in ("wheel", "tire", "ball"):
            continue
        mesh = asm.catalog.meshes.get(inst.part.body(bname).ldraw)
        bb = mesh.bbox
        center = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
        ext = bb[1] - bb[0]
        c = _mj(center)
        if kind == "ball":
            r = float(ext.max()) / 2 * LDU
            out.append(
                f'<geom type="sphere" size="{r:.5f}" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" '
                f'friction="{real.caster_mu} 0.005 0.0001" contype="1" conaffinity="1"/>'
            )
            continue
        axis_local = np.zeros(3)
        axis_local[int(np.argmin(ext))] = 1.0
        axis = TO_MJ @ (inst.matrix[:3, :3] @ axis_local)
        r = float(np.sort(ext)[-1]) / 2 * LDU
        half = float(ext.min()) / 2 * LDU
        p0, p1 = c - axis * half, c + axis * half
        out.append(
            f'<geom type="cylinder" size="{r:.5f}" fromto="{p0[0]:.5f} {p0[1]:.5f} '
            f'{p0[2]:.5f} {p1[0]:.5f} {p1[1]:.5f} {p1[2]:.5f}" '
            f'friction="{real.tire_mu} 0.02 0.001" '
            f'condim="4" contype="1" conaffinity="1"/>'
        )
    return out


def to_mjcf(
    asm, mech: Mechanism, free: bool = False, floor: bool = True, real: Realism | None = None
) -> tuple[str, dict]:
    """MJCF text and a map with joint names per motor and per connection."""
    real = real or Realism()
    bodies, loops = _tree(mech)
    names: dict = {"motors": {}, "bodies": {}}
    lines = [
        '<mujoco model="technik">',
        f'  <option timestep="{TIMESTEP}" integrator="implicitfast"'
        ' cone="elliptic" impratio="10"/>',
        '  <default><geom contype="0" conaffinity="0" rgba="0.6 0.6 0.6 1"/>'
        '<joint damping="0.0005" armature="0.00002"/></default>',
        "  <worldbody>",
    ]
    if floor:
        lines.append(
            '    <geom name="floor" type="plane" size="5 5 0.1" contype="1" '
            'conaffinity="1" friction="1.0 0.02 0.001" rgba="0.9 0.9 0.9 1"/>'
        )

    def emit(g: int, depth: int):
        b = bodies[g]
        pad = "  " * depth
        mass, com, inert = _group_inertia(asm, mech, g)
        names["bodies"][g] = f"b{g}"
        lines.append(f'{pad}<body name="b{g}" pos="0 0 0">')
        if g == mech.ground and free:
            lines.append(f'{pad}  <freejoint name="root"/>')
        j = b.joint
        if j is not None:
            p, ax = _mj(j.point), TO_MJ @ j.axis
            jtype = {
                "revolute": "hinge",
                "motor": "hinge",
                "prismatic": "slide",
                "spherical": "ball",
            }.get(j.kind)
            if jtype:
                jn = f"j{g}"
                extra = ' damping="0.002"' if j.kind == "motor" else ""
                attrs = f'name="{jn}" type="{jtype}" pos="{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}"'
                if jtype != "ball":
                    attrs += f' axis="{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}"'
                lines.append(f"{pad}  <joint {attrs}{extra}/>")
                if j.kind == "motor":
                    # The joint turns the child (output) relative to the parent (housing);
                    # flip the sign when the tree runs from output to housing.
                    sign = 1.0 if mech.group_of[j.b] == g else -1.0
                    names["motors"][j.a[0]] = (jn, sign)
        fi = inert
        lines.append(
            f'{pad}  <inertial pos="{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}" '
            f'mass="{mass:.6f}" fullinertia="{fi[0, 0]:.3e} {fi[1, 1]:.3e} {fi[2, 2]:.3e} '
            f'{fi[0, 1]:.3e} {fi[0, 2]:.3e} {fi[1, 2]:.3e}"/>'
        )
        for geom in _colliders(asm, mech, g, real):
            lines.append(f"{pad}  {geom}")
        for c in b.children:
            emit(c, depth + 1)
        lines.append(f"{pad}</body>")

    emit(mech.ground, 2)
    lines.append("  </worldbody>")
    eqs = []
    for k, j in enumerate(loops):
        ga, gb = mech.group_of[j.a], mech.group_of[j.b]
        pts = [j.point] if j.kind == "spherical" else [j.point - j.axis * 10, j.point + j.axis * 10]
        if j.kind == "fixed":
            eqs.append(f'<weld body1="b{ga}" body2="b{gb}"/>')
            continue
        for p in pts:
            q = _mj(p)
            eqs.append(
                f'<connect body1="b{ga}" body2="b{gb}" anchor="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f}"/>'
            )
        del k
    # Gear meshes between two hinged bodies on the same parent: q_a * k_a = q_b * k_b, where
    # k is how fast each gear's pitch point moves along the tooth direction per radian.
    for gm in mech.meshes:
        ia, ib = asm.instances[gm.a], asm.instances[gm.b]
        ga = mech.group_of[(gm.a, ia.part.gear.body)]
        gb = mech.group_of[(gm.b, ib.part.gear.body)]
        ba, bb = bodies[ga], bodies[gb]
        ja, jb = ba.joint, bb.joint
        if ja is None or jb is None or ba.parent != bb.parent:
            continue
        if ja.kind not in ("revolute", "motor") or jb.kind not in ("revolute", "motor"):
            continue
        ka = float(np.cross(ja.axis, gm.contact - ja.point) @ gm.tangent)
        kb = float(np.cross(jb.axis, gm.contact - jb.point) @ gm.tangent)
        if abs(ka) < 1e-9:
            continue
        if real.backlash_mm > 0:
            # A tendon whose length is the difference in pitch-circle travel of the two
            # gears, limited to the backlash: the teeth turn freely across the gap and push
            # once it closes.
            half = real.backlash_mm / 0.4 / 2 * LDU
            names.setdefault("lash", []).append(
                f'<fixed name="lash{len(names.get("lash", []))}" limited="true" '
                f'range="{-half:.7f} {half:.7f}" solreflimit="0.002 1">'
                f'<joint joint="j{ga}" coef="{ka * LDU:.8f}"/>'
                f'<joint joint="j{gb}" coef="{-kb * LDU:.8f}"/></fixed>'
            )
        else:
            eqs.append(f'<joint joint1="j{ga}" joint2="j{gb}" polycoef="0 {kb / ka:.8f} 0 0 0"/>')
    if eqs:
        lines.append("  <equality>")
        lines += ["    " + e for e in eqs]
        lines.append("  </equality>")
    if names.get("lash"):
        lines.append("  <tendon>")
        lines += ["    " + t for t in names["lash"]]
        lines.append("  </tendon>")
    acts = []
    for motor, (jn, _sign) in names["motors"].items():
        stall = MOTOR.get(asm.instances[motor].part.name, (0.2, 1000.0))[0]
        acts.append(
            f'<motor name="m_{motor}" joint="{jn}" gear="1" ctrllimited="true" '
            f'ctrlrange="{-stall} {stall}"/>'
        )
    if acts:
        lines.append("  <actuator>")
        lines += ["    " + a for a in acts]
        lines.append("  </actuator>")
    lines.append("</mujoco>")
    return "\n".join(lines) + "\n", names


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
            if d is None or d < 0.05 or d > 2.0:
                return -1
            return int(round(d * 1000))
        if sensor.kind == "force":
            return 0 if what == "force" else False
        return 0


class MujocoWorld:
    """The mechanism in MuJoCo, advanced by the hub tick with motor references."""

    dynamic = True

    def __init__(
        self,
        mech: Mechanism,
        free: bool = True,
        environment: Environment | None = None,
        realism: Realism | None = None,
    ):
        import mujoco

        self.mech = mech
        self.asm = mech.asm
        self.realism = realism or Realism()
        self.xml, self.names = to_mjcf(self.asm, mech, free=free, real=self.realism)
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

    def _poses_mj(self) -> np.ndarray:
        out = np.zeros((self.n, 4, 4))
        for g in range(self.n):
            b = self.model.body(f"b{g}").id
            out[g, :3, :3] = self.data.xmat[b].reshape(3, 3)
            out[g, :3, 3] = self.data.xpos[b]
            out[g, 3, 3] = 1.0
        return out

    @property
    def poses(self) -> np.ndarray:
        """Body poses relative to the placed model, in LDraw coordinates (LDU)."""
        c = np.eye(4)
        c[:3, :3] = TO_MJ * LDU
        ci = np.linalg.inv(c)
        cur = self._poses_mj()
        return np.array([ci @ cur[g] @ np.linalg.inv(self._x0[g]) @ c for g in range(self.n)])

    def motor_angle(self, motor: str) -> tuple[float, float]:
        """SPIKE angle (deg, clockwise positive) and speed (deg/s) of a motor output."""
        qa, da, sign = self._jadr[motor]
        q = float(self.data.qpos[qa]) * sign
        dq = float(self.data.qvel[da]) * sign
        return -math.degrees(q), -math.degrees(dq)

    def step(self, dt: float, refs: dict[str, tuple[float, float]]) -> None:
        """Advance dt seconds. refs: motor id -> (SPIKE angle reference, speed reference)."""
        import mujoco

        n = max(1, int(round(dt / self.model.opt.timestep)))
        for _ in range(n):
            for motor, (ang_ref, vel_ref) in refs.items():
                if motor not in self._act:
                    continue
                ang, vel = self.motor_angle(motor)
                stall, top = MOTOR.get(self.asm.instances[motor].part.name, (0.2, 1000.0))
                tau = KP * (ang_ref - ang) + KD * (vel_ref - vel)  # SPIKE sign
                limit = stall * max(0.0, 1.0 - abs(vel) / top) if tau * vel > 0 else stall
                tau = max(-limit, min(limit, tau))
                _, _, sign = self._jadr[motor]
                self.data.ctrl[self._act[motor]] = -tau * sign
            mujoco.mj_step(self.model, self.data)
        self.time += dt

    def body_pose(self, iid: str, body: str = "main") -> np.ndarray:
        inst = self.asm.instances[iid]
        g = self.mech.group_of[(iid, body)]
        return self.poses[g] @ inst.matrix @ inst.part.body(body).matrix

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
