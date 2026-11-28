"""The drive path preview: where the robot will drive with the current program, drawn on the
mat while the student places the robot and before Run.

The preview runs the program on a ``VirtualHub`` like a live run, but the world is
``DriveWorld``: a flat robot on the mat that moves only by its two drive wheels. Each tick
it reads how far each drive motor turned, turns that into how far each wheel rolled
(wheel radius times angle), and moves the point between the wheels the way a two-wheel
robot moves (forward by the average, turned by the difference over the track width).
Mission models, walls, tire slip and every other contact are left out, so an 8 s program
previews in a few tens of milliseconds. Arm motors run and take their time, but don't move
the robot. The color sensor reads the mat image under its spot, so line-following programs
follow the line.

Why not an existing world: ``solve.kinematics.KinematicWorld`` moves the mechanism's parts
but not the robot over the floor, and one tick of a large model can take seconds. A
MuJoCo floor-only world takes seconds to build for each robot with attachments and runs at
a few times real time, which misses the 200 ms target for an 8 s program.

The wheel geometry comes from the robot's assembly: the drive motors and wheels of
``testing.world.drive_motors``, each wheel's radius from its largest wheel or tire part
(the rule ``physics.world`` uses for the tire cylinders), and the motor joint's axis. A
SPIKE angle is clockwise positive, and the output turns by minus that angle about the
motor joint's axis (``physics.world.MujocoWorld.motor_angle``), so rolling without slip
moves the wheel's middle by ``-angle * r * (axis x up)``.

Positions are mat millimeters (x east, y north, from the mat's south-west corner on the
FLL field), and a pose moves the robot's model frame like ``live.Start``.

A braking stop ("stop moving" and every motor stop with BRAKE) follows the same physics as
a run with physics on. There the hub shorts the motor's leads, its back EMF pushes against
the turning with a torque of stall torque times speed over no-load speed
(``physics.world.MujocoWorld.step``), and the robot slows by that torque on its mass and
turning inertia plus the caster balls sliding and the tires' turning friction. Without it
the hub would slow the motor along its deceleration ramp (1000 deg/s^2 by default), which
let the preview robot turn 3.5 degrees past a gyro stop at 10 % speed and 30 degrees past
it at 30 %, where physics turns 1.4 and 7 degrees past. So ``DriveWorld`` is a small
dynamic world for the two drive motors: each tick the hub hands it each motor's reference,
and a braking motor's reference is replaced by ``Brake``, two equations of motion for the
robot's forward speed and turning rate. The robot's mass and inertia come from the parts
the way ``physics.world`` weighs them, and the frictions from ``physics.world.Realism``'s
defaults.
"""

from __future__ import annotations

import math
import re
import threading
import time
from dataclasses import dataclass

import numpy as np

from robotbench.studio import live

PREVIEW_SECONDS = 30.0  # a program that never ends previews this much
WALL_LIMIT_S = 3.0  # wall time a preview may take before it's cut short
NO_TICK_S = 1.0  # a Python loop with no wait stops the preview after this long
KEEP_MM = 3.0  # path points closer than this to the last one kept are dropped
KEEP_DEG = 2.0


@dataclass
class DriveGeometry:
    """What the preview needs to know about the robot, in its model frame (mat axes, mm)."""

    left: str  # drive motor part ids, left first (SPIKE movement pair order)
    right: str
    k_left: float  # mm the wheel's middle moves forward per SPIKE degree of its motor
    k_right: float
    lateral_left: float  # mm left of the wheels' middle, along the robot's left
    lateral_right: float
    point: tuple[float, float]  # the point between the wheels
    forward: float  # degrees: the way the robot faces in its model frame
    radius_mm: float
    track_mm: float
    hull: np.ndarray  # (n, 2) outline of the whole robot from above
    edges: np.ndarray  # (2, 2) the robot's leftmost and rightmost points
    sensors: dict  # color sensor part id -> (face point (3,) m, look direction (3,)), MuJoCo
    floor_z: float  # the robot's lowest point, MuJoCo meters
    brake: Brake | None = None  # how the robot slows with its drive motors braking

    @property
    def track(self) -> float:
        return self.lateral_left - self.lateral_right


BRAKE_SUBSTEPS = 10  # steps of the braking equations per 10 ms hub tick


@dataclass
class Brake:
    """The robot's motion while its drive motors brake with shorted leads, in SI units in the
    robot's frame (x forward, y left, from the point between the wheels).

    ``damping`` is the torque per wheel speed of one shorted motor (N m s/rad): its stall
    torque over its no-load speed, plus the motor joint's own damping in physics. ``mass``
    and ``inertia`` (about the vertical through the point between the wheels) include the
    motors' armature as seen at the wheel rim. Each caster is (x, y, normal force), and
    ``tire_torque`` is the tires' turning friction (N m) for both tires together."""

    mass: float
    inertia: float
    damping: float
    radius: float
    casters: list
    caster_mu: float
    tire_torque: float

    def step(self, u: float, w: float, lat: tuple[float, float], h: float) -> tuple[float, float]:
        """Forward speed u (m/s) and turning rate w (rad/s, counterclockwise) after h seconds
        with both drive wheels braking. ``lat`` is each wheel's distance left of the middle
        (m). Friction stops a motion; it never turns it around."""
        r2 = self.radius * self.radius
        fx = tz = 0.0
        fric_x = fric_t = 0.0
        for y in lat:
            f = -self.damping * (u - w * y) / r2
            fx += f
            tz -= y * f
        for x, y, n in self.casters:
            vx, vy = u - w * y, w * x
            sp = math.hypot(vx, vy)
            if sp > 1e-9:
                gx, gy = -self.caster_mu * n * vx / sp, -self.caster_mu * n * vy / sp
                fric_x += gx
                fric_t += x * gy - y * gx
        if abs(w) > 1e-9:
            fric_t -= math.copysign(self.tire_torque, w)
        u2 = u + (fx + fric_x) / self.mass * h
        w2 = w + (tz + fric_t) / self.inertia * h
        # Friction alone can't reverse a motion: past zero it holds at zero.
        if u * u2 < 0.0 and abs(fric_x) > 0.0:
            u2 = 0.0
        if w * w2 < 0.0 and abs(fric_t) > 0.0:
            w2 = 0.0
        return u2, w2


def brake_model(
    robot, catalog, point, fwd, left_of, radius_mm, motors, half_width
) -> Brake | None:
    """``Brake`` for a robot: its mass and inertia as ``physics.world`` weighs the parts, its
    caster balls' load from where its weight sits, and its drive motors' braking torque.
    ``half_width`` is half a drive tire's width (m)."""
    from robotbench.physics.world import (
        MOTOR,
        Realism,
        _group_inertia,
        _mj,
    )

    asm, mech = robot.asm, robot.mech
    try:
        mass, com, inert = _group_inertia(asm, mech, list(range(len(mech.bodies))))
    except Exception:  # a robot the mass model can't weigh keeps the hub's ramp
        return None
    if mass <= 0:
        return None
    real = Realism()
    r = radius_mm / 1000.0
    p = np.array(point, float) / 1000.0
    d = com[:2] - p
    inertia = float(inert[2, 2]) + mass * float(d @ d)
    com_x = float(d @ fwd)
    damping = 0.0
    for mid in motors:
        stall, top = MOTOR.get(asm.instances[mid].part.name, (0.2, 1000.0))
        damping += stall / math.radians(top) + 0.002  # 0.002: the motor joint's damping
    damping /= max(1, len(motors))
    armature = 0.00002  # kg m^2, physics.world's default joint armature
    balls = []
    for inst in asm.placed():
        if inst.hidden or inst.part.kind != "ball":
            continue
        bb = np.array(catalog.meshes.get(inst.part.bodies[0].ldraw).bbox, float)
        c = _mj(inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3])[:2] - p
        balls.append((float(c @ fwd), float(c @ left_of)))
    g = 9.81 * mass
    casters = []
    if balls:
        xs = [x for x, _ in balls]
        mean_x = sum(xs) / len(xs)
        # The weight sits between the wheels' axle line and the casters, so the casters carry
        # the share the lever arms give them.
        share = max(0.0, min(1.0, com_x / mean_x)) if abs(mean_x) > 1e-6 else 0.0
        casters = [(x, y, g * share / len(balls)) for x, y in balls]
        tire_load = g * (1.0 - share)
    else:
        tire_load = g
    return Brake(
        mass=mass + 2 * armature / (r * r),
        inertia=inertia,
        damping=damping,
        radius=r,
        casters=casters,
        caster_mu=real.caster_mu,
        # Turning in place, a tire turns about its contact patch: the torsion friction
        # physics gives it, and its two edges, half_width either side of the middle, slide
        # forward and back against the tire's grip.
        tire_torque=(real.tire_torsion + real.tire_mu * half_width) * tire_load,
    )


def geometry(robot: live.Robot, catalog) -> DriveGeometry | None:
    """The drive geometry of a loaded robot, or None without two wheel motors."""
    from robotbench.physics.world import LDU, TO_MJ, WHEEL_KINDS, _mj
    from robotbench.studio import field as fieldmod
    from robotbench.studio import placement
    from robotbench.testing.world import drive_motors

    asm, mech = robot.asm, robot.mech
    motors = drive_motors(asm, mech)[:2]
    if len(motors) < 2:
        return None
    ref = fieldmod.reference(asm, mech)
    a = math.radians(ref.forward)
    fwd = np.array([math.cos(a), math.sin(a)])
    left_of = np.array([-fwd[1], fwd[0]])
    point = np.array(ref.point, float)
    ks, lats, radii, halves = [], [], [], []
    for mid in motors:
        joint = next(
            (j for j in mech.joints if j.kind == "motor" and j.a[0] == mid), None
        )
        g = mech.group_of.get((mid, "output"))
        if joint is None or g is None:
            return None
        axis = TO_MJ @ np.asarray(joint.axis, float)
        axis = axis / (np.linalg.norm(axis) or 1.0)
        r, center, half = 0.0, None, 0.0
        for inst in asm.placed():
            if inst.hidden or inst.part.kind not in WHEEL_KINDS or inst.part.kind == "ball":
                continue
            if mech.group_of.get((inst.id, "main")) != g:
                continue
            bb = np.array(catalog.meshes.get(inst.part.bodies[0].ldraw).bbox, float)
            ext = bb[1] - bb[0]
            r = max(r, float(np.sort(ext)[-1]) / 2 * LDU * 1000.0)
            half = max(half, float(ext.min()) / 2 * LDU)
            if center is None or inst.part.kind == "wheel":
                c = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
                center = _mj(c) * 1000.0
        if r <= 0 or center is None:
            return None
        roll = -math.radians(1.0) * r * np.cross(axis, [0.0, 0.0, 1.0])[:2]
        ks.append(float(roll @ fwd))
        lats.append(float((center[:2] - point) @ left_of))
        radii.append(r)
        halves.append(half)
    brake = brake_model(
        robot, catalog, point, fwd, left_of, float(np.mean(radii)), motors, float(np.mean(halves))
    )
    if brake is not None:
        # The motors' armature turns with the wheels: at a wheel lat from the middle it adds
        # armature * (lat / r)^2 to the turning inertia.
        r = float(np.mean(radii)) / 1000.0
        brake.inertia += sum(0.00002 * (abs(v) / 1000.0 / r) ** 2 for v in lats)
    shape = placement.RobotShape(robot, catalog)
    pts = np.concatenate(shape.polys) if shape.polys else np.zeros((1, 2))
    hull = placement._hull(pts)
    side = hull @ left_of
    ahead = hull @ fwd
    li = int(np.lexsort((-ahead, -side))[0])
    ri = int(np.lexsort((-ahead, side))[0])
    sensors = {}
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    for iid in ports.values():
        inst = asm.instances.get(str(iid))
        if inst is None or inst.part.kind != "sensor" or inst.matrix is None:
            continue
        bb = catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
        face = np.array([(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, bb[0][2]])
        m = inst.matrix @ inst.part.body("main").matrix
        sensors[inst.id] = (_mj(m[:3, :3] @ face + m[:3, 3]), TO_MJ @ (m[:3, :3] @ [0, 0, -1.0]))
    return DriveGeometry(
        motors[0],
        motors[1],
        ks[0],
        ks[1],
        lats[0],
        lats[1],
        (float(point[0]), float(point[1])),
        float(ref.forward),
        float(np.mean(radii)),
        abs(lats[0] - lats[1]),
        hull,
        hull[[li, ri]],
        sensors,
        float(robot.floor_y),
        brake,
    )


class DriveWorld:
    """The hub's world for a preview: the robot's pose on the mat, moved by its drive
    wheels. ``a`` (radians), ``tx`` and ``ty`` (mm) move the model frame like a
    ``live.Start``.

    With a ``Brake`` it's a dynamic world for the two drive motors (``_act``): the hub hands
    it each motor's reference every tick and reads the motors' angles back, so a braking
    motor slows the way the robot's physics says (see the module notes)."""

    def __init__(self, geo: DriveGeometry, start: live.Start):
        self.geo = geo
        self.a = math.radians(start.heading)
        self.tx, self.ty = float(start.x), float(start.y)
        self.a0 = self.a
        self.n = 0  # no rigid bodies; the hub's frame recording is off
        self.dynamic = geo.brake is not None
        self._act = {geo.left: 0, geo.right: 1} if self.dynamic else {}
        self.angle = {geo.left: 0.0, geo.right: 0.0}  # SPIKE degrees
        self.speed = {geo.left: 0.0, geo.right: 0.0}  # SPIKE deg/s
        self._braking = (None, None)  # (u, w) while both drive motors brake

    def motor_angle(self, motor: str) -> tuple[float, float]:
        """A drive motor's SPIKE angle (deg) and speed (deg/s), for the hub's encoder."""
        return self.angle[motor], self.speed[motor]

    def mid(self) -> tuple[float, float]:
        """The point between the wheels on the mat."""
        px, py = self.geo.point
        c, s = math.cos(self.a), math.sin(self.a)
        return self.tx + c * px - s * py, self.ty + s * px + c * py

    def heading(self) -> float:
        """The way the robot faces on the mat, degrees."""
        return math.degrees(self.a) + self.geo.forward

    def step(self, dt: float, inputs: dict) -> None:
        g = self.geo
        if not self.dynamic:
            # The hub sends minus each motor's encoder change per second.
            self._move(
                -inputs.get(g.left, 0.0) * dt * g.k_left,
                -inputs.get(g.right, 0.0) * dt * g.k_right,
            )
            return
        # Dynamic: inputs are each motor's (angle, speed) reference, with a third True while
        # the motor brakes with shorted leads.
        before = dict(self.angle)
        refs = {m: inputs.get(m) for m in (g.left, g.right)}
        braking = [bool(r is not None and len(r) > 2 and r[2]) for r in refs.values()]
        if all(braking):
            self._brake_both(dt)
        else:
            self._braking = (None, None)
            for (m, ref), b in zip(refs.items(), braking, strict=True):
                if ref is None:
                    continue
                if b:
                    self._brake_one(m, dt)
                else:
                    self.angle[m], self.speed[m] = float(ref[0]), float(ref[1])
        self._move(
            (self.angle[g.left] - before[g.left]) * g.k_left,
            (self.angle[g.right] - before[g.right]) * g.k_right,
        )

    def _wheel_speeds(self) -> tuple[float, float]:
        """Each drive wheel's forward speed (m/s) from its motor's speed."""
        g = self.geo
        return self.speed[g.left] * g.k_left / 1000.0, self.speed[g.right] * g.k_right / 1000.0

    def _brake_both(self, dt: float) -> None:
        g, b = self.geo, self.geo.brake
        ll, lr = g.lateral_left / 1000.0, g.lateral_right / 1000.0
        u, w = self._braking
        if u is None:
            vl, vr = self._wheel_speeds()
            w = (vr - vl) / ((ll - lr) or 1.0)
            u = vl + w * ll
        h = dt / BRAKE_SUBSTEPS
        for _ in range(BRAKE_SUBSTEPS):
            u0, w0 = u, w
            u, w = b.step(u, w, (ll, lr), h)
            for m, lat in ((g.left, ll), (g.right, lr)):
                k = g.k_left if m == g.left else g.k_right
                # Trapezoid rule over the substep for the angle.
                v0, v1 = u0 - w0 * lat, u - w * lat
                self.angle[m] += (v0 + v1) / 2 * h * 1000.0 / k
                self.speed[m] = v1 * 1000.0 / k
        self._braking = (u, w)

    def _brake_one(self, m: str, dt: float) -> None:
        """One drive motor braking while the other follows its reference: its wheel slows
        under its own damping, carrying half the robot."""
        g, b = self.geo, self.geo.brake
        k = g.k_left if m == g.left else g.k_right
        v = self.speed[m] * k / 1000.0
        h = dt / BRAKE_SUBSTEPS
        for _ in range(BRAKE_SUBSTEPS):
            v1 = v * math.exp(-b.damping / (b.radius * b.radius) / (b.mass / 2) * h)
            self.angle[m] += (v + v1) / 2 * h * 1000.0 / k
            v = v1
        self.speed[m] = v * 1000.0 / k

    def _move(self, s_left: float, s_right: float) -> None:
        """Move the robot by each wheel's roll (mm) this tick."""
        g = self.geo
        if s_left == 0.0 and s_right == 0.0:
            return
        track = g.track or 1.0
        turn = (s_right - s_left) / track
        # The point between the wheels moves along the heading halfway through the turn.
        ds = (s_left * g.lateral_right - s_right * g.lateral_left) / (g.lateral_right - g.lateral_left or 1.0)
        mx, my = self.mid()
        h = self.a + math.radians(g.forward) + turn / 2
        mx += ds * math.cos(h)
        my += ds * math.sin(h)
        self.a += turn
        px, py = g.point
        c, s = math.cos(self.a), math.sin(self.a)
        self.tx = mx - (c * px - s * py)
        self.ty = my - (s * px + c * py)

    def placed(self, pts: np.ndarray) -> np.ndarray:
        """Model-frame points (n, 2) on the mat now."""
        c, s = math.cos(self.a), math.sin(self.a)
        return pts @ np.array([[c, s], [-s, c]]) + [self.tx, self.ty]

    def hub_rotation(self, iid: str) -> np.ndarray:
        """The hub's turn from how it was built, LDraw axes, for the yaw the hub reads."""
        from robotbench.physics.world import TO_MJ

        c, s = math.cos(self.a), math.sin(self.a)
        rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return TO_MJ.T @ rz @ TO_MJ

    def sensor_ray(self, iid: str) -> tuple[np.ndarray, np.ndarray]:
        """A sensor's face (m) and look direction on the mat, for ``Environment.read``."""
        p, d = self.geo.sensors.get(iid, (np.zeros(3), np.array([0.0, 0.0, -1.0])))
        c, s = math.cos(self.a), math.sin(self.a)
        r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        q = r @ p
        q[0] += self.tx / 1000.0
        q[1] += self.ty / 1000.0
        q[2] -= self.geo.floor_z
        return q, r @ d

    def ray(self, pos, direction):
        return None  # the preview has no models, so the distance sensor sees nothing


class _PreviewWorld:
    """What ``LiveRun`` asks of its ``RunWorld``."""

    def __init__(self, geo: DriveGeometry, start: live.Start, mat):
        from robotbench.physics.world import Environment

        self.hub_world = DriveWorld(geo, start)
        self.environment = Environment(mat)
        self.environment.world = self.hub_world
        self.field = None
        self.dynamic = False


class PreviewRun(live.LiveRun):
    """A ``LiveRun`` on a ``DriveWorld`` that keeps one path point per tick instead of
    frames, and never waits for a browser."""

    geo: DriveGeometry | None = None
    mat: object = None
    track: list | None = None

    def make_world(self):
        return _PreviewWorld(self.geo, self.start, self.mat)

    def _frame(self, force: bool = False, final: bool = False) -> None:
        w = self.world.hub_world if self.world is not None else None
        if w is None or self.hub is None:
            return
        x, y = w.mid()
        self.track.append((self.hub.time, x, y, w.a))
        self._next_frame = self.hub.time + live.TICK / 2

    def _watchdog(self) -> None:
        t0 = time.perf_counter()
        while self.state != "done":
            time.sleep(0.05)
            thread = self.thread
            if thread is None or not thread.is_alive() or self.state != "running":
                continue
            now = time.perf_counter()
            if now - t0 > WALL_LIMIT_S:
                self.ctl.update(stop=True)
                live._raise_in(thread, live.RunStopped)
                return
            if not self._in_tick and now - self._last_tick_wall > NO_TICK_S:
                live._raise_in(thread, live.NoWaitLoop)
                return

    def _app_line(self, text: str) -> None:
        pass

    def _out_line(self, text: str, kind: str) -> None:
        if kind == "error":
            self.error = text

    def _print(self, *args, **kw) -> None:
        pass


def path(
    robot: live.Robot,
    geo: DriveGeometry,
    program: live.Program,
    start: live.Start,
    mat=None,
    seconds: float = PREVIEW_SECONDS,
) -> dict:
    """Run ``program`` from ``start`` on a ``DriveWorld`` and return the path message:
    the point between the wheels (``points``, mat mm), the robot's leftmost and rightmost
    points (``left``, ``right``), the robot's outline at the end (``end``), the time each
    point is at (``t``), how the program ended and how long the preview took (``ms``)."""
    if live.RUN_LOCK.locked():
        return {"busy": True}
    t0 = time.perf_counter()
    settings = live.Settings(physics=False, seconds=min(PREVIEW_SECONDS, float(seconds)), speed=0.0)
    run = PreviewRun(robot, program, settings, start)
    run.geo, run.mat, run.track = geo, mat, []
    run.error = ""
    run.begin()
    run.thread.join(WALL_LIMIT_S + 2.0)
    res = run.result or live.Result(reason="stopped")
    ms = (time.perf_counter() - t0) * 1000.0
    track = run.track or [(0.0, *DriveWorld(geo, start).mid(), math.radians(start.heading))]
    keep = [track[0]]
    for p in track[1:]:
        last = keep[-1]
        if math.hypot(p[1] - last[1], p[2] - last[2]) >= KEEP_MM or abs(
            math.degrees(p[3] - last[3])
        ) >= KEEP_DEG:
            keep.append(p)
    if keep[-1] is not track[-1]:
        keep.append(track[-1])
    w = DriveWorld(geo, start)
    left, right = [], []
    for _t, _x, _y, a in keep:
        w.a = a
        # Put the model frame where the point between the wheels is at this sample.
        px, py = geo.point
        c, s = math.cos(a), math.sin(a)
        w.tx, w.ty = _x - (c * px - s * py), _y - (s * px + c * py)
        e = w.placed(geo.edges)
        left.append([round(float(e[0, 0]), 1), round(float(e[0, 1]), 1)])
        right.append([round(float(e[1, 0]), 1), round(float(e[1, 1]), 1)])
    end = w.placed(geo.hull)
    heading = (math.degrees(keep[-1][3]) + geo.forward) % 360.0
    reason = res.reason or "finished"
    if run.error and reason not in ("no-wait",):
        reason = "error"
    return {
        "points": [[round(x, 1), round(y, 1)] for _t, x, y, _a in keep],
        "t": [round(t, 2) for t, *_ in keep],
        "headings": [round((math.degrees(a) + geo.forward) % 360.0, 2) for *_, a in keep],
        "left": left,
        "right": right,
        "end": [[round(float(x), 1), round(float(y), 1)] for x, y in end],
        "end_heading": round(heading, 1),
        "seconds": round(keep[-1][0], 2),
        "reason": reason,
        "ms": round(ms, 1),
    }


_GEO_LOCK = threading.Lock()
_GEO: dict = {}


def cached_geometry(robot: live.Robot, catalog) -> DriveGeometry | None:
    """``geometry`` kept per robot (its ``key``), for the last few robots."""
    key = (id(robot), robot.key)
    with _GEO_LOCK:
        if key in _GEO:
            return _GEO[key]
    geo = geometry(robot, catalog)
    with _GEO_LOCK:
        while len(_GEO) >= 4:
            _GEO.pop(next(iter(_GEO)))
        _GEO[key] = geo
    return geo


# --- What went wrong ---------------------------------------------------------------------------
# After a run that missed its missions or ended badly, the score box names the one or two
# causes the trace can show, in sentences that name the block that was running. The trace
# gives the robot's pose (each frame's first matrix and the point between the wheels), the
# motor angles with where the program sent each motor (``ref`` and ``goal`` in a frame's
# ports), the running blocks or Python line, and the field events. The wheel model above
# gives how far a wheel's turn should move it, and the drive path preview gives where the
# robot should have ended.

SLIP_MIN_DEG = 40.0  # a wheel slipped when its turn moved the robot this much less
SLIP_SHARE = 0.10  # ... and at least this share of its whole turn
ARM_MIN_DEG = 4.0  # an arm motor this far from its goal stopped short
END_MIN_MM = 50.0  # the robot ended this far from the preview's end
WALL_TURN_DEG = 15.0  # a wall turned the robot this far from the preview's heading

# The order causes are shown in: the first one or two found are the most useful.
CAUSE_ORDER = ("tip", "stuck", "end", "slip", "arm")


def _matrix(g16) -> np.ndarray:
    """A frame's column-major glTF matrix as a 4x4."""
    return np.asarray(g16, float).reshape(4, 4).T


def _to_gltf(x_mm: float, y_mm: float) -> np.ndarray:
    return np.array([x_mm / 1000.0, 0.0, -y_mm / 1000.0, 1.0])


def mat_point(g16, point: tuple[float, float]) -> tuple[float, float]:
    """Where a point of the robot as placed (mat mm in its model frame) is in a frame."""
    p = _matrix(g16) @ _to_gltf(*point)
    return float(p[0] * 1000.0), float(-p[2] * 1000.0)


def mat_heading(g16, forward_deg: float) -> float:
    """The way the robot faces in a frame, degrees on the mat (0 east, 90 north)."""
    a = math.radians(forward_deg)
    d = _matrix(g16)[:3, :3] @ np.array([math.cos(a), 0.0, -math.sin(a)])
    return math.degrees(math.atan2(-d[2], d[0]))


def end_point(frames: list[dict], point: tuple[float, float]) -> tuple[float, float] | None:
    """The point between the wheels in the run's last frame, mat mm."""
    if not frames or not frames[-1].get("g"):
        return None
    return mat_point(frames[-1]["g"][0], point)


def _short(label: str) -> str:
    """"M03" for "M03 Flip the Rock", and the label itself otherwise."""
    m = re.match(r"(M\d+)\b", label or "")
    return m.group(1) if m else (label or "a mission model")


def running_at(frames: list[dict], t: float, block_texts: dict[str, str]) -> str:
    """The block or Python line running at ``t``, as words for a sentence: "the block 'move
    forward for 42 cm'" or "line 12 of the program". Empty when none is known."""
    i = 0
    for k, f in enumerate(frames):
        if f["t"] <= t + 1e-6:
            i = k
        else:
            break
    for f in reversed(frames[: i + 1]):
        for bid in f.get("blocks") or []:
            text = block_texts.get(bid)
            if text and not text.startswith("when "):
                return f"the block '{text}'"
        if f.get("line"):
            return f"line {f['line']} of the program"
    return ""


def _during(what: str) -> str:
    return f", during {what}" if what else ""


def _wheel_slip(frames, geo, ports: tuple[str, str]) -> list[dict]:
    """For each drive wheel, how far its motor turned and how far the wheel really rolled,
    both in motor degrees, and the time the gap first passed 20 degrees."""
    a = math.radians(geo.forward)
    fwd = np.array([math.cos(a), math.sin(a)])
    left_of = np.array([-fwd[1], fwd[0]])
    point = np.array(geo.point, float)
    out = []
    for side, port, k, lat in (
        ("left", ports[0], geo.k_left, geo.lateral_left),
        ("right", ports[1], geo.k_right, geo.lateral_right),
    ):
        if not port or abs(k) < 1e-9:
            continue
        wheel = point + lat * left_of
        turned = rolled = 0.0
        t_gap = None
        prev = None
        for f in frames:
            d = (f.get("ports") or {}).get(port)
            if not f.get("g") or not d or d.get("angle") is None:
                continue
            m = _matrix(f["g"][0])
            pos = m @ _to_gltf(*wheel)
            direction = m[:3, :3] @ np.array([fwd[0], 0.0, -fwd[1]])
            if prev is not None:
                p_pos, p_dir, p_angle = prev
                step = float((pos[:3] - p_pos[:3]) @ (p_dir + direction) / 2.0) * 1000.0
                turned += abs(float(d["angle"]) - p_angle)
                rolled += abs(step / k)
                if t_gap is None and turned - rolled > 20.0:
                    t_gap = f["t"]
            prev = (pos, direction, float(d["angle"]))
        out.append({"side": side, "turned": turned, "rolled": rolled, "t": t_gap})
    return out


def _arm_short(frames, drive: set[str], labels: dict[str, str]) -> list[dict]:
    """Arm motors that ended a "run for degrees" or "go to position" command away from its
    goal: the gap in degrees, short or past, and when the program's motion reached it."""
    out = []
    ports = sorted(
        {p for f in frames for p, d in (f.get("ports") or {}).items() if d.get("kind") == "motor"}
    )
    for p in ports:
        if p in drive:
            continue
        segs: list[list[dict]] = []
        last_goal = None
        for f in frames:
            d = (f.get("ports") or {}).get(p) or {}
            g = d.get("goal")
            if g is None:
                last_goal = None
                continue
            if g != last_goal:
                segs.append([])
                last_goal = g
            segs[-1].append({"t": f["t"], "angle": d.get("angle"), "ref": d.get("ref"), "goal": g})
        for seg in segs:
            first, last = seg[0], seg[-1]
            if last["angle"] is None:
                continue
            reached = next(
                (s for s in seg if s["ref"] is not None and abs(s["ref"] - s["goal"]) < 0.5), None
            )
            if reached is None:
                continue  # the program gave the motor its next command first
            gap = last["goal"] - last["angle"]
            way = last["goal"] - (first["angle"] if first["angle"] is not None else last["angle"])
            if abs(gap) < ARM_MIN_DEG:
                continue
            short = abs(way) < 1e-6 or (gap > 0) == (way > 0)
            out.append(
                {"port": p, "gap": abs(gap), "short": short, "t": reached["t"],
                 "label": labels.get(p) or f"motor {p}"}
            )
    return out


def _who(label: str) -> str:
    """"The back arm" for "back arm motor", and "Motor C" for "motor C"."""
    words = label.strip()
    if "arm" in words:
        words = re.sub(r"\s*motor$", "", words, flags=re.I)
    if not words:
        return "The arm"
    if words.lower().startswith("motor"):
        return words[:1].upper() + words[1:]
    return "The " + words


def went_wrong(
    frames: list[dict],
    events: list[dict],
    geo: DriveGeometry | None = None,
    drive_ports: tuple[str, str] | None = None,
    labels: dict[str, str] | None = None,
    block_texts: dict[str, str] | None = None,
    preview_end: tuple[float, float] | None = None,
    limit: int = 2,
) -> list[dict]:
    """The most useful one or two causes the trace shows, each ``{kind, t, text, short}``:
    the sentence for the score box, the time the timeline jumps to, and the few words for
    the folded score box ("stuck on M03 at 1.5 s").

    ``events`` are ``LiveRun.event_log`` items, ``drive_ports`` the left and right wheel
    motors' ports, ``labels`` each port's name ("back arm motor"), ``block_texts`` each
    block id's words, and ``preview_end`` where the drive path preview ended (mat mm)."""
    texts = block_texts or {}
    labels = labels or {}
    found: dict[str, dict] = {}
    if not frames:
        return []
    tip = next((e for e in events if e.get("kind") == "tip"), None)
    if tip is not None:
        t = float(tip["t"])
        found["tip"] = {
            "t": t,
            "text": f"The robot tipped over at {t:.1f} s{_during(running_at(frames, t, texts))}.",
            "short": f"tipped over at {t:.1f} s",
        }
    stuck = next((e for e in events if e.get("kind") == "stuck"), None)
    if stuck is not None:
        t = float(stuck["t"])
        on = stuck.get("label") or ""
        where = f" on {on}" if on else ""
        found["stuck"] = {
            "t": t,
            "text": f"The robot got stuck{where} at {t:.1f} s{_during(running_at(frames, t, texts))}.",
            "short": f"stuck{' on ' + _short(on) if on else ''} at {t:.1f} s",
        }
    slips = []
    if geo is not None and drive_ports:
        slips = [
            s
            for s in _wheel_slip(frames, geo, drive_ports)
            if s["turned"] - s["rolled"] >= max(SLIP_MIN_DEG, SLIP_SHARE * s["turned"])
        ]
    if slips:
        s = max(slips, key=lambda x: x["turned"] - x["rolled"])
        t = float(s["t"] if s["t"] is not None else frames[-1]["t"])
        both = len(slips) == 2

        def r10(v: float) -> int:
            return int(round(v / 10.0) * 10)

        head = "Both wheels slipped" if both else f"The {s['side']} wheel slipped"
        who = f"The {s['side']} wheel" if both else "It"
        found["slip"] = {
            "t": t,
            "text": (
                f"{head}{_during(running_at(frames, t, texts))}. {who} turned "
                f"{r10(s['turned'])}° but the robot moved as if it turned {r10(s['rolled'])}°."
            ),
            "short": f"{'both wheels' if both else 'the ' + s['side'] + ' wheel'} slipped at {t:.1f} s",
        }
    if geo is not None and preview_end is not None:
        end = end_point(frames, geo.point)
        if end is not None:
            off = math.hypot(end[0] - preview_end[0], end[1] - preview_end[1])
            if off >= END_MIN_MM:
                # A wall counts only when it turned the robot well away from the path: the
                # robot or an attachment sliding along a wall is planned (the M01 push bar).
                hit = next(
                    (
                        e
                        for e in events
                        if e.get("kind") == "contact"
                        and e.get("label")
                        and not e.get("wall")
                        and not str(e["label"]).endswith("wall")
                        and float(e["t"]) >= 0.05
                    ),
                    None,
                )
                walls = [
                    e for e in events
                    if e.get("kind") == "slide" or (e.get("kind") == "contact" and e.get("wall"))
                ]
                turned = 0.0
                if len(preview_end) > 2 and preview_end[2] is not None and frames[-1].get("g"):
                    h = mat_heading(frames[-1]["g"][0], geo.forward)
                    turned = abs((h - float(preview_end[2]) + 180.0) % 360.0 - 180.0)
                cm = int(round(off / 10.0))
                if hit is not None:
                    why = f", because it bumped {_short(hit['label'])}"
                    t = float(hit["t"])
                elif walls and turned >= WALL_TURN_DEG:
                    why = f", because {walls[0]['label']} turned it {int(round(turned))}°"
                    t = float(walls[0]["t"])
                elif slips:
                    why = ", because a wheel slipped"
                    t = found["slip"]["t"]
                else:
                    why = ""
                    t = float(frames[-1]["t"])
                found["end"] = {
                    "t": t,
                    "text": f"The robot ended {cm} cm from where the drive path said it would{why}.",
                    "short": f"ended {cm} cm from the drive path",
                }
    arms = _arm_short(frames, set(drive_ports or ()), labels)
    if arms:
        a = max(arms, key=lambda x: x["gap"])
        gap = int(round(a["gap"]))
        how = "short of" if a["short"] else "past"
        who = _who(a["label"])
        found["arm"] = {
            "t": float(a["t"]),
            "text": (
                f"{who} stopped {gap}° {how} where the program sent it"
                f"{_during(running_at(frames, a['t'], texts))}."
            ),
            "short": f"{who[:1].lower() + who[1:] if who.startswith('The ') else who} stopped {gap}° {how.split()[0]}",
        }
    out = []
    for kind in CAUSE_ORDER:
        if kind in found:
            out.append({"kind": kind, **found[kind], "t": round(found[kind]["t"], 2)})
    return out[:limit]
