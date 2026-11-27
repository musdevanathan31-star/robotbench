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
"""

from __future__ import annotations

import math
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

    @property
    def track(self) -> float:
        return self.lateral_left - self.lateral_right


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
    ks, lats, radii = [], [], []
    for mid in motors:
        joint = next(
            (j for j in mech.joints if j.kind == "motor" and j.a[0] == mid), None
        )
        g = mech.group_of.get((mid, "output"))
        if joint is None or g is None:
            return None
        axis = TO_MJ @ np.asarray(joint.axis, float)
        axis = axis / (np.linalg.norm(axis) or 1.0)
        r, center = 0.0, None
        for inst in asm.placed():
            if inst.hidden or inst.part.kind not in WHEEL_KINDS or inst.part.kind == "ball":
                continue
            if mech.group_of.get((inst.id, "main")) != g:
                continue
            bb = np.array(catalog.meshes.get(inst.part.bodies[0].ldraw).bbox, float)
            ext = bb[1] - bb[0]
            r = max(r, float(np.sort(ext)[-1]) / 2 * LDU * 1000.0)
            if center is None or inst.part.kind == "wheel":
                c = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
                center = _mj(c) * 1000.0
        if r <= 0 or center is None:
            return None
        roll = -math.radians(1.0) * r * np.cross(axis, [0.0, 0.0, 1.0])[:2]
        ks.append(float(roll @ fwd))
        lats.append(float((center[:2] - point) @ left_of))
        radii.append(r)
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
    )


class DriveWorld:
    """The hub's world for a preview: the robot's pose on the mat, moved by its drive
    wheels. ``a`` (radians), ``tx`` and ``ty`` (mm) move the model frame like a
    ``live.Start``."""

    dynamic = False

    def __init__(self, geo: DriveGeometry, start: live.Start):
        self.geo = geo
        self.a = math.radians(start.heading)
        self.tx, self.ty = float(start.x), float(start.y)
        self.a0 = self.a
        self.n = 0  # no rigid bodies; the hub's frame recording is off

    def mid(self) -> tuple[float, float]:
        """The point between the wheels on the mat."""
        px, py = self.geo.point
        c, s = math.cos(self.a), math.sin(self.a)
        return self.tx + c * px - s * py, self.ty + s * px + c * py

    def heading(self) -> float:
        """The way the robot faces on the mat, degrees."""
        return math.degrees(self.a) + self.geo.forward

    def step(self, dt: float, inputs: dict[str, float]) -> None:
        g = self.geo
        # The hub sends minus each motor's encoder change per second.
        s_left = -inputs.get(g.left, 0.0) * dt * g.k_left
        s_right = -inputs.get(g.right, 0.0) * dt * g.k_right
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
