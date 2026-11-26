"""Live runs: a program runs on the virtual hub in a thread while the browser plays it.

``LiveRun`` loads the robot, builds the world (MuJoCo with physics on, the kinematic model
with physics off), and runs a word-block or Python program on a ``VirtualHub``. The hub's
tick is wrapped, so between ticks the run can pause, step, stop, wait for the browser's
playback, and record a frame. Frames are kept 30 times per simulated second, and every
tick while stepping. Each frame holds one pose per rigid body in glTF axes, the hub's port
values, the running blocks or Python line, and new output lines.

The run never waits for real time. It runs ahead of the browser's playback by at most
``LEAD_FAST`` seconds times the playback speed, or ``LEAD_SLOW`` when it runs slower than
the playback, and with no limit at "As fast as possible". So the browser plays at the
chosen speed when the simulation is fast, and plays back what was simulated when it's slow.

A wall-clock watchdog stops a program whose simulated time hasn't moved for
``WATCHDOG_S`` seconds: a Python loop with no wait in it never lets the hub tick. It
raises an exception in the run's thread, which Python delivers between bytecodes.

The world goes through ``RunWorld``, so the physics session's ``FieldWorld`` (SIM-38 in
docs/simulator-requirements.md) can replace ``MujocoWorld`` here without changes to the
rest of the run.
"""

from __future__ import annotations

import ctypes
import json
import math
import re
import sys
import threading
import time
import traceback
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from technik.export.gltf import C4, C4_INV, gltf_matrix

TICK = 0.01
FRAME_EVERY = 1 / 30
LEAD_FAST = 0.5  # simulated seconds ahead of playback, at 1x, when the run keeps up
LEAD_SLOW = 2.5  # the same when it doesn't, so the browser can hold 2 s of frames
WATCHDOG_S = 3.0
STOP_GRACE_S = 0.5
TIP_DEG = 60.0
LINE_MAT_MM = (1200.0, 900.0)
LINE_MM = 20.0

NO_WAIT = (
    "The program ran for 3 seconds without letting the robot's time move forward. "
    "A loop with no wait in it does this. Add a wait of 10 ms inside the loop."
)

# The stand-in SPIKE modules and the hub's "current hub" are global to the process, so one
# program runs at a time.
RUN_LOCK = threading.Lock()


class RunStopped(BaseException):
    """Raised in the run's thread to end the program. A BaseException, so a student's
    ``except Exception`` doesn't catch it."""


class NoWaitLoop(BaseException):
    """Raised in the run's thread by the watchdog."""


@dataclass
class Settings:
    physics: bool = True
    seconds: float = 30.0
    mat: str = "plain"  # plain, line-oval, or field for the project's environment mat
    random_changes: bool = False
    speed: float = 1.0  # playback speed, 0 for as fast as possible

    @staticmethod
    def from_dict(d: dict | None) -> Settings:
        d = d or {}
        s = Settings()
        s.physics = bool(d.get("physics", s.physics))
        s.seconds = max(0.5, min(600.0, float(d.get("seconds", s.seconds) or s.seconds)))
        s.mat = d.get("mat") if d.get("mat") in ("line-oval", "field") else "plain"
        s.random_changes = bool(d.get("random_changes", False))
        s.speed = max(0.0, float(d.get("speed", s.speed) or 0.0))
        return s

    def conditions(self) -> str:
        return "Random changes on" if self.random_changes else "Perfect conditions"


@dataclass
class Start:
    """Where the robot starts: its placed position turned by ``heading`` degrees about the
    vertical, then moved ``x``, ``y`` mm on the mat."""

    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0

    @staticmethod
    def from_dict(d: dict | None) -> Start:
        d = d or {}
        return Start(
            float(d.get("x", 0) or 0), float(d.get("y", 0) or 0), float(d.get("heading", 0) or 0)
        )

    def mj(self) -> np.ndarray:
        """The move as a 4x4 in MuJoCo axes (meters, z up)."""
        a = math.radians(self.heading)
        m = np.eye(4)
        m[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
        m[0, 3], m[1, 3] = self.x / 1000.0, self.y / 1000.0
        return m

    def ldraw(self) -> np.ndarray:
        from technik.physics.world import LDU, TO_MJ

        c = np.eye(4)
        c[:3, :3] = TO_MJ * LDU
        return np.linalg.inv(c) @ self.mj() @ c


# --- the robot and its world ---------------------------------------------------------------


@dataclass
class Robot:
    """The placed robot, its mechanism and what the browser needs to draw it."""

    asm: object
    mech: object
    instances: list[dict]  # {id, part, mesh, group, m}
    floor_y: float  # lowest point of the placed robot, glTF meters
    problems: int  # error diagnostics


def load_robot(path: Path, catalog, meshes) -> Robot:
    from technik.ldraw.colors import ColorTable, lookup
    from technik.studio.scene import PLACE_LOCK
    from technik.tdl.assemble import load
    from technik.tdl.check import run_checks

    with PLACE_LOCK:
        asm = load(path, catalog)
        mech = run_checks(asm, collisions=False)
    if mech is None:
        raise RuntimeError("The robot has no parts placed, so there's nothing to run.")
    table = ColorTable(catalog.library.ldconfig)
    instances = []
    lowest = math.inf
    for inst in asm.placed():
        if inst.hidden:
            continue
        for body in inst.part.bodies:
            color = inst.color
            if body.color is not None:
                color = lookup(table, body.color) or color
            world = inst.matrix @ body.matrix
            m = gltf_matrix(world)
            instances.append(
                {
                    "id": inst.id if body.name == "main" else f"{inst.id}.{body.name}",
                    "part": inst.part.name,
                    "mesh": meshes.register(body.ldraw, color) if meshes else "",
                    "group": mech.group_of.get((inst.id, body.name), 0),
                    "m": _flat(m),
                }
            )
            try:
                bb = np.array(catalog.meshes.get(body.ldraw).bbox, float)
            except Exception:  # a part with no mesh adds nothing to the floor height
                continue
            corners = np.array(
                [[x, y, z, 1.0] for x in bb[:, 0] for y in bb[:, 1] for z in bb[:, 2]]
            )
            lowest = min(lowest, float((m @ corners.T)[1].min()))
    problems = sum(d.severity == "error" for d in asm.diagnostics)
    return Robot(asm, mech, instances, 0.0 if not math.isfinite(lowest) else lowest, problems)


def line_mat_path() -> Path:
    from technik.paths import cache_root
    from technik.physics.world import line_mat

    p = cache_root() / "studio-mats" / "line-oval.png"
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        line_mat(p, LINE_MAT_MM, LINE_MM)
    return p


class RunWorld:
    """The world a run steps: MuJoCo or the kinematic model, behind one interface.

    ``hub_world`` is what ``VirtualHub`` steps. ``poses()`` gives one pose per rigid body in
    LDraw axes with the start move included, the same frame ``MujocoWorld.poses`` uses.
    """

    def __init__(self, robot: Robot, settings: Settings, start: Start, field_mat=None):
        from technik.physics.world import IDEAL, Environment, Mat, Realism

        self.robot = robot
        self.start = start
        self.environment = None
        self.dynamic = settings.physics
        if settings.physics:
            from technik.studio.scene import PLACE_LOCK

            mat = None
            if settings.mat == "line-oval":
                mat = Mat.load(line_mat_path(), LINE_MAT_MM)
            elif settings.mat == "field":
                mat = field_mat
            self.environment = Environment(mat)
            realism = Realism() if settings.random_changes else IDEAL
            with PLACE_LOCK:
                self.hub_world = _fast_world_class()(
                    robot.mech, free=True, environment=self.environment, realism=realism
                )
            self._move_mujoco(start)
            self.hub_world.forget_poses()
            self._extra = np.eye(4)
        else:
            from technik.solve.kinematics import KinematicWorld

            self.hub_world = KinematicWorld(robot.mech)
            lift = np.eye(4)
            lift[1, 3] = -robot.floor_y / C4[1, 1]  # glTF y up is LDraw -y
            self._extra = start.ldraw() @ lift

    def _move_mujoco(self, start: Start) -> None:
        import mujoco

        w = self.hub_world
        d, m = w.data, w.model
        s = start.mj()
        d.qpos[0:3] = s[:3, :3] @ d.qpos[0:3] + s[:3, 3]
        a = math.radians(start.heading)
        qh = np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)])
        q = np.array(d.qpos[3:7])
        d.qpos[3:7] = _quat_mul(qh, q)
        mujoco.mj_forward(m, d)

    def field_state(self):
        """The field state for scoring when the hub world is a ``physics.field.FieldWorld``,
        or None, which makes ``scoring.score_run`` score the field as set up."""
        get = getattr(self.hub_world, "field_state", None)
        return get() if callable(get) else None

    def field_events(self) -> list:
        get = getattr(self.hub_world, "field_events", None)
        return get() if callable(get) else []

    def raw_poses(self) -> np.ndarray:
        """Body poses as the hub world gives them, for the .glb."""
        return np.array(self.hub_world.poses)

    def poses(self, raw: np.ndarray | None = None) -> np.ndarray:
        p = self.raw_poses() if raw is None else raw
        return self._extra @ p

    def tilt_deg(self, poses: np.ndarray) -> float:
        """How far the hub's up direction has turned from vertical, in degrees."""
        if not self.dynamic or self._hub_group is None:
            return 0.0
        up = poses[self._hub_group][:3, :3] @ np.array([0.0, -1.0, 0.0])
        return math.degrees(math.acos(max(-1.0, min(1.0, -float(up[1])))))

    @property
    def _hub_group(self) -> int | None:
        mech = self.robot.mech
        for iid, inst in mech.asm.instances.items():
            if inst.part.kind == "hub" and (iid, "main") in mech.group_of:
                return mech.group_of[(iid, "main")]
        return None


_FAST_WORLD = None


def _fast_world_class():
    """``MujocoWorld`` with its body poses computed once per physics step and with numpy
    on all bodies at once. The hub, the sensors and the frame recording each ask for the
    poses, and ``MujocoWorld.poses`` inverts one matrix per body on every call."""
    global _FAST_WORLD
    if _FAST_WORLD is not None:
        return _FAST_WORLD
    from technik.physics.world import LDU, TO_MJ, MujocoWorld

    class FastPosesWorld(MujocoWorld):
        def forget_poses(self) -> None:
            self._pose_key = None
            ids = [self.model.body(f"b{g}").id for g in range(self.n)]
            self._ids = np.array(ids)
            c = np.eye(4)
            c[:3, :3] = TO_MJ * LDU
            self._c, self._ci = c, np.linalg.inv(c)
            self._x0_inv = np.linalg.inv(self._x0)

        def _poses_mj(self) -> np.ndarray:
            ids = getattr(self, "_ids", None)
            if ids is None:
                return super()._poses_mj()
            out = np.zeros((self.n, 4, 4))
            out[:, :3, :3] = self.data.xmat[ids].reshape(-1, 3, 3)
            out[:, :3, 3] = self.data.xpos[ids]
            out[:, 3, 3] = 1.0
            return out

        @property
        def poses(self) -> np.ndarray:
            if getattr(self, "_ids", None) is None:
                return MujocoWorld.poses.fget(self)
            key = float(self.data.time)
            if self._pose_key != key:
                self._pose_cache = self._ci @ self._poses_mj() @ self._x0_inv @ self._c
                self._pose_key = key
            return self._pose_cache

    _FAST_WORLD = FastPosesWorld
    return FastPosesWorld


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def _flat(m: np.ndarray, nd: int = 6) -> list[float]:
    return [round(float(v), nd) for v in m.T.ravel()]


def line_start(robot: Robot, port: str | None = None) -> Start:
    """A start on the line oval: the color sensor's floor point on the inner edge of the
    oval's left side, 150 mm above the middle, facing down the side, as in
    ``physics.linefollow.run``."""
    from types import SimpleNamespace

    from technik.physics.linefollow import _forward
    from technik.physics.world import LDU, TO_MJ

    asm = robot.asm
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    sensor = None
    for p, iid in ports.items():
        inst = asm.instances.get(str(iid))
        if inst is not None and inst.part.name == "spike-color-sensor" and (port in (None, p)):
            sensor = inst
            break
    fwd = _forward(SimpleNamespace(asm=asm))
    heading = math.degrees(math.atan2(-1.0, 0.0) - math.atan2(fwd[1], fwd[0]))
    if sensor is None:
        point = np.zeros(2)
    else:
        bb = asm.catalog.meshes.get(sensor.part.bodies[0].ldraw).bbox
        face = np.array([(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, bb[0][2]])
        m = sensor.matrix @ sensor.part.body("main").matrix
        point = (TO_MJ @ (m[:3, :3] @ face + m[:3, 3]) * LDU)[:2]
    a = math.radians(heading)
    r = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    inner = -(LINE_MAT_MM[0] / 2 - 150 - LINE_MM) / 1000
    t = np.array([inner, 0.15]) - r @ point
    return Start(
        float(round(t[0] * 1000, 1)), float(round(t[1] * 1000, 1)), float(round(heading, 2))
    )


# --- controls shared between the server and the run's thread --------------------------------


class Control:
    def __init__(self, speed: float):
        self.cond = threading.Condition()
        self.paused = False
        self.stop = False
        self.stop_at: float | None = None
        self.stop_time = 0.0
        self.step_ticks = 0
        self.step_block = False
        self.played = 0.0
        self.speed = speed
        self.waiting = False  # the run's thread is blocked between ticks
        self.throttled = False  # the run reached its lead since the server last looked
        self.rate = 0.0  # simulated seconds per wall second, set by the run

    @property
    def lead(self) -> float:
        fast = self.rate >= 1.1 * max(self.speed, 1e-9)
        return (LEAD_FAST if fast else LEAD_SLOW) * max(1.0, self.speed)

    def allowed(self, t: float) -> bool:
        if self.step_ticks > 0 or self.step_block:
            return True
        if self.paused:
            return False
        if self.speed <= 0:
            return True
        if t >= self.played + self.lead:
            self.throttled = True
            return False
        return True

    def take_throttled(self) -> bool:
        with self.cond:
            was, self.throttled = self.throttled, False
            return was or self.waiting

    def before_tick(self, t: float) -> None:
        with self.cond:
            self.waiting = True
            try:
                while not self.stop and not self.allowed(t):
                    self.cond.wait(0.1)
            finally:
                self.waiting = False
            if self.stop:
                raise RunStopped
            if self.step_ticks > 0:
                self.step_ticks -= 1

    def update(self, **kw) -> None:
        with self.cond:
            for k, v in kw.items():
                setattr(self, k, v)
            self.cond.notify_all()


# --- the run -----------------------------------------------------------------------------------


@dataclass
class Program:
    name: str
    kind: str  # python or blocks
    text: str = ""
    workspace: dict | None = None


@dataclass
class Result:
    reason: str = ""  # finished, time-limit, stopped, error, no-wait
    message: str = ""
    line: int | None = None
    block: str | None = None
    traceback: str = ""
    seconds: float = 0.0
    wall: float = 0.0


@dataclass
class LiveRun:
    robot: Robot
    program: Program
    settings: Settings
    start: Start
    run_id: int = 0
    frames: list[dict] = field(default_factory=list)
    poses: list[np.ndarray] = field(default_factory=list)  # LDraw, per frame, for the .glb
    result: Result | None = None
    started_wall: float = 0.0
    sim_wall: float = 0.0  # wall seconds spent running, not waiting, for the speed
    state: str = "preparing"  # preparing, running, done
    # The environment's name and the run's score, set by the Program tab after the run ends.
    environment: str | None = None
    score: dict | None = None
    # The environment's mat as a physics.world.Mat, used when settings.mat is "field".
    field_mat: object = None

    def __post_init__(self):
        self.ctl = Control(self.settings.speed)
        self.lock = threading.Lock()
        self.hub = None
        self.world: RunWorld | None = None
        self.thread: threading.Thread | None = None
        self._out: list[list] = []
        self._events_seen = 0
        self._last_light = None
        self._last_tick_wall = 0.0
        self._in_tick = False
        self._next_frame = 0.0
        self._blocks: list[str] = []
        self._step_from: list[str] | None = None
        self.interp = None
        self.tipped_at: float | None = None
        self.buttons: set[str] = set()

    # control from the server -------------------------------------------------------------

    def begin(self) -> None:
        self.started_wall = time.perf_counter()
        self.thread = threading.Thread(
            target=self._main, name=f"live-run-{self.run_id}", daemon=True
        )
        self.thread.start()
        threading.Thread(target=self._watchdog, name="live-run-watchdog", daemon=True).start()

    def pause(self) -> None:
        self.ctl.update(paused=True)

    def resume(self) -> None:
        self.ctl.update(paused=False, step_ticks=0, step_block=False)

    def step(self, until_block: bool = False) -> None:
        if until_block:
            self._step_from = list(self._blocks)
            self.ctl.update(paused=True, step_block=True)
        else:
            self.ctl.update(paused=True, step_ticks=self.ctl.step_ticks + 1)

    def stop(self, at: float | None = None) -> None:
        self.ctl.update(stop=True, stop_at=at, stop_time=time.perf_counter())

    def played(self, t: float) -> None:
        self.ctl.update(played=float(t))

    def set_speed(self, speed: float) -> None:
        self.ctl.update(speed=float(speed))

    def press_button(self, name: str, down: bool) -> None:
        if down:
            self.buttons.add(name)
        else:
            self.buttons.discard(name)
        if self.hub is not None:
            self.hub.buttons = set(self.buttons)
        if name == "center" and down and self.state == "running":
            self._app_line("The center button stopped the program.")
            self.stop()

    def press_force(self, port: str, down: bool) -> None:
        hub = self.hub
        if hub is not None and port in hub.sensors:
            hub.sensors[port].forced = 50 if down else None  # 5 N

    def take_frames(self, since: int) -> list[dict]:
        with self.lock:
            return self.frames[since:]

    @property
    def sim_time(self) -> float:
        return self.hub.time if self.hub is not None else 0.0

    def rate(self) -> float:
        """Simulated seconds per wall second, not counting time spent waiting for the
        browser. It includes the program, the world step and the frame recording."""
        return self.sim_time / self.sim_wall if self.sim_wall > 0 else 0.0

    # the run's thread --------------------------------------------------------------------

    def _main(self) -> None:
        res = Result()
        try:
            with RUN_LOCK:
                self._prepare()
                self.state = "running"
                self._last_tick_wall = time.perf_counter()
                self._frame(force=True)
                try:
                    self._run_program(res)
                finally:
                    self.state = "ending"
        except RunStopped:
            res.reason = "stopped"
        except NoWaitLoop:
            res.reason = "no-wait"
            res.message = NO_WAIT
            res.line = self._no_wait_line
        except Exception as e:  # report every failure to the browser
            res.reason = res.reason or "error"
            if not res.message:
                res.message = f"The run failed: {e}"
            traceback.print_exc()
        if self.ctl.stop and res.reason in ("", "finished", "time-limit"):
            res.reason = "stopped"
        if res.reason == "stopped" and self.ctl.stop_at is not None:
            with self.lock:
                keep = [f for f in self.frames if f["t"] <= self.ctl.stop_at + 1e-9]
                self.poses = self.poses[: len(keep)]
                self.frames = keep or self.frames[:1]
        res.seconds = self.frames[-1]["t"] if self.frames else 0.0
        res.wall = time.perf_counter() - self.started_wall
        if res.reason == "time-limit":
            self._app_line(f"Stopped at the time limit, {self.settings.seconds:g} s")
            self._frame(force=True, final=True)
        self.result = res
        self.state = "done"

    _no_wait_line: int | None = None

    def _prepare(self) -> None:
        from technik.spike.hub import VirtualHub

        self.world = RunWorld(self.robot, self.settings, self.start, self.field_mat)
        hub = VirtualHub(self.robot.asm, self.world.hub_world, self.world.environment)
        hub.time_limit = self.settings.seconds
        hub.frame_every = 1e9  # this run records its own frames
        hub._next_frame = 1e9
        hub.buttons = set()
        self.hub = hub
        original = hub.tick

        released = [time.perf_counter()]

        def tick():
            # The watchdog only counts time spent in the program, outside this function,
            # because one tick of a large kinematic model can take seconds.
            self._in_tick = True
            try:
                self.sim_wall += time.perf_counter() - released[0]
                if self.sim_wall > 0:
                    self.ctl.rate = hub.time / self.sim_wall
                self.ctl.before_tick(hub.time)
                released[0] = time.perf_counter()
                original()
                self._after_tick()
            finally:
                self._last_tick_wall = time.perf_counter()
                self._in_tick = False

        hub.tick = tick

    def _after_tick(self) -> None:
        hub = self.hub
        stepping = self.ctl.step_ticks > 0 or self.ctl.step_block or self.ctl.paused
        if self.interp is not None:
            self._blocks = self._running_blocks()
            if (
                self.ctl.step_block
                and self._step_from is not None
                and self._blocks != self._step_from
            ):
                self.ctl.update(step_block=False)
        if hub.time >= self._next_frame - 1e-9 or stepping:
            self._frame()

    def _run_program(self, res: Result) -> None:
        hub = self.hub
        p = self.program
        hub.activate()
        if p.kind == "python":
            self._run_python(p.text, res)
        else:
            self._run_blocks(res)
        if not res.reason:
            limit = any(e for _, e in hub.trace.events if e == "time limit reached")
            res.reason = "time-limit" if limit else "finished"
        if res.reason in ("finished", "time-limit") and not self.ctl.stop:
            # Let the motors slow down after the program ends, as on the real hub.
            for m in hub.motors.values():
                if m.mode in ("run", "duty"):
                    m.stop()
            for _ in range(30):
                hub.tick()
        self._frame(force=True)

    def _run_python(self, source: str, res: Result) -> None:
        from technik.spike.runner import STUB_MODULES, STUBS

        filename = self.program.name or "program.py"
        try:
            code = compile(source, filename, "exec")
        except SyntaxError as e:
            res.reason = "error"
            res.line = e.lineno
            res.message = f"Line {e.lineno}, {(e.msg or 'syntax error').lower()}"
            return
        saved = {m: sys.modules.pop(m) for m in STUB_MODULES if m in sys.modules}
        sys.path.insert(0, str(STUBS))
        try:
            exec(code, {"__name__": "__main__", "__file__": filename, "print": self._print})
        except SystemExit:
            pass
        except (RunStopped, NoWaitLoop):
            raise
        except Exception as e:
            res.reason = "error"
            res.message, res.line, res.traceback = _python_error(e, filename)
            self._out_line(res.traceback or res.message, "error")
        finally:
            sys.path.remove(str(STUBS))
            for m in STUB_MODULES:
                sys.modules.pop(m, None)
            sys.modules.update(saved)

    def _run_blocks(self, res: Result) -> None:
        from technik.spike.blocks.interp import BlockError, Interpreter
        from technik.spike.editor import from_blockly

        prog = from_blockly(self.program.workspace or {})
        run = self

        class Live(Interpreter):
            current: dict = {}

            def _step(self, t):
                self._cur = id(t)
                super()._step(t)

            def _block(self, b, where):
                if b.id:
                    self.current[getattr(self, "_cur", 0)] = b.id
                yield from super()._block(b, where)

            def _block_print(self, text):
                run._print(text)

        it = Live(prog, self.hub)
        it.current = {}
        self.interp = it
        try:
            it.run(self.settings.seconds)
        except BlockError as e:
            res.reason = "error"
            res.block = e.block.id or None
            res.message = _friendly(str(e))
            self._out_line(res.message, "error")
        except OSError as e:
            res.reason = "error"
            res.message = _friendly(str(e))
            self._out_line(res.message, "error")

    def _running_blocks(self) -> list[str]:
        it = self.interp
        live = {id(t) for t in it.threads}
        return sorted({b for k, b in it.current.items() if k in live})

    def _python_line(self) -> int | None:
        """The program line the run is on: the innermost frame of the program file, in the
        call stack or in a coroutine the hub's scheduler holds."""
        name = self.program.name
        f = sys._getframe(1)
        while f is not None:
            if f.f_code.co_filename == name:
                return f.f_lineno
            if f.f_code.co_name == "run" and "tasks" in f.f_locals:
                for coro, _wait in f.f_locals["tasks"]:
                    line = None
                    c = coro
                    while c is not None and hasattr(c, "cr_frame"):
                        fr = c.cr_frame
                        if fr is not None and fr.f_code.co_filename == name:
                            line = fr.f_lineno
                        c = getattr(c, "cr_await", None)
                    if line is not None:
                        return line
            f = f.f_back
        return None

    # frames ------------------------------------------------------------------------------

    def _frame(self, force: bool = False, final: bool = False) -> None:
        hub, world = self.hub, self.world
        if hub is None or world is None:
            return
        if self.frames and not force and abs(self.frames[-1]["t"] - hub.time) < 1e-9:
            return
        if self.frames and force and not final and abs(self.frames[-1]["t"] - hub.time) < 1e-9:
            return
        raw = world.raw_poses()
        poses = world.poses(raw)
        if self.tipped_at is None and world.tilt_deg(poses) > TIP_DEG:
            self.tipped_at = hub.time
            self._app_line(f"Robot tipped over at {hub.time:.1f} s")
        g = np.round((C4 @ poses @ C4_INV).transpose(0, 2, 1).reshape(len(poses), 16), 5).tolist()
        frame = {"t": round(hub.time, 4), "g": g, "ports": self._ports()}
        if self.interp is not None:
            frame["blocks"] = list(self._blocks)
        elif self.program.kind == "python" and self.state == "running":
            frame["line"] = self._python_line()
        if hub.light != self._last_light:
            frame["light"] = [list(r) for r in hub.light]
            self._last_light = [list(r) for r in hub.light]
        events = hub.trace.events[self._events_seen :]
        self._events_seen = len(hub.trace.events)
        for _t, e in events:
            m = re.match(r"(?:light_matrix\.write|write) (.*)", e)
            if m:
                frame["write"] = m.group(1)
        if self._out:
            frame["out"] = self._out
            self._out = []
        with self.lock:
            self.frames.append(frame)
            self.poses.append(raw if world.dynamic else poses)
        self._next_frame = (math.floor(hub.time / FRAME_EVERY + 1e-6) + 1) * FRAME_EVERY

    def _ports(self) -> dict:
        hub = self.hub
        out = {}
        for p, m in hub.motors.items():
            speed = m.measured_speed if m.measured_speed is not None else m.velocity
            out[p] = {
                "kind": "motor",
                "angle": round(m.encoder, 1),
                "speed": round(speed),
                "abs": m.absolute,
            }
        for p, s in hub.sensors.items():
            d = {"kind": s.kind}
            try:
                if s.kind == "color":
                    d["color"] = hub.read(p, "color")
                    d["reflection"] = hub.read(p, "reflection")
                elif s.kind == "distance":
                    d["distance"] = hub.read(p, "distance")
                elif s.kind == "force":
                    d["force"] = hub.read(p, "force")
            except Exception:  # a sensor the world can't read shows no value
                pass
            out[p] = d
        return out

    def _print(self, *args, sep=" ", end="\n", **_kw) -> None:
        self._out_line(sep.join(str(a) for a in args), "print")

    def _out_line(self, text: str, kind: str) -> None:
        t = round(self.hub.time, 2) if self.hub is not None else 0.0
        self._out.append([t, text, kind])

    def _app_line(self, text: str) -> None:
        self._out_line(text, "app")

    # watchdog ----------------------------------------------------------------------------

    def _watchdog(self) -> None:
        while self.state != "done":
            time.sleep(0.25)
            thread = self.thread
            if thread is None or not thread.is_alive() or self.state != "running":
                continue
            now = time.perf_counter()
            if self._in_tick:
                continue
            if self.ctl.stop and now - self.ctl.stop_time > STOP_GRACE_S:
                _raise_in(thread, RunStopped)
                self.ctl.stop_time = now + 5
            elif now - self._last_tick_wall > WATCHDOG_S:
                self._no_wait_line = _thread_line(thread, self.program.name)
                _raise_in(thread, NoWaitLoop)
                self._last_tick_wall = now + 5

    # saving ------------------------------------------------------------------------------

    def started_message(self) -> dict:
        return {
            "type": "run_started",
            "run": self.run_id,
            "program": self.program.name,
            "kind": self.program.kind,
            "settings": asdict(self.settings),
            "start": asdict(self.start),
            "conditions": self.settings.conditions(),
            "instances": self.robot.instances,
            "floor_y": self.robot.floor_y,
            "problems": self.robot.problems,
            "devices": devices(self.robot),
        }

    def done_message(self) -> dict:
        r = self.result or Result()
        return {
            "type": "run_done",
            "run": self.run_id,
            "reason": r.reason,
            "message": r.message,
            "line": r.line,
            "block": r.block,
            "t": r.seconds,
            "wall": round(r.wall, 3),
            "rate": round(self.rate(), 3),
            "score": self.score,
        }

    def save(self, folder: Path) -> Path:
        """Write ``run.glb``, ``trace.json`` and ``result.json`` into a new folder."""
        from technik.export.gltf import export_glb
        from technik.solve.kinematics import Frames

        folder.mkdir(parents=True, exist_ok=False)
        with self.lock:
            frames = list(self.frames)
            poses = list(self.poses)
        times = np.array([f["t"] for f in frames])
        if poses:
            try:
                export_glb(
                    self.robot.asm,
                    folder / "run.glb",
                    Frames(times, np.array(poses), self.robot.mech),
                )
            except Exception as e:  # the trace still replays without the .glb
                (folder / "glb-error.txt").write_text(str(e), encoding="utf-8")
        start = self.started_message()
        trace = {"trace": 1, "started": start, "frames": frames, "done": self.done_message()}
        (folder / "trace.json").write_text(
            json.dumps(trace, separators=(",", ":")), encoding="utf-8"
        )
        r = self.result or Result()
        result = {
            "program": self.program.name,
            "reason": r.reason,
            "message": r.message,
            "seconds": r.seconds,
            "conditions": self.settings.conditions(),
            "settings": asdict(self.settings),
            "start": asdict(self.start),
            "environment": self.environment,
            "score": self.score,
            "random_changes": {"on": self.settings.random_changes},
        }
        (folder / "result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        return folder


def devices(robot: Robot) -> dict:
    """Port letter to a short name for the hub panel, such as "Large motor"."""
    asm = robot.asm
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    out = {}
    for p, iid in ports.items():
        inst = asm.instances.get(str(iid))
        if inst is None:
            continue
        name = inst.part.name.replace("spike-", "").replace("-", " ")
        out[str(p)] = {"name": name[:1].upper() + name[1:], "id": str(iid)}
    return out


def _raise_in(thread: threading.Thread, exc: type) -> None:
    ctypes.pythonapi.PyThreadState_SetAsyncExc(ctypes.c_ulong(thread.ident), ctypes.py_object(exc))


def _thread_line(thread: threading.Thread, filename: str) -> int | None:
    f = sys._current_frames().get(thread.ident)
    while f is not None:
        if f.f_code.co_filename == filename:
            return f.f_lineno
        f = f.f_back
    return None


_PORT_RE = re.compile(r"No (motor|sensor) on port ([A-F])")


def _friendly(msg: str) -> str:
    m = _PORT_RE.search(msg)
    if m:
        what, p = m.groups()
        return (
            f"The program uses a {what} on port {p}, and nothing is on port {p}. "
            "Assign it in Build, Ports."
        )
    return msg


def _python_error(e: BaseException, filename: str) -> tuple[str, int | None, str]:
    """(message, line, traceback text) with only the program's own lines."""
    frames = [f for f in traceback.extract_tb(e.__traceback__) if f.filename == filename]
    line = frames[-1].lineno if frames else None
    head = _friendly(f"{type(e).__name__}: {e}")
    msg = f"Line {line}, {head}" if line and not _PORT_RE.search(str(e)) else head
    tb = "Traceback (most recent call last):\n"
    for f in frames:
        tb += f'  File "{f.filename}", line {f.lineno}\n'
        if f.line:
            tb += f"    {f.line}\n"
    tb += head
    return msg, line, tb


def replay(trace_path: Path) -> tuple[dict, list[dict], dict]:
    """The started message, the frames and the done message of a saved run."""
    data = json.loads(Path(trace_path).read_text(encoding="utf-8"))
    return data["started"], data["frames"], data["done"]
