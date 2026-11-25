"""The virtual SPIKE Prime hub: motors, sensors and a scheduler on simulated time.

Programs drive the hub through the SPIKE 3 API (the stand-in modules in ``spike/stubs``
and the word-block interpreter). Every tick of 10 ms the hub updates each motor's speed
under its acceleration limit and position target, then advances the world: the kinematic
model of the mechanism, or MuJoCo when dynamics are on.

Motor speeds follow the SPIKE convention: a positive speed turns the output clockwise as
seen looking at the output face. Encoders count degrees, and absolute position wraps to
-180..179.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Coroutine
from dataclasses import dataclass, field
from typing import Any

import numpy as np

TICK = 0.01  # seconds, the hub's 100 Hz update
PORTS = "ABCDEF"
DEFAULT_ACCEL = 1000.0  # deg/s^2, the SPIKE 3 default
COAST, BRAKE, HOLD, CONTINUE, SMART_COAST, SMART_BRAKE = 0, 1, 2, 3, 4, 5
CLOCKWISE, COUNTERCLOCKWISE, SHORTEST_PATH, LONGEST_PATH = 0, 1, 2, 3

_current: VirtualHub | None = None


def current() -> VirtualHub:
    if _current is None:
        raise RuntimeError("No virtual hub is running; start one with VirtualHub.activate().")
    return _current


class Wait:
    """Something a program can await. The scheduler resumes it once done() is true."""

    def done(self) -> bool:
        return True

    def __await__(self):
        if not self.done():
            yield self
        return self.result()

    def result(self) -> Any:
        return None


class Sleep(Wait):
    def __init__(self, hub: VirtualHub, seconds: float):
        self.hub = hub
        self.until = hub.time + seconds

    def done(self) -> bool:
        return self.hub.time >= self.until - 1e-9


class Until(Wait):
    def __init__(self, fn: Callable[[], bool], hub: VirtualHub, timeout: float | None = None):
        self.fn = fn
        self.hub = hub
        self.deadline = hub.time + timeout if timeout else None

    def done(self) -> bool:
        return bool(self.fn()) or (self.deadline is not None and self.hub.time >= self.deadline)


class MotorDone(Wait):
    def __init__(self, motor: Motor, token: int):
        self.motor = motor
        self.token = token

    def done(self) -> bool:
        # Done when this command finished, or a later command replaced it.
        return self.motor.token != self.token or self.motor.command_done

    def result(self) -> int:
        return 0


class Gather(Wait):
    def __init__(self, waits: list[Wait]):
        self.waits = waits

    def done(self) -> bool:
        return all(w.done() for w in self.waits)


@dataclass
class Motor:
    hub: VirtualHub
    port: str
    part_id: str
    max_speed: float
    position: float = 0.0  # relative position, degrees
    offset: float = 0.0  # absolute minus relative
    velocity: float = 0.0  # deg/s
    mode: str = "idle"  # idle, run, goal, time, stop, duty
    target_speed: float = 0.0
    goal: float = 0.0
    end_time: float = 0.0
    stop_mode: int = BRAKE
    accel: float = DEFAULT_ACCEL
    decel: float = DEFAULT_ACCEL
    token: int = 0
    command_done: bool = True
    measured: float | None = None  # encoder angle from the dynamics, when it runs
    measured_speed: float | None = None

    def _start(self, mode: str, speed: float, accel: float | None, decel: float | None) -> int:
        self.mode = mode
        self.target_speed = max(-self.max_speed, min(self.max_speed, float(speed)))
        self.accel = float(accel) if accel else DEFAULT_ACCEL
        self.decel = float(decel) if decel else self.accel
        self.token += 1
        self.command_done = False
        return self.token

    def run(self, speed: float, accel: float | None = None) -> None:
        self._start("run", speed, accel, None)

    def run_for_degrees(
        self,
        degrees: float,
        speed: float,
        stop: int = BRAKE,
        accel: float | None = None,
        decel: float | None = None,
    ) -> MotorDone:
        sign = 1.0 if (degrees >= 0) == (speed >= 0) else -1.0
        tok = self._start("goal", abs(speed), accel, decel)
        self.goal = self.position + sign * abs(degrees)
        self.stop_mode = stop
        return MotorDone(self, tok)

    def run_to_position(
        self,
        target: float,
        speed: float,
        stop: int = BRAKE,
        accel: float | None = None,
        decel: float | None = None,
    ) -> MotorDone:
        tok = self._start("goal", abs(speed), accel, decel)
        self.goal = float(target)
        self.stop_mode = stop
        return MotorDone(self, tok)

    def run_for_time(
        self,
        ms: float,
        speed: float,
        stop: int = BRAKE,
        accel: float | None = None,
        decel: float | None = None,
    ) -> MotorDone:
        tok = self._start("time", speed, accel, decel)
        self.end_time = self.hub.time + ms / 1000.0
        self.stop_mode = stop
        return MotorDone(self, tok)

    def set_duty(self, duty: float) -> None:
        self._start("duty", duty / 100.0 * self.max_speed, None, None)

    def stop(self, stop: int = BRAKE) -> None:
        self.mode = "stop"
        self.stop_mode = stop
        self.token += 1
        self.command_done = True

    @property
    def encoder(self) -> float:
        return self.measured if self.measured is not None else self.position

    @property
    def absolute(self) -> int:
        a = (self.encoder + self.offset + 180.0) % 360.0 - 180.0
        return int(round(a)) if round(a) != 180 else -180

    def tick(self, dt: float) -> None:
        if self.mode in ("run", "duty"):
            desired = self.target_speed
        elif self.mode == "time":
            if self.hub.time >= self.end_time - 1e-9:
                self.mode = "stop"
                self.command_done = True
                desired = 0.0
            else:
                desired = self.target_speed
        elif self.mode == "goal":
            rem = self.goal - self.position
            if abs(rem) < 0.5 and abs(self.velocity) < self.decel * dt * 1.5:
                self.position = self.goal
                self.velocity = 0.0
                self.mode = "stop"
                self.command_done = True
                return
            vmax = min(abs(self.target_speed), math.sqrt(2 * self.decel * abs(rem)))
            desired = math.copysign(vmax, rem)
        elif self.mode == "stop":
            desired = 0.0
        else:
            desired = 0.0
        rate = self.accel if abs(desired) > abs(self.velocity) else self.decel
        if self.mode == "stop" and self.stop_mode == COAST:
            rate = 300.0
        dv = desired - self.velocity
        self.velocity += max(-rate * dt, min(rate * dt, dv))
        step = self.velocity * dt
        if self.mode == "goal":
            rem = self.goal - self.position
            if abs(step) > abs(rem) and math.copysign(1, step) == math.copysign(1, rem):
                step = rem
        self.position += step


@dataclass
class Sensor:
    port: str
    part_id: str
    kind: str  # color, distance, force
    forced: float | None = None  # a value set by a script, used when no world model exists


@dataclass
class Trace:
    times: list[float] = field(default_factory=list)
    motors: dict[str, list[float]] = field(default_factory=dict)  # port -> positions
    poses: list[np.ndarray] = field(default_factory=list)  # world body poses, every frame
    pose_times: list[float] = field(default_factory=list)
    events: list[tuple[float, str]] = field(default_factory=list)


class VirtualHub:
    def __init__(self, asm=None, world=None, environment=None, frame_every: float = 1 / 30):
        self.asm = asm
        self.world = world
        self.env = environment
        self.time = 0.0
        self.motors: dict[str, Motor] = {}
        self.sensors: dict[str, Sensor] = {}
        self.trace = Trace()
        self.light = [[0] * 5 for _ in range(5)]
        self.frame_every = frame_every
        self._next_frame = 0.0
        self.pairs: dict[int, tuple[str, str]] = {}
        self.yaw_offset = 0.0
        self.time_limit = 60.0  # simulated seconds a program may run
        if asm is not None:
            ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
            for port, iid in ports.items():
                inst = asm.instances.get(str(iid))
                if inst is None:
                    continue
                if inst.part.kind == "motor":
                    self.add_motor(
                        str(port), inst.id, float(inst.part.params.get("max_speed_dps", 1000))
                    )
                elif inst.part.kind == "sensor":
                    kind = inst.part.name.replace("spike-", "").replace("-sensor", "")
                    self.sensors[str(port)] = Sensor(str(port), inst.id, kind)

    def add_motor(self, port: str, part_id: str, max_speed: float = 1050.0) -> Motor:
        m = Motor(self, port, part_id, max_speed)
        self.motors[port] = m
        self.trace.motors[port] = []
        return m

    def motor(self, port: str | int) -> Motor:
        p = PORTS[port] if isinstance(port, int) else str(port)
        if p not in self.motors:
            raise OSError(f"No motor on port {p}.")
        return self.motors[p]

    def activate(self) -> VirtualHub:
        global _current
        _current = self
        return self

    # --- world ---------------------------------------------------------------------------

    def tick(self) -> None:
        before = {p: m.position for p, m in self.motors.items()}
        for m in self.motors.values():
            m.tick(TICK)
        if self.world is not None and getattr(self.world, "dynamic", False):
            # Dynamics: the motion profile is the reference for each motor's controller,
            # and the encoders read what the simulated motor really did.
            refs = {m.part_id: (m.position, m.velocity) for m in self.motors.values()}
            self.world.step(TICK, refs)
            for m in self.motors.values():
                if m.part_id in getattr(self.world, "_act", {}):
                    m.measured, m.measured_speed = self.world.motor_angle(m.part_id)
        elif self.world is not None:
            # The world turns each output by what its encoder moved this tick, so the model
            # and the encoder can't drift apart.
            inputs = {m.part_id: -(m.position - before[p]) / TICK for p, m in self.motors.items()}
            self.world.step(TICK, inputs)
        self.time += TICK
        self.trace.times.append(self.time)
        for p, m in self.motors.items():
            self.trace.motors[p].append(m.encoder)
        if self.world is not None and self.time >= self._next_frame - 1e-9:
            self.trace.poses.append(np.array(self.world.poses))
            self.trace.pose_times.append(self.time)
            self._next_frame += self.frame_every

    # --- sensors -------------------------------------------------------------------------

    def sensor(self, port: str | int) -> Sensor:
        p = PORTS[port] if isinstance(port, int) else str(port)
        if p not in self.sensors:
            raise OSError(f"No sensor on port {p}.")
        return self.sensors[p]

    def read(self, port: str | int, what: str):
        s = self.sensor(port)
        if s.forced is not None:
            return s.forced
        if self.env is not None:
            return self.env.read(self, s, what)
        return {
            "color": -1,
            "reflection": 0,
            "distance": -1,
            "force": 0,
            "pressed": False,
            "rgbi": (0, 0, 0, 0),
        }.get(what, 0)

    def tilt_angles(self) -> tuple[int, int, int]:
        """(yaw, pitch, roll) in decidegrees from the hub body's orientation."""
        if self.world is None or self.asm is None:
            return (0, 0, 0)
        hubs = [i.id for i in self.asm.placed() if i.part.kind == "hub"]
        if not hubs:
            return (0, 0, 0)
        from technik.physics.world import tilt_angles

        if hasattr(self.world, "hub_rotation"):
            # A field world measures against its tilted gravity, like the hub's own sensor.
            r = self.world.hub_rotation(hubs[0])
        else:
            r = self.world.body_pose(hubs[0])[:3, :3] @ np.linalg.inv(
                self.asm.instances[hubs[0]].matrix[:3, :3]
            )
        yaw, pitch, roll = tilt_angles(r)
        yaw -= self.yaw_offset
        return (int(round(yaw * 10)), int(round(pitch * 10)), int(round(roll * 10)))

    # --- scheduler -----------------------------------------------------------------------

    def run(self, *coros: Coroutine, max_seconds: float = 60.0) -> None:
        """Run coroutines together on simulated time until all finish or time runs out."""
        tasks: list[list] = [[c, None] for c in coros]
        end = self.time + max_seconds
        while tasks and self.time < end - 1e-9:
            for t in list(tasks):
                coro, wait = t
                while wait is None or wait.done():
                    try:
                        wait = coro.send(None)
                    except StopIteration:
                        tasks.remove(t)
                        break
                    t[1] = wait
                    if not isinstance(wait, Wait):
                        raise TypeError(f"A program awaited {wait!r}, which isn't a hub action.")
                else:
                    continue
            if tasks:
                self.tick()
        for coro, _ in tasks:
            coro.close()
        if tasks:
            self.trace.events.append((self.time, "time limit reached"))

    def settle(self, seconds: float = 0.3) -> None:
        """Keep ticking so motors finish slowing down after the program ends."""
        for _ in range(int(round(seconds / TICK))):
            self.tick()
