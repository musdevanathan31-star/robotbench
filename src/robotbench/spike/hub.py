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
# A braking motor slower than this (deg/s) holds where it is, as the gearbox's friction holds
# a stopped SPIKE motor.
BRAKE_HOLD = 10.0
# A motor of a synchronized pair that runs more than SYNC_SLACK degrees ahead of the other
# motor's share of the move slows below the other motor's pace by SYNC_GAIN deg/s for each
# degree past the slack. Two motors that start a move together from rest stay within the
# slack and run their own speed profiles.
SYNC_SLACK = 1.0
SYNC_GAIN = 10.0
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


def sync(a: Motor, b: Motor) -> None:
    """Keep two goal moves started together in step, as a SPIKE motor pair does: the motor
    that gets ahead in its share of the move slows down until the other catches up. A
    wheel still turning the other way from a spin then holds the robot's other wheel back
    instead of letting the robot keep turning."""
    if a is not b and a.mode == "goal" and b.mode == "goal":
        a.partner, b.partner = (b, b.token), (a, a.token)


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
    # A BRAKE stop in a dynamic world: the motor's leads are shorted and it slows the way
    # the dynamics say, with no reference to follow (``VirtualHub.tick``).
    braking: bool = False
    # The other motor of a synchronized pair move and its command token (``sync``), and
    # where this motor's move started.
    partner: tuple[Motor, int] | None = None
    start_pos: float = 0.0

    def _start(self, mode: str, speed: float, accel: float | None, decel: float | None) -> int:
        self.mode = mode
        self.braking = False
        self.partner = None
        self.start_pos = self.position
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
        self.braking = stop == BRAKE and self.velocity != 0.0 and self.hub.shorts(self)

    def _lead(self) -> tuple[float, float]:
        """How many degrees this motor is ahead of its pair partner's share of the move, and
        the partner's pace as a speed of this motor toward its goal (deg/s)."""
        if self.partner is None:
            return 0.0, 0.0
        p, tok = self.partner
        span, pspan = self.goal - self.start_pos, p.goal - p.start_pos
        if p.token != tok or p.mode != "goal" or abs(span) < 1e-9 or abs(pspan) < 1e-9:
            return 0.0, 0.0
        mine = (self.position - self.start_pos) / span
        theirs = (p.position - p.start_pos) / pspan
        return (mine - theirs) * abs(span), p.velocity / pspan * abs(span)

    @property
    def encoder(self) -> float:
        return self.measured if self.measured is not None else self.position

    @property
    def absolute(self) -> int:
        a = (self.encoder + self.offset + 180.0) % 360.0 - 180.0
        return int(round(a)) if round(a) != 180 else -180

    def tick(self, dt: float) -> None:
        if self.braking:
            return  # the hub reads where the dynamics took the motor
        if self.mode in ("run", "duty"):
            desired = self.target_speed
        elif self.mode == "time":
            if self.hub.time >= self.end_time - 1e-9:
                self.mode = "stop"
                self.command_done = True
                desired = 0.0
                if self.stop_mode == BRAKE and self.velocity != 0.0 and self.hub.shorts(self):
                    self.braking = True
                    return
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
            lead, pace = self._lead()
            if lead > SYNC_SLACK:
                vmax = min(vmax, max(0.0, pace - SYNC_GAIN * (lead - SYNC_SLACK)))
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


class SensorModel:
    """Errors of the hub's gyro and of its color and distance sensors, from the world's
    ``Realism`` (``gyro_*``, ``reflection_noise``, ``light_offset``, ``distance_*``). With
    the default Realism every reading is exact and no random number is drawn.

    The yaw error grows each tick by the gyro bias, the scale error times the real yaw
    change, and the rate noise, and ``VirtualHub.tilt_angles`` adds it to the yaw. The
    noise comes from a generator keyed on (seed, stream, tick), so two reads in one tick
    agree, as they do on a sensor that updates at 100 Hz. Stream 0 is the yaw rate, 1 and 2
    the roll and pitch rates, 10 plus the port index a reflection reading and 20 plus the
    port index a distance reading.

    seed: the key's seed. None takes the world's ``seed``, or 0 when the world has none.
    """

    def __init__(self, hub: VirtualHub, seed: int | None = None):
        self.hub = hub
        self.seed = seed
        self.yaw_error = 0.0  # degrees
        self._last_yaw: float | None = None

    @property
    def realism(self):
        return getattr(self.hub.world, "realism", None)

    def _seed(self) -> int:
        s = self.seed if self.seed is not None else getattr(self.hub.world, "seed", 0)
        return int(s or 0) % 2**32

    def normal(self, stream: int, tick: int | None = None) -> float:
        """A standard normal number for a stream at a tick, the current tick by default."""
        t = self.hub.ticks if tick is None else tick
        return float(np.random.default_rng([self._seed(), int(stream), int(t)]).standard_normal())

    def gyro_on(self) -> bool:
        r = self.realism
        return r is not None and (
            r.gyro_bias_dps != 0 or r.gyro_scale != 1 or r.gyro_noise_dps != 0
        )

    def before_tick(self) -> None:
        if self._last_yaw is None and self.gyro_on():
            self._last_yaw = self.hub.true_yaw()

    def after_tick(self) -> None:
        """Add this tick's gyro error to the yaw error."""
        if not self.gyro_on():
            return
        r = self.realism
        yaw = self.hub.true_yaw()
        last = yaw if self._last_yaw is None else self._last_yaw
        self._last_yaw = yaw
        turned = (yaw - last + 180.0) % 360.0 - 180.0
        rate = r.gyro_bias_dps
        if r.gyro_noise_dps:
            rate += r.gyro_noise_dps * self.normal(0)
        self.yaw_error += (r.gyro_scale - 1.0) * turned + rate * TICK

    def rates(self, true_rates: np.ndarray) -> np.ndarray:
        """(roll, pitch, yaw) rates (deg/s) as the gyro reads them."""
        r = self.realism
        if r is None or not self.gyro_on():
            return true_rates
        out = np.asarray(true_rates, float) * r.gyro_scale
        out[2] += r.gyro_bias_dps
        if r.gyro_noise_dps:
            out += r.gyro_noise_dps * np.array([self.normal(1), self.normal(2), self.normal(0)])
        return out

    def read(self, sensor: Sensor, what: str):
        """A sensor reading from the environment with the errors added."""
        env, r = self.hub.env, self.realism
        if r is None or what not in ("reflection", "distance"):
            return env.read(self.hub, sensor, what)
        k = PORTS.index(sensor.port) if sensor.port in PORTS else 0
        if what == "reflection":
            v = env.read(self.hub, sensor, what)
            if r.light_offset == 0 and r.reflection_noise == 0:
                return v
            x = float(v) + r.light_offset
            if r.reflection_noise:
                x += r.reflection_noise * self.normal(10 + k)
            return int(min(100, max(0, round(x))))
        if r.distance_bias_mm == 0 and r.distance_noise_mm == 0:
            return env.read(self.hub, sensor, what)
        d = env.read(self.hub, sensor, "distance_mm")
        if d is None or d < 0:
            return -1
        x = float(d) + r.distance_bias_mm
        if r.distance_noise_mm:
            x += r.distance_noise_mm * self.normal(20 + k)
        return -1 if x < 50 or x > 2000 else int(round(x))


@dataclass
class Trace:
    times: list[float] = field(default_factory=list)
    motors: dict[str, list[float]] = field(default_factory=dict)  # port -> positions
    poses: list[np.ndarray] = field(default_factory=list)  # world body poses, every frame
    pose_times: list[float] = field(default_factory=list)
    events: list[tuple[float, str]] = field(default_factory=list)


class VirtualHub:
    """seed: the seed of the sensor noise (``SensorModel``). None takes the world's seed."""

    def __init__(
        self,
        asm=None,
        world=None,
        environment=None,
        frame_every: float = 1 / 30,
        seed: int | None = None,
    ):
        self.asm = asm
        self.world = world
        self.env = environment
        self.time = 0.0
        self.ticks = 0
        self.sensor_model = SensorModel(self, seed)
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
        self.sensor_model.before_tick()
        for m in self.motors.values():
            m.tick(TICK)
        if self.world is not None and getattr(self.world, "dynamic", False):
            # Dynamics: the motion profile is the reference for each motor's controller,
            # and the encoders read what the simulated motor really did.
            # A braking motor has no reference, and the world shorts its leads instead.
            refs = {
                m.part_id: (m.position, m.velocity, True) if m.braking else (m.position, m.velocity)
                for m in self.motors.values()
            }
            self.world.step(TICK, refs)
            for m in self.motors.values():
                if m.part_id in getattr(self.world, "_act", {}):
                    m.measured, m.measured_speed = self.world.motor_angle(m.part_id)
                    if m.braking:
                        m.position, m.velocity = m.measured, m.measured_speed
                        if abs(m.measured_speed) < BRAKE_HOLD:
                            m.braking, m.velocity = False, 0.0
        elif self.world is not None:
            # The world turns each output by what its encoder moved this tick, so the model
            # and the encoder can't drift apart.
            inputs = {m.part_id: -(m.position - before[p]) / TICK for p, m in self.motors.items()}
            self.world.step(TICK, inputs)
        self.time += TICK
        self.ticks += 1
        self.sensor_model.after_tick()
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
            return self.sensor_model.read(s, what)
        return {
            "color": -1,
            "reflection": 0,
            "distance": -1,
            "force": 0,
            "pressed": False,
            "rgbi": (0, 0, 0, 0),
        }.get(what, 0)

    def _hub_part(self) -> str | None:
        if self.world is None or self.asm is None:
            return None
        hubs = [i.id for i in self.asm.placed() if i.part.kind == "hub"]
        return hubs[0] if hubs else None

    def _hub_rotation(self) -> np.ndarray | None:
        """The hub's rotation from how it was built, in LDraw axes, or None without a hub."""
        hub = self._hub_part()
        if hub is None:
            return None
        if hasattr(self.world, "hub_rotation"):
            # A field world measures against its tilted gravity, like the hub's own sensor.
            return self.world.hub_rotation(hub)
        return self.world.body_pose(hub)[:3, :3] @ np.linalg.inv(
            self.asm.instances[hub].matrix[:3, :3]
        )

    def true_yaw(self) -> float:
        """The hub's real yaw in degrees, without the gyro error or ``reset_yaw``."""
        r = self._hub_rotation()
        if r is None:
            return 0.0
        from robotbench.physics.world import tilt_angles

        return tilt_angles(r)[0]

    def tilt_angles(self) -> tuple[int, int, int]:
        """(yaw, pitch, roll) in decidegrees from the hub body's orientation, with the
        gyro's yaw error (``SensorModel``) added."""
        r = self._hub_rotation()
        if r is None:
            return (0, 0, 0)
        from robotbench.physics.world import tilt_angles

        yaw, pitch, roll = tilt_angles(r)
        # Wrapped into -180..180 on every read, as the hub reports it. After reset_yaw near
        # 180 degrees, an unwrapped reading ran past 180 and gyro turns ended early or ran on.
        yaw = (yaw - self.yaw_offset + self.sensor_model.yaw_error + 180.0) % 360.0 - 180.0
        return (int(round(yaw * 10)), int(round(pitch * 10)), int(round(roll * 10)))

    def angular_velocity(self) -> tuple[int, int, int]:
        """(x, y, z) rates in decidegrees per second: roll, pitch and yaw rate of the hub,
        with the signs of ``tilt_angles`` and the gyro's errors applied. A world without
        dynamics reads (0, 0, 0)."""
        r = self._hub_rotation()
        if r is None or not hasattr(self.world, "angular_velocity"):
            return (0, 0, 0)
        w = r.T @ self.world.angular_velocity(self._hub_part())  # in the hub's built axes
        # Yaw turns about LDraw +Y, pitch about +X and roll about +Z (tilt_angles).
        rates = self.sensor_model.rates(np.array([w[2], w[0], w[1]], float))
        return tuple(int(round(v * 10)) for v in rates)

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

    def shorts(self, motor: Motor) -> bool:
        """Whether a BRAKE stop shorts this motor's leads in the world, which needs dynamics
        and an actuator for the motor. Otherwise BRAKE slows the motor along its deceleration
        ramp."""
        w = self.world
        return bool(getattr(w, "dynamic", False)) and motor.part_id in getattr(w, "_act", {})

    def settle(self, seconds: float = 0.3) -> None:
        """Keep ticking so motors finish slowing down after the program ends."""
        for _ in range(int(round(seconds / TICK))):
            self.tick()
