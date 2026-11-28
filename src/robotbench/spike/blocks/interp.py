"""Run word-block programs on the virtual hub.

Every hat block starts a thread. Threads are Python generators that yield hub waits
(``Sleep``, ``Until``, motor completion), and the interpreter steps them cooperatively in
Scratch order: a thread runs until it waits, a loop yields once per pass, and the hub then
advances one 10 ms tick. Event hats other than "when program starts" fire on the rising
edge of their condition, checked every tick.

Speeds in percent map to each motor's top speed (1050, 1110 or 660 deg/s). Movement blocks
use the movement pair, with the left motor turning counterclockwise for forward.
"""

from __future__ import annotations

import math
import operator
import random
from collections.abc import Generator
from dataclasses import dataclass, field
from typing import Any

from robotbench.spike.blocks.model import PROC_ARG, PROC_CALL, PROC_DEF, Block, Program, Var
from robotbench.spike.hub import BRAKE, Gather, Sleep, Until, VirtualHub, Wait, sync


class BlockError(RuntimeError):
    def __init__(self, block: Block, where: str, message: str):
        super().__init__(f"{where}: {message} ({block.op})")
        self.block = block
        self.where = where


class _StopAll(Exception):
    pass


class _StopThis(Exception):
    pass


class _NextTick(Wait):
    def __init__(self, hub: VirtualHub):
        self.hub = hub
        self.t = hub.time

    def done(self) -> bool:
        return self.hub.time > self.t + 1e-9


@dataclass
class _Thread:
    gen: Generator
    wait: Wait | None = None
    hat: Block | None = None
    frames: list[dict] = field(default_factory=list)  # My Block input values, innermost last


@dataclass
class Interpreter:
    prog: Program
    hub: VirtualHub
    pair: tuple[str, str] = ("A", "B")
    move_speed: float = 50.0
    motor_speed: dict[str, float] = field(default_factory=dict)
    cm_per_rotation: float = 17.5
    # More Motors and More Movement settings: stop mode (0 coast, 1 brake, 2 hold) and
    # acceleration (deg/s^2 up, down) per motor and for the movement pair.
    motor_stop: dict[str, int] = field(default_factory=dict)
    motor_accel: dict[str, tuple[float, float]] = field(default_factory=dict)
    move_stop: int | None = None
    move_accel: tuple[float, float] | None = None
    rel_zero: dict[str, float] = field(default_factory=dict)  # encoder angle at relative 0
    variables: dict[str, Any] = field(default_factory=dict)
    timer_start: float = 0.0
    threads: list[_Thread] = field(default_factory=list)
    rng: random.Random = field(default_factory=lambda: random.Random(0))

    def __post_init__(self):
        self.variables = dict(self.prog.variables)
        self._edge: dict[int, bool] = {}
        self._cur: _Thread | None = None

    # --- running -----------------------------------------------------------------------

    def run(self, seconds: float = 60.0) -> None:
        for k, st in enumerate(self.prog.stacks):
            if st and st[0].op == "flipperevents_whenProgramStarts":
                self._spawn(st, k)
        end = self.hub.time + seconds
        while self.hub.time < end - 1e-9:
            self._fire_events()
            if not self.threads and not self._has_event_hats():
                break
            try:
                for t in list(self.threads):
                    self._step(t)
            except _StopAll:
                self.threads.clear()
                for m in self.hub.motors.values():
                    m.stop()
                break
            self.hub.tick()
        if self.threads:
            self.hub.trace.events.append((self.hub.time, "time limit reached"))

    def _has_event_hats(self) -> bool:
        return any(
            st
            and st[0].op not in ("flipperevents_whenProgramStarts", "event_whenbroadcastreceived")
            and st[0].spec is not None
            and st[0].spec.kind == "hat"
            for st in self.prog.stacks
        )

    def _spawn(self, stack: list[Block], k: int) -> None:
        if any(t.hat is stack[0] for t in self.threads):
            return
        self.threads.append(_Thread(self._run_stack(stack[1:], f"stack {k + 1}"), None, stack[0]))

    def _run_stack(self, blocks, where):
        try:
            yield from self._exec(blocks, where)
        except _StopThis:
            return

    def _step(self, t: _Thread) -> None:
        self._cur = t
        while t.wait is None or t.wait.done():
            try:
                t.wait = next(t.gen)
            except StopIteration:
                self.threads.remove(t)
                return

    def _fire_events(self) -> None:
        for k, st in enumerate(self.prog.stacks):
            if not st:
                continue
            hat = st[0]
            if hat.op in ("flipperevents_whenProgramStarts", "event_whenbroadcastreceived"):
                continue
            if hat.spec is None or hat.spec.kind != "hat":
                continue
            now = bool(self._hat_condition(hat, f"stack {k + 1}"))
            if now and not self._edge.get(k, False):
                self._spawn(st, k)
            self._edge[k] = now

    def _hat_condition(self, hat: Block, where: str) -> bool:
        a = hat.args
        op = hat.op
        if op == "flipperevents_whenColor":
            return str(self.hub.read(_port(a["PORT"]), "color")) == str(a["OPTION"])
        if op == "flipperevents_whenDistance":
            return self._compare_distance(a, where, hat)
        if op == "flipperevents_whenPressed":
            return self._force_state(a["PORT"], a["OPTION"])
        if op == "flipperevents_whenCondition":
            return bool(self.eval(a.get("CONDITION"), where))
        if op == "flipperevents_whenButton":
            down = str(a.get("BUTTON", "left")) in getattr(self.hub, "buttons", ())
            return not down if a.get("EVENT") == "released" else down
        if op == "flipperevents_whenTimer":
            return self.hub.time - self.timer_start > float(self.eval(a["VALUE"], where))
        return False

    # --- statements --------------------------------------------------------------------

    def _exec(self, blocks: list[Block], where: str):
        for i, b in enumerate(blocks):
            yield from self._block(b, f"{where}, block {i + 1}")

    def _block(self, b: Block, where: str):
        a = b.args
        op = b.op
        h = self.hub
        ev = self.eval
        if op == "control_wait":
            yield Sleep(h, max(0.0, float(ev(a["DURATION"], where))))
        elif op == "control_repeat":
            for _ in range(int(round(float(ev(a["TIMES"], where))))):
                yield from self._exec(a.get("SUBSTACK") or [], where)
                yield _NextTick(h)
        elif op == "control_forever":
            while True:
                yield from self._exec(a.get("SUBSTACK") or [], where)
                yield _NextTick(h)
        elif op == "control_if":
            if _truth(ev(a.get("CONDITION"), where)):
                yield from self._exec(a.get("SUBSTACK") or [], where)
        elif op == "control_if_else":
            branch = "SUBSTACK" if _truth(ev(a.get("CONDITION"), where)) else "SUBSTACK2"
            yield from self._exec(a.get(branch) or [], where)
        elif op == "control_wait_until":
            yield Until(lambda: _truth(ev(a.get("CONDITION"), where)), h)
        elif op == "control_repeat_until":
            while not _truth(ev(a.get("CONDITION"), where)):
                yield from self._exec(a.get("SUBSTACK") or [], where)
                yield _NextTick(h)
        elif op == "flippercontrol_stop":
            opt = a.get("STOP_OPTION", "all")
            if opt in ("all", "program"):
                raise _StopAll
            if opt == "this stack":
                raise _StopThis
            me = [t for t in self.threads if t.gen.gi_running]
            self.threads[:] = me
        elif op == "data_setvariableto":
            self.variables[_vname(a["VARIABLE"])] = ev(a["VALUE"], where)
        elif op == "data_changevariableby":
            n = _vname(a["VARIABLE"])
            self.variables[n] = _num(self.variables.get(n, 0)) + _num(ev(a["VALUE"], where))
        elif op in ("event_broadcast", "event_broadcastandwait"):
            name = _vname(a["BROADCAST_INPUT"])
            started = []
            for k, st in enumerate(self.prog.stacks):
                if (
                    st
                    and st[0].op == "event_whenbroadcastreceived"
                    and _vname(st[0].args.get("BROADCAST_OPTION")) == name
                ):
                    self.threads = [t for t in self.threads if t.hat is not st[0]]
                    self._spawn(st, k)
                    started.append(st[0])
            if op == "event_broadcastandwait" and started:
                yield Until(lambda: not any(t.hat in started for t in self.threads), h)
        elif op.startswith("flippermove") or op.startswith("flippermoremove"):
            yield from self._move(b, where)
        elif op.startswith("flippermotor") or op.startswith("flippermoremotor"):
            yield from self._motor(b, where)
        elif op.startswith("flipperlight"):
            if op == "flipperlight_lightDisplayImageOnForTime":
                h.trace.events.append((h.time, f"light {a.get('MATRIX')}"))
                yield Sleep(h, float(ev(a["VALUE"], where)))
            elif op == "flipperlight_lightDisplayText":
                h.trace.events.append((h.time, f"write {ev(a['TEXT'], where)}"))
            else:
                h.trace.events.append((h.time, op.split("_", 1)[1]))
        elif op.startswith("flippersound"):
            if op == "flippersound_beepForTime":
                h.trace.events.append((h.time, f"beep {ev(a['NOTE'], where)}"))
                yield Sleep(h, float(ev(a["DURATION"], where)))
            elif op == "flippersound_beep":
                h.trace.events.append((h.time, f"beep {ev(a['NOTE'], where)}"))
        elif op == PROC_CALL:
            proccode = a.get("PROCCODE", "")
            body = next(
                (
                    st
                    for st in self.prog.stacks
                    if st and st[0].op == PROC_DEF and st[0].args.get("PROCCODE") == proccode
                ),
                None,
            )
            if body is None:
                raise BlockError(b, where, f"no My Block named {proccode.split(' %')[0]!r}")
            names = body[0].args.get("ARGNAMES", [])
            values = [ev(v, where) for v in a.get("ARGS", [])]
            frames = self._cur.frames
            frames.append(dict(zip(names, values, strict=False)))
            try:
                yield from self._exec(body[1:], f"{where} > {proccode.split(' %')[0]}")
            finally:
                frames.pop()
        elif op == "flippersensors_resetYaw":
            h.yaw_offset += h.tilt_angles()[0] / 10.0
        elif op == "flippersensors_resetTimer":
            self.timer_start = h.time
        elif b.spec is not None and b.spec.kind in ("reporter", "boolean"):
            ev(b, where)
        else:
            raise BlockError(b, where, "this block doesn't work in the app yet")

    # --- motors and movement -----------------------------------------------------------

    def _dps(self, port: str, pct: float) -> float:
        m = self.hub.motor(port)
        return max(-100.0, min(100.0, pct)) / 100.0 * m.max_speed

    def _motor(self, b: Block, where: str):
        a, ev, h = b.args, self.eval, self.hub
        op = b.op
        ports = [p for p in str(ev(a.get("PORT", "A"), where)) if p in "ABCDEF"]
        sign = 1.0 if str(a.get("DIRECTION", "clockwise")) == "clockwise" else -1.0
        if op == "flippermotor_motorSetSpeed":
            for p in ports:
                self.motor_speed[p] = float(ev(a["SPEED"], where))
            return
        if op == "flippermoremotor_motorSetStopMethod":
            for p in ports:
                self.motor_stop[p] = int(a.get("STOP", 1))
            return
        if op == "flippermoremotor_motorSetAcceleration":
            for p in ports:
                self.motor_accel[p] = _accel(ev(a["ACCELERATION"], where))
            return
        if op == "flippermoremotor_motorSetDegreeCounted":
            value = float(ev(a["VALUE"], where))
            for p in ports:
                self.rel_zero[p] = h.motor(p).encoder - value
            return
        if op == "flippermotor_motorStop":
            for p in ports:
                h.motor(p).stop(self.motor_stop.get(p, BRAKE))
            return
        if op == "flippermotor_motorStartDirection":
            for p in ports:
                up, _ = self._macc(p)
                h.motor(p).run(sign * self._dps(p, self.motor_speed.get(p, 75.0)), up)
            return
        if op == "flippermotor_motorTurnForDirection":
            value = float(ev(a["VALUE"], where))
            unit = a.get("UNIT", "rotations")
            waits = []
            for p in ports:
                speed = self._dps(p, self.motor_speed.get(p, 75.0))
                m = h.motor(p)
                kw = dict(
                    stop=self.motor_stop.get(p, BRAKE),
                    accel=self._macc(p)[0],
                    decel=self._macc(p)[1],
                )
                if unit == "seconds":
                    waits.append(m.run_for_time(value * 1000, sign * speed, **kw))
                else:
                    deg = value * 360.0 if unit == "rotations" else value
                    waits.append(m.run_for_degrees(sign * deg, abs(speed), **kw))
            yield Gather(waits)
            return
        ev(b, where)

    def _pair_motors(self):
        return self.hub.motor(self.pair[0]), self.hub.motor(self.pair[1])

    def _macc(self, port: str) -> tuple[float | None, float | None]:
        return self.motor_accel.get(port, (None, None))

    def _move_kw(self) -> dict:
        up, down = self.move_accel or (None, None)
        return {
            "stop": BRAKE if self.move_stop is None else self.move_stop,
            "accel": up,
            "decel": down,
        }

    def _move_for(self, vl: float, vr: float, value: float, unit: str):
        """Run the pair with wheel speeds vl, vr (deg/s, forward positive) for a distance."""
        lm, rm = self._pair_motors()
        kw = self._move_kw()
        if unit == "seconds":
            return Gather(
                [
                    lm.run_for_time(value * 1000, -vl, **kw),
                    rm.run_for_time(value * 1000, vr, **kw),
                ]
            )
        if unit == "cm":
            deg = value / self.cm_per_rotation * 360.0
        elif unit == "inches":
            deg = value * 2.54 / self.cm_per_rotation * 360.0
        elif unit == "rotations":
            deg = value * 360.0
        else:
            deg = value
        fast = max(abs(vl), abs(vr), 1e-9)
        dl, dr = deg * vl / fast, deg * vr / fast
        waits = [
            lm.run_for_degrees(-dl, abs(vl) or 1e-9, **kw),
            rm.run_for_degrees(dr, abs(vr) or 1e-9, **kw),
        ]
        sync(lm, rm)
        return Gather(waits)

    def _move(self, b: Block, where: str):
        from robotbench.spike.stubs.motor_pair import _split

        a, ev = b.args, self.eval
        op = b.op
        if op == "flippermove_setMovementPair":
            p = str(ev(a["PAIR"], where)).replace("+", "")
            self.pair = (p[0], p[1])
            return
        if op == "flippermove_movementSpeed":
            self.move_speed = float(ev(a["SPEED"], where))
            return
        if op == "flippermoremove_movementSetStopMethod":
            self.move_stop = int(a.get("STOP", 1))
            return
        if op == "flippermoremove_movementSetAcceleration":
            self.move_accel = _accel(ev(a["ACCELERATION"], where))
            return
        if op == "flippermove_setDistance":
            d = float(ev(a["DISTANCE"], where))
            self.cm_per_rotation = d * 2.54 if a.get("UNIT") == "inches" else d
            return
        lm, rm = self._pair_motors()
        v = self._dps(self.pair[0], self.move_speed)
        up = self._move_kw()["accel"]
        if op == "flippermove_stopMove":
            lm.stop(self._move_kw()["stop"])
            rm.stop(self._move_kw()["stop"])
            return
        if op == "flippermoremove_startDualSpeed":
            lm.run(-self._dps(self.pair[0], float(ev(a["LEFT"], where))), up)
            rm.run(self._dps(self.pair[1], float(ev(a["RIGHT"], where))), up)
            return
        if op in ("flippermove_move", "flippermove_startMove"):
            sign = 1.0 if str(a.get("DIRECTION", "forward")) == "forward" else -1.0
            vl = vr = sign * v
        else:
            vl, vr = _split(float(ev(a["STEERING"], where)), v)
        if op in ("flippermove_startMove", "flippermove_startSteer"):
            lm.run(-vl, up)
            rm.run(vr, up)
            return
        value = float(ev(a["VALUE"], where))
        if value < 0:
            vl, vr, value = -vl, -vr, -value
        yield self._move_for(vl, vr, value, a.get("UNIT", "rotations"))

    # --- expressions -------------------------------------------------------------------

    def eval(self, v, where: str = ""):
        if isinstance(v, Var):
            return self.variables.get(v.name, 0)
        if not isinstance(v, Block):
            return v
        a, op, h = v.args, v.op, self.hub
        ev = self.eval
        if op == "data_variable":
            return self.variables.get(_vname(a["VARIABLE"]), 0)
        if op in (PROC_ARG, "argument_reporter_boolean"):
            frames = self._cur.frames if self._cur else []
            return frames[-1].get(a.get("VALUE"), 0) if frames else 0
        if op in _BINARY:
            return _BINARY[op](_num(ev(a["NUM1"], where)), _num(ev(a["NUM2"], where)))
        if op == "operator_random":
            lo, hi = _num(ev(a["FROM"], where)), _num(ev(a["TO"], where))
            if float(lo).is_integer() and float(hi).is_integer():
                return self.rng.randint(int(min(lo, hi)), int(max(lo, hi)))
            return self.rng.uniform(lo, hi)
        if op in ("operator_gt", "operator_lt", "operator_equals"):
            x, y = ev(a["OPERAND1"], where), ev(a["OPERAND2"], where)
            try:
                x, y = float(x), float(y)
            except (TypeError, ValueError):
                x, y = str(x).lower(), str(y).lower()
            return {"operator_gt": x > y, "operator_lt": x < y, "operator_equals": x == y}[op]
        if op == "operator_and":
            return _truth(ev(a.get("OPERAND1"), where)) and _truth(ev(a.get("OPERAND2"), where))
        if op == "operator_or":
            return _truth(ev(a.get("OPERAND1"), where)) or _truth(ev(a.get("OPERAND2"), where))
        if op == "operator_not":
            return not _truth(ev(a.get("OPERAND"), where))
        if op == "operator_join":
            return f"{ev(a['STRING1'], where)}{ev(a['STRING2'], where)}"
        if op == "operator_round":
            return round(_num(ev(a["NUM"], where)))
        if op == "operator_mathop":
            return _mathop(a["OPERATOR"], _num(ev(a["NUM"], where)))
        if op == "flippersensors_isColor":
            return str(h.read(_port(ev(a["PORT"], where)), "color")) == str(ev(a["VALUE"], where))
        if op == "flippersensors_color":
            return h.read(_port(ev(a["PORT"], where)), "color")
        if op == "flippersensors_reflectivity":
            return h.read(_port(ev(a["PORT"], where)), "reflection")
        if op == "flippersensors_isReflectivity":
            r = h.read(_port(ev(a["PORT"], where)), "reflection")
            return _cmp(a["COMPARATOR"], r, _num(ev(a["VALUE"], where)))
        if op == "flippersensors_isDistance":
            return self._compare_distance(a, where, v)
        if op == "flippersensors_distance":
            return self._distance(ev(a["PORT"], where), a.get("UNIT", "cm"))
        if op == "flippersensors_isPressed":
            return self._force_state(ev(a["PORT"], where), a.get("OPTION", "pressed"))
        if op == "flippersensors_force":
            f = h.read(_port(ev(a["PORT"], where)), "force")
            return f / 10.0 if a.get("UNIT") == "newton" else f
        if op == "flippersensors_buttonIsPressed":
            down = str(a.get("BUTTON", "left")) in getattr(h, "buttons", ())
            return not down if a.get("EVENT") == "released" else down
        if op == "flippersensors_orientationAxis":
            yaw, pitch, roll = h.tilt_angles()
            return {"yaw": yaw, "pitch": pitch, "roll": roll}[a.get("AXIS", "pitch")] / 10.0
        if op == "flippersensors_timer":
            return round(h.time - self.timer_start, 3)
        if op == "flippermotor_absolutePosition":
            return h.motor(_port(ev(a["PORT"], where))).absolute
        if op == "flippermoremotor_position":
            port = _port(ev(a["PORT"], where))
            m = h.motor(port)
            return int(round(m.encoder - self.rel_zero.get(port, m.encoder - m.position)))
        if op == "flippermotor_speed":
            m = h.motor(_port(ev(a["PORT"], where)))
            return int(round(m.velocity / m.max_speed * 100))
        raise BlockError(v, where, "this block doesn't work in the app yet")

    def _distance(self, port, unit: str):
        mm = self.hub.read(_port(port), "distance")
        if mm is None or mm < 0:
            return None
        if unit == "cm":
            return round(mm / 10.0, 1)
        if unit == "inches":
            return round(mm / 25.4, 1)
        return round(min(100.0, mm / 2000.0 * 100.0))

    def _compare_distance(self, a, where, b) -> bool:
        d = self._distance(self.eval(a["PORT"], where), a.get("UNIT", "cm"))
        if d is None:
            return False
        return _cmp(a.get("COMPARATOR", "<"), d, _num(self.eval(a["VALUE"], where)))

    def _force_state(self, port, option: str) -> bool:
        f = self.hub.read(_port(port), "force")
        if option == "released":
            return f < 5
        if option == "hardpressed":
            return f >= 80
        return f >= 5


_BINARY = {
    "operator_add": operator.add,
    "operator_subtract": operator.sub,
    "operator_multiply": operator.mul,
    "operator_divide": lambda x, y: x / y if y else (math.inf if x else math.nan),
    "operator_mod": lambda x, y: x % y if y else math.nan,
}


def _mathop(name: str, x: float) -> float:
    f = {
        "abs": abs,
        "floor": math.floor,
        "ceiling": math.ceil,
        "sqrt": math.sqrt,
        "sin": lambda v: math.sin(math.radians(v)),
        "cos": lambda v: math.cos(math.radians(v)),
        "tan": lambda v: math.tan(math.radians(v)),
        "asin": lambda v: math.degrees(math.asin(v)),
        "acos": lambda v: math.degrees(math.acos(v)),
        "atan": lambda v: math.degrees(math.atan(v)),
        "ln": math.log,
        "log": math.log10,
        "e ^": math.exp,
        "10 ^": lambda v: 10**v,
    }[name]
    return f(x)


def _cmp(c: str, x, y) -> bool:
    return {"<": x < y, ">": x > y, "=": x == y}[c]


def _num(v) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return 0.0
    return f


def _truth(v) -> bool:
    if isinstance(v, str):
        return v.lower() not in ("", "0", "false")
    return bool(v)


def _vname(v) -> str:
    return v.name if isinstance(v, Var) else str(v)


def _accel(v) -> tuple[float, float]:
    """The acceleration menu value, "3000 3000" (deg/s^2 speeding up, slowing down)."""
    parts = [float(x) for x in str(v).split()] or [1000.0]
    return parts[0], parts[-1]


def _port(p) -> str:
    s = str(p)
    return s[0] if s else "A"


def run_program(
    prog: Program, hub: VirtualHub, seconds: float = 60.0, settle: float = 0.3
) -> Interpreter:
    hub.activate()
    it = Interpreter(prog, hub)
    it.run(seconds)
    hub.settle(settle)
    return it
