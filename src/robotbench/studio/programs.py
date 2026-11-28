"""Programs in a studio project: word-block programs as .llsp3 and Python programs as .py.

Block programs are saved as SPIKE App .llsp3 files, so the SPIKE App opens them without an
export step. Python programs are plain .py files, and "Export for SPIKE app" wraps one in a
Python .llsp3. ``to_python`` writes the SPIKE 3 Python that matches a block program, for
"Show as Python".
"""

from __future__ import annotations

import io
import json
import keyword
import re
import zipfile
from datetime import UTC, datetime
from pathlib import Path

from robotbench.spike.blocks.model import Block, Program, Var, python_source, read_llsp3
from robotbench.spike.blocks.spec import BLOCKS, COLOR_BY_CODE

PROGRAMS = "programs"
KINDS = {".llsp3": "blocks", ".py": "python"}

NEW_PYTHON = """from hub import port
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=300)


runloop.run(main())
"""


class ProgramError(Exception):
    """A problem with a program file, with a message the app shows as it is."""


def examples_dir() -> Path:
    return Path(__file__).resolve().parents[3] / "examples" / "programs"


def kind_of(name: str) -> str | None:
    return KINDS.get(Path(name).suffix.lower())


def list_programs(root: Path) -> list[dict]:
    folder = root / PROGRAMS
    out = []
    if folder.is_dir():
        for p in sorted(folder.iterdir(), key=lambda q: q.name.lower()):
            k = kind_of(p.name)
            if p.is_file() and k:
                out.append({"name": p.name, "kind": k})
    return out


def list_examples() -> list[dict]:
    d = examples_dir()
    if not d.is_dir():
        return []
    return [
        {"name": p.name, "kind": kind_of(p.name), "label": EXAMPLE_LABELS.get(p.name, _label(p))}
        for p in sorted(d.iterdir())
        if p.is_file() and kind_of(p.name)
    ]


# What the More menu calls each example program.
EXAMPLE_LABELS = {
    "adb-line-follow.py": "Follow a line (Advanced Driving Base)",
    "line-follow.py": "Follow a line",
    "turn-360.py": "Turn all the way around",
}


def _label(p: Path) -> str:
    words = p.stem.replace("-", " ").replace("_", " ").strip()
    return words[:1].upper() + words[1:]


def program_path(root: Path, name: str) -> Path:
    """A program file inside the project's programs folder. Refuses other paths."""
    name = str(name)
    if not name or "/" in name or "\\" in name or name.startswith(".") or not kind_of(name):
        raise ProgramError(f"'{name}' isn't a program name. Use a name ending in .py or .llsp3.")
    return root / PROGRAMS / name


def free_name(root: Path, stem: str, suffix: str) -> str:
    stem = re.sub(r'[<>:"/\\|?*]', "", stem).strip() or "Program"
    name = f"{stem}{suffix}"
    n = 2
    while (root / PROGRAMS / name).exists():
        name = f"{stem} {n}{suffix}"
        n += 1
    return name


def read_program(root: Path, name: str) -> dict:
    """``{name, kind, text}`` for Python, ``{name, kind, workspace}`` for blocks."""
    from robotbench.spike.editor import to_blockly

    p = program_path(root, name)
    if not p.exists():
        raise ProgramError(f"{name} isn't in the programs folder.")
    if kind_of(name) == "python":
        return {"name": name, "kind": "python", "text": p.read_text(encoding="utf-8")}
    src = python_source(p)
    if src is not None:
        return {"name": name, "kind": "python", "text": src, "llsp3": True}
    return {"name": name, "kind": "blocks", "workspace": to_blockly(read_llsp3(p))}


def write_program(root: Path, name: str, text: str | None = None, workspace=None) -> Path:
    """Write a program through a temporary file, so a crash never leaves half a file."""
    from robotbench.spike.blocks.model import write_llsp3
    from robotbench.spike.editor import from_blockly

    p = program_path(root, name)
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_name(p.name + ".saving")
    if kind_of(name) == "python":
        tmp.write_text(text or "", encoding="utf-8")
    else:
        prog = from_blockly(workspace or {})
        prog.name = Path(name).stem
        write_llsp3(prog, tmp)
    tmp.replace(p)
    return p


def python_llsp3(source: str, name: str) -> bytes:
    """A SPIKE App Python project holding ``source``."""
    now = datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")
    body = json.dumps({"main": source})
    manifest = {
        "type": "python",
        "autoDelete": False,
        "created": now,
        "id": "technikpy001",
        "lastsaved": now,
        "size": len(body),
        "name": name,
        "slotIndex": 0,
        "workspaceX": 0,
        "workspaceY": 0,
        "zoomLevel": 0.5,
        "showAllBlocks": False,
        "version": 38,
        "hardware": {},
        "state": {"canvasDrawerOpen": True},
        "extraFiles": [],
    }
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("manifest.json", json.dumps(manifest))
        z.writestr("projectbody.json", body)
        z.writestr("icon.svg", '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 60 60"/>')
    return buf.getvalue()


def export_llsp3(root: Path, name: str) -> tuple[bytes, str]:
    """The bytes of a .llsp3 for the SPIKE App, and its file name."""
    p = program_path(root, name)
    stem = Path(name).stem
    if kind_of(name) == "python":
        return python_llsp3(p.read_text(encoding="utf-8"), stem), f"{stem}.llsp3"
    return p.read_bytes(), p.name


def import_llsp3(root: Path, filename: str, data: bytes) -> str:
    """Save an uploaded .llsp3 in the programs folder and return the program's name. A
    SPIKE Python project becomes a .py file."""
    stem = Path(filename).stem or "Imported"
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            names = z.namelist()
            if "projectbody.json" in names:
                src = json.loads(z.read("projectbody.json")).get("main", "")
                name = free_name(root, stem, ".py")
                write_program(root, name, text=src)
                return name
            if "scratch.sb3" not in names:
                raise ProgramError(f"{filename} isn't a SPIKE App program.")
    except zipfile.BadZipFile as e:
        raise ProgramError(f"{filename} isn't a SPIKE App program.") from e
    name = free_name(root, stem, ".llsp3")
    p = program_path(root, name)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(data)
    try:
        read_llsp3(p)
    except Exception as e:
        p.unlink()
        raise ProgramError(f"{filename} can't be read: {e}") from e
    return name


def check_python(source: str, filename: str = "program.py") -> dict | None:
    """``{line, message}`` for a syntax error, or None."""
    try:
        compile(source, filename, "exec")
    except SyntaxError as e:
        msg = e.msg[0].upper() + e.msg[1:] if e.msg else "Syntax error"
        return {"line": e.lineno or 1, "message": f"Line {e.lineno}, {msg.lower()}"}
    return None


# --- Blockly toolbox with the app's category names ---------------------------------------------

CATEGORIES = [
    ("Motors", "#2f8fd8", ("motors",)),
    ("Driving", "#d6589f", ("movement",)),
    ("Lights and sound", "#7b5cd6", ("light", "sound")),
    ("Sensors", "#1e9bc2", ("sensors",)),
    ("Start and wait", "#e6a500", ("events",)),
    ("Repeat and decide", "#e08a00", ("control",)),
    ("Math", "#3fa34d", ("operators",)),
]
WAIT_BLOCKS = {"control_wait", "control_wait_until"}


def toolbox() -> dict:
    """The Blockly toolbox, grouped under the category names in the UX spec."""
    from robotbench.spike.editor import toolbox as base

    items: dict[str, dict] = {}
    for cat in base()["contents"]:
        for it in cat.get("contents", []):
            items[it["type"]] = it
    contents = []
    for label, colour, cats in CATEGORIES:
        blocks = []
        for spec in BLOCKS:
            if spec.op == "data_variable" or spec.op not in items:
                continue
            in_cat = spec.cat in cats
            if label == "Start and wait":
                in_cat = in_cat or spec.op in WAIT_BLOCKS
            if label == "Repeat and decide":
                in_cat = in_cat and spec.op not in WAIT_BLOCKS
            if in_cat:
                blocks.append(items[spec.op])
        contents.append({"kind": "category", "name": label, "colour": colour, "contents": blocks})
    contents.append(
        {"kind": "category", "name": "Variables", "colour": "#e8632c", "custom": "VARIABLE"}
    )
    return {"kind": "categoryToolbox", "contents": contents}


# --- blocks to SPIKE 3 Python ----------------------------------------------------------------

_HEADER = """# The Python version of a block program, for reading. Speeds in percent are converted
# with 1050 deg/s at 100%, the large motor's top speed.
from hub import button, light, light_matrix, motion_sensor, port, sound
import color_sensor
import distance_sensor
import force_sensor
import motor
import motor_pair
import runloop
import time
"""
_MAX = 1050
_GLOBALS = ("move_speed", "cm_per_rotation", "timer_start", "move_stop", "move_accel")
_BUTTON = {"left": "button.LEFT", "right": "button.RIGHT"}


def _accel(v) -> tuple[int, int]:
    """The acceleration menu value, "3000 3000" (deg/s^2 speeding up, slowing down)."""
    parts = [int(float(x)) for x in str(v or "1000").split()] or [1000]
    return parts[0], parts[-1]


def _ident(name: str) -> str:
    s = re.sub(r"\W", "_", str(name)).strip("_") or "var"
    if s[0].isdigit():
        s = "v_" + s
    if keyword.iskeyword(s):
        s += "_"
    return s


class _Py:
    def __init__(self, prog: Program):
        self.prog = prog
        self.vars = {n: _ident(n) for n in prog.variables}
        self.lines: list[str] = []

    def var(self, v) -> str:
        name = v.name if isinstance(v, Var) else str(v)
        return self.vars.setdefault(name, _ident(name))

    # expressions
    def ex(self, v) -> str:
        if isinstance(v, Var):
            return self.var(v)
        if isinstance(v, Block):
            return self.reporter(v)
        if v is None or v == "":
            return "0"
        if isinstance(v, int | float):
            return repr(v)
        try:
            f = float(v)
            return repr(int(f)) if f.is_integer() else repr(f)
        except (TypeError, ValueError):
            return repr(str(v))

    def port(self, v) -> str:
        return f"port.{str(v)[:1] or 'A'}"

    def reporter(self, b: Block) -> str:  # noqa: C901 - one branch per block
        a, op, ex = b.args, b.op, self.ex
        binary = {
            "operator_add": "+",
            "operator_subtract": "-",
            "operator_multiply": "*",
            "operator_divide": "/",
            "operator_mod": "%",
            "operator_gt": ">",
            "operator_lt": "<",
            "operator_equals": "==",
        }
        if op in binary:
            k1, k2 = ("NUM1", "NUM2") if "NUM1" in a else ("OPERAND1", "OPERAND2")
            return f"({ex(a.get(k1))} {binary[op]} {ex(a.get(k2))})"
        if op in ("operator_and", "operator_or"):
            word = op.split("_")[1]
            return f"({ex(a.get('OPERAND1'))} {word} {ex(a.get('OPERAND2'))})"
        if op == "operator_not":
            return f"(not {ex(a.get('OPERAND'))})"
        if op == "operator_join":
            return f"(str({ex(a.get('STRING1'))}) + str({ex(a.get('STRING2'))}))"
        if op == "operator_round":
            return f"round({ex(a.get('NUM'))})"
        if op == "operator_random":
            return f"random.randint({ex(a.get('FROM'))}, {ex(a.get('TO'))})"
        if op == "operator_mathop":
            f = {
                "abs": "abs({})",
                "floor": "math.floor({})",
                "ceiling": "math.ceil({})",
                "sqrt": "math.sqrt({})",
                "sin": "math.sin(math.radians({}))",
                "cos": "math.cos(math.radians({}))",
                "tan": "math.tan(math.radians({}))",
                "ln": "math.log({})",
                "log": "math.log10({})",
                "e ^": "math.exp({})",
                "10 ^": "10 ** {}",
            }.get(str(a.get("OPERATOR")), "{}")
            return f.format(ex(a.get("NUM")))
        if op == "data_variable":
            return self.var(a.get("VARIABLE"))
        if op == "flippersensors_color":
            return f"color_sensor.color({self.port(a.get('PORT'))})"
        if op == "flippersensors_isColor":
            return f"(color_sensor.color({self.port(a.get('PORT'))}) == {ex(a.get('VALUE'))})"
        if op == "flippersensors_reflectivity":
            return f"color_sensor.reflection({self.port(a.get('PORT'))})"
        if op == "flippersensors_isReflectivity":
            c = {"=": "=="}.get(str(a.get("COMPARATOR")), str(a.get("COMPARATOR")))
            return f"(color_sensor.reflection({self.port(a.get('PORT'))}) {c} {ex(a.get('VALUE'))})"
        if op == "flippersensors_distance":
            return self._distance(a)
        if op == "flippersensors_isDistance":
            c = {"=": "=="}.get(str(a.get("COMPARATOR")), str(a.get("COMPARATOR")))
            return f"({self._distance(a)} {c} {ex(a.get('VALUE'))})"
        if op == "flippersensors_isPressed":
            p = self.port(a.get("PORT"))
            opt = str(a.get("OPTION"))
            if opt == "released":
                return f"(not force_sensor.pressed({p}))"
            if opt == "hardpressed":
                return f"(force_sensor.force({p}) >= 80)"
            return f"force_sensor.pressed({p})"
        if op == "flippersensors_force":
            p = self.port(a.get("PORT"))
            if a.get("UNIT") == "newton":
                return f"(force_sensor.force({p}) / 10)"
            return f"force_sensor.force({p})"
        if op == "flippersensors_buttonIsPressed":
            pressed = f"button.pressed({_BUTTON.get(str(a.get('BUTTON')), 'button.LEFT')})"
            return f"(not {pressed})" if a.get("EVENT") == "released" else f"bool({pressed})"
        if op == "flippersensors_orientationAxis":
            i = {"yaw": 0, "pitch": 1, "roll": 2}.get(str(a.get("AXIS")), 1)
            return f"(motion_sensor.tilt_angles()[{i}] / 10)"
        if op == "flippersensors_timer":
            return "((time.ticks_ms() - timer_start) / 1000)"
        if op == "flippermotor_absolutePosition":
            return f"motor.absolute_position({self.port(a.get('PORT'))})"
        if op == "flippermotor_speed":
            return f"round(motor.velocity({self.port(a.get('PORT'))}) / {_MAX} * 100)"
        if op == "flippermoremotor_position":
            return f"motor.relative_position({self.port(a.get('PORT'))})"
        return f"0  # no Python form for {op}"

    def _distance(self, a) -> str:
        p = self.port(a.get("PORT"))
        unit = a.get("UNIT", "cm")
        if unit == "cm":
            return f"(distance_sensor.distance({p}) / 10)"
        if unit == "inches":
            return f"(distance_sensor.distance({p}) / 25.4)"
        return f"(distance_sensor.distance({p}) / 20)"

    # statements
    def emit(self, depth: int, text: str) -> None:
        self.lines.append("    " * depth + text)

    def body(self, blocks, depth: int) -> None:
        if not blocks:
            self.emit(depth, "pass")
            return
        for b in blocks:
            self.stmt(b, depth)

    def speed(self, pct: str) -> str:
        return f"int({pct} * {_MAX} / 100)"

    def _deg(self, value: str, unit: str) -> tuple[str, bool]:
        """(amount, is_time): degrees for rotations, degrees and cm, ms for seconds."""
        if unit == "seconds":
            return f"int({value} * 1000)", True
        if unit == "rotations":
            return f"int({value} * 360)", False
        if unit == "cm":
            return f"int({value} / cm_per_rotation * 360)", False
        if unit == "inches":
            return f"int({value} * 2.54 / cm_per_rotation * 360)", False
        return f"int({value})", False

    def stmt(self, b: Block, d: int) -> None:  # noqa: C901 - one branch per block
        a, op, ex, e = b.args, b.op, self.ex, self.emit
        pair = "motor_pair.PAIR_1"
        if op == "control_wait":
            e(d, f"await runloop.sleep_ms(int({ex(a.get('DURATION'))} * 1000))")
        elif op == "control_repeat":
            e(d, f"for _ in range(int({ex(a.get('TIMES'))})):")
            self.body(a.get("SUBSTACK"), d + 1)
            e(d + 1, "await runloop.sleep_ms(10)")
        elif op == "control_forever":
            e(d, "while True:")
            self.body(a.get("SUBSTACK"), d + 1)
            e(d + 1, "await runloop.sleep_ms(10)")
        elif op == "control_if":
            e(d, f"if {ex(a.get('CONDITION'))}:")
            self.body(a.get("SUBSTACK"), d + 1)
        elif op == "control_if_else":
            e(d, f"if {ex(a.get('CONDITION'))}:")
            self.body(a.get("SUBSTACK"), d + 1)
            e(d, "else:")
            self.body(a.get("SUBSTACK2"), d + 1)
        elif op == "control_wait_until":
            e(d, f"await runloop.until(lambda: {ex(a.get('CONDITION'))})")
        elif op == "control_repeat_until":
            e(d, f"while not {ex(a.get('CONDITION'))}:")
            self.body(a.get("SUBSTACK"), d + 1)
            e(d + 1, "await runloop.sleep_ms(10)")
        elif op == "flippercontrol_stop":
            e(d, "raise SystemExit" if a.get("STOP_OPTION", "all") == "all" else "return")
        elif op == "data_setvariableto":
            e(d, f"{self.var(a.get('VARIABLE'))} = {ex(a.get('VALUE'))}")
        elif op == "data_changevariableby":
            e(d, f"{self.var(a.get('VARIABLE'))} += {ex(a.get('VALUE'))}")
        elif op == "flippermove_setMovementPair":
            p = str(a.get("PAIR", "AB")).replace("+", "")
            e(d, f"motor_pair.pair({pair}, port.{p[0]}, port.{p[1:2] or 'B'})")
        elif op == "flippermove_movementSpeed":
            e(d, f"move_speed = {ex(a.get('SPEED'))}")
        elif op == "flippermove_setDistance":
            dist = ex(a.get("DISTANCE"))
            e(d, f"cm_per_rotation = {dist}" + (" * 2.54" if a.get("UNIT") == "inches" else ""))
        elif op == "flippermove_stopMove":
            e(d, f"motor_pair.stop({pair}, stop=move_stop)")
        elif op == "flippermoremove_movementSetStopMethod":
            e(d, f"move_stop = {int(a.get('STOP', 1))}")
        elif op == "flippermoremove_movementSetAcceleration":
            e(d, f"move_accel = {_accel(a.get('ACCELERATION'))[0]}")
        elif op == "flippermoremove_startDualSpeed":
            left, right = self.speed(ex(a.get("LEFT"))), self.speed(ex(a.get("RIGHT")))
            e(d, f"motor_pair.move_tank({pair}, {left}, {right}, acceleration=move_accel)")
        elif op in ("flippermove_move", "flippermove_steer"):
            steer = "0" if op == "flippermove_move" else ex(a.get("STEERING"))
            sign = "-" if str(a.get("DIRECTION", "forward")) == "back" else ""
            amount, timed = self._deg(ex(a.get("VALUE")), str(a.get("UNIT", "rotations")))
            vel = f"{sign}{self.speed('move_speed')}"
            if timed:
                e(
                    d,
                    f"await motor_pair.move_for_time({pair}, {amount}, {steer}, velocity={vel}, "
                    "stop=move_stop, acceleration=move_accel)",
                )
            else:
                e(
                    d,
                    f"await motor_pair.move_for_degrees({pair}, {amount}, {steer}, velocity={vel}, "
                    "stop=move_stop, acceleration=move_accel)",
                )
        elif op in ("flippermove_startMove", "flippermove_startSteer"):
            steer = "0" if op == "flippermove_startMove" else ex(a.get("STEERING"))
            sign = "-" if str(a.get("DIRECTION", "forward")) == "back" else ""
            vel = f"{sign}{self.speed('move_speed')}"
            e(d, f"motor_pair.move({pair}, {steer}, velocity={vel}, acceleration=move_accel)")
        elif op.startswith("flippermoremotor_"):
            for p in [c for c in str(a.get("PORT", "A")) if c in "ABCDEF"] or ["A"]:
                if op == "flippermoremotor_motorSetStopMethod":
                    e(d, f"motor_stop[{p!r}] = {int(a.get('STOP', 1))}")
                elif op == "flippermoremotor_motorSetAcceleration":
                    up, down = _accel(a.get("ACCELERATION"))
                    e(d, f"motor_accel[{p!r}] = ({up}, {down})")
                elif op == "flippermoremotor_motorSetDegreeCounted":
                    e(d, f"motor.reset_relative_position(port.{p}, int({ex(a.get('VALUE'))}))")
                else:
                    e(d, f"pass  # no Python form for {op}")
        elif op.startswith("flippermotor_"):
            ports = [c for c in str(a.get("PORT", "A")) if c in "ABCDEF"] or ["A"]
            sign = "-" if str(a.get("DIRECTION")) == "counterclockwise" else ""
            for p in ports:
                vel = f"{sign}{self.speed(f'motor_speed.get({p!r}, 75)')}"
                if op == "flippermotor_motorSetSpeed":
                    e(d, f"motor_speed[{p!r}] = {ex(a.get('SPEED'))}")
                elif op == "flippermotor_motorStop":
                    e(d, f"motor.stop(port.{p}, stop=motor_stop.get({p!r}, 1))")
                elif op == "flippermotor_motorStartDirection":
                    up = f"motor_accel.get({p!r}, (1000, 1000))[0]"
                    e(d, f"motor.run(port.{p}, {vel}, acceleration={up})")
                elif op == "flippermotor_motorTurnForDirection":
                    amount, timed = self._deg(ex(a.get("VALUE")), str(a.get("UNIT", "rotations")))
                    fn = "run_for_time" if timed else "run_for_degrees"
                    acc = f"motor_accel.get({p!r}, (1000, 1000))"
                    e(
                        d,
                        f"await motor.{fn}(port.{p}, {amount}, {vel}, "
                        f"stop=motor_stop.get({p!r}, 1), acceleration={acc}[0], "
                        f"deceleration={acc}[1])",
                    )
                else:
                    e(d, f"pass  # no Python form for {op}")
        elif op == "flipperlight_lightDisplayImageOnForTime":
            e(d, f"light_matrix.show({_image(a.get('MATRIX'))})")
            e(d, f"await runloop.sleep_ms(int({ex(a.get('VALUE'))} * 1000))")
            e(d, "light_matrix.clear()")
        elif op == "flipperlight_lightDisplayImageOn":
            e(d, f"light_matrix.show({_image(a.get('MATRIX'))})")
        elif op == "flipperlight_lightDisplayText":
            e(d, f"await light_matrix.write(str({ex(a.get('TEXT'))}))")
        elif op == "flipperlight_lightDisplayOff":
            e(d, "light_matrix.clear()")
        elif op == "flipperlight_centerButtonLight":
            name = COLOR_BY_CODE.get(str(a.get("COLOR")), "blue").upper()
            e(d, f"light.color(light.POWER, color.{name})")
        elif op == "flippersound_beepForTime":
            note, dur = ex(a.get("NOTE")), ex(a.get("DURATION"))
            e(d, f"await sound.beep(int(440 * 2 ** (({note} - 69) / 12)), int({dur} * 1000))")
        elif op == "flippersound_beep":
            e(d, f"sound.beep(int(440 * 2 ** (({ex(a.get('NOTE'))} - 69) / 12)), 60000)")
        elif op == "flippersound_stopSound":
            e(d, "sound.stop()")
        elif op == "flippersensors_resetYaw":
            e(d, "motion_sensor.reset_yaw(0)")
        elif op == "flippersensors_resetTimer":
            e(d, "timer_start = time.ticks_ms()")
        elif op in ("event_broadcast", "event_broadcastandwait"):
            msg = a.get("BROADCAST_INPUT")
            name = msg.name if isinstance(msg, Var) else str(msg)
            e(d, f"await on_{_ident(name)}()")
        else:
            e(d, f"pass  # no Python form for {op}")

    def hat_wait(self, hat: Block) -> str | None:
        a, op = hat.args, hat.op
        if op == "flipperevents_whenButton":
            pressed = f"button.pressed({_BUTTON.get(str(a.get('BUTTON')), 'button.LEFT')})"
            return f"not {pressed}" if a.get("EVENT") == "released" else pressed
        if op == "flipperevents_whenColor":
            return f"color_sensor.color({self.port(a.get('PORT'))}) == {self.ex(a.get('OPTION'))}"
        if op == "flipperevents_whenDistance":
            c = {"=": "=="}.get(str(a.get("COMPARATOR")), str(a.get("COMPARATOR")))
            return f"{self._distance(a)} {c} {self.ex(a.get('VALUE'))}"
        if op == "flipperevents_whenPressed":
            return self.reporter(Block("flippersensors_isPressed", dict(a)))
        if op == "flipperevents_whenCondition":
            return self.ex(a.get("CONDITION"))
        if op == "flipperevents_whenTimer":
            return f"(time.ticks_ms() - timer_start) / 1000 > {self.ex(a.get('VALUE'))}"
        return None

    def program(self) -> str:
        funcs: list[str] = []
        starts: list[str] = []
        names = set()
        for k, stack in enumerate(self.prog.stacks):
            if not stack:
                continue
            hat = stack[0]
            if hat.op == "event_whenbroadcastreceived":
                msg = hat.args.get("BROADCAST_OPTION")
                fname = "on_" + _ident(msg.name if isinstance(msg, Var) else str(msg))
            elif hat.spec is not None and hat.spec.kind == "hat":
                fname = "main" if hat.op == "flipperevents_whenProgramStarts" else f"stack_{k + 1}"
                starts.append(fname)
            else:
                continue  # a loose stack with no hat never runs
            while fname in names:
                fname += "_"
            if starts and starts[-1].rstrip("_") == fname.rstrip("_"):
                starts[-1] = fname
            names.add(fname)
            self.lines.append("")
            self.lines.append("")
            self.emit(0, f"async def {fname}():")
            self.emit(1, f"global {', '.join([*_GLOBALS, *self.vars.values()])}")
            wait = self.hat_wait(hat)
            if wait is not None:
                self.emit(1, f"await runloop.until(lambda: {wait})")
            self.body(stack[1:], 1)
            funcs.append(fname)
        head = [_HEADER.rstrip(), "import color", "import math", "import random", ""]
        head.append("move_speed = 50")
        head.append("cm_per_rotation = 17.5")
        head.append("motor_speed = {}")
        head.append("motor_stop = {}  # 0 coast, 1 brake, 2 hold")
        head.append("motor_accel = {}  # deg/s^2 speeding up, slowing down")
        head.append("move_stop = 1")
        head.append("move_accel = 1000")
        head.append("timer_start = time.ticks_ms()")
        for name, ident in self.vars.items():
            head.append(f"{ident} = {self.ex(self.prog.variables.get(name, 0))}")
        tail = ["", ""]
        if starts:
            tail.append(f"runloop.run({', '.join(f'{s}()' for s in starts)})")
        else:
            tail.append("# The program has no start block, so nothing runs.")
        return "\n".join(head + self.lines + tail) + "\n"


def _image(v) -> str:
    s = str(v or "")
    digits = [int(c) * 11 if c.isdigit() else 0 for c in s[:25].ljust(25, "0")]
    return "[" + ", ".join(str(min(100, x)) for x in digits) + "]"


def to_python(prog: Program) -> str:
    """SPIKE 3 Python that does what the block program does, for reading."""
    return _Py(prog).program()


# --- block words, for "What went wrong" and "What changed" -------------------------------------


def block_texts(workspace: dict | None) -> dict[str, str]:
    """Each block id of a Blockly workspace with the block's words, as the text form writes
    them ("move forward for 42 cm"). Blocks inside other blocks are included."""
    from robotbench.spike.blocks.text import _line
    from robotbench.spike.editor import from_blockly

    out: dict[str, str] = {}
    try:
        prog = from_blockly(workspace or {})
    except Exception:  # a workspace the reader can't take has no words to show
        return out

    def walk(blocks):
        for b in blocks or []:
            if not isinstance(b, Block):
                continue
            if b.id and b.spec is not None:
                out[b.id] = _line(b)
            for v in b.args.values():
                if isinstance(v, list):
                    walk(v)

    for stack in prog.stacks:
        walk(stack)
    return out


def program_lines(source: dict | None) -> list[str]:
    """The program as lines of words: the block text form for a block program (one line per
    block, indents dropped), or the Python lines that aren't blank."""
    if not source:
        return []
    if source.get("kind") == "python":
        return [ln.rstrip() for ln in str(source.get("text") or "").splitlines() if ln.strip()]
    from robotbench.spike.blocks.text import render
    from robotbench.spike.editor import from_blockly

    try:
        text = render(from_blockly(source.get("workspace") or {}))
    except Exception:
        return []
    return [ln.strip() for ln in text.splitlines() if ln.strip()]


def _became(old: str, new: str, python: bool) -> str:
    """ "move forward for 42 cm became 45 cm": the old line, then the new one from the first
    word that changed."""
    if python:
        cut = lambda s: s.strip() if len(s.strip()) <= 60 else s.strip()[:57] + "..."  # noqa: E731
        return f"{cut(old)} became {cut(new)}"
    a, b = old.split(), new.split()
    k = 0
    while k < min(len(a), len(b)) and a[k] == b[k]:
        k += 1
    if k == 0:
        return f"{old} became {new}"
    return f"{old} became {' '.join(b[k:]) or new}"


def program_changes(old: dict | None, new: dict | None, most: int = 4) -> list[str]:
    """What changed between two programs as they ran (``LiveRun._source``), in words:
    "move forward for 42 cm became 45 cm", "added the block 'turn right for 90°'", "took
    out the block 'stop moving'", or "m01 became m03" for another program."""
    if not old or not new:
        return []
    import difflib

    out = []
    names = [Path(str(s.get("name") or "")).stem for s in (old, new)]
    if names[0] != names[1]:
        out.append(f"{names[0]} became {names[1]}")
    python = new.get("kind") == "python"
    a, b = program_lines(old), program_lines(new)
    if old.get("kind") != new.get("kind"):
        return out or ["the program changed"]
    what = "line" if python else "block"
    for op, i0, i1, j0, j1 in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
        if op == "equal":
            continue
        olds, news = a[i0:i1], b[j0:j1]
        for k in range(min(len(olds), len(news))):
            out.append(_became(olds[k], news[k], python))
        for line in olds[len(news) :]:
            out.append(f"took out the {what} '{line.strip()}'")
        for line in news[len(olds) :]:
            out.append(f"added the {what} '{line.strip()}'")
    if len(out) > most:
        rest = len(out) - (most - 1)
        out = out[: most - 1] + [f"{rest} more changes"]
    return out
