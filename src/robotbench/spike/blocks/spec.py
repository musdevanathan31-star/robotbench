"""SPIKE App 3 word-block table: opcodes, inputs, menus and block wording.

Ported from js/spec.js of fll-practice by Matt Rubens (https://github.com/mrubens/fll-practice),
MIT License, Copyright (c) 2026 Matt Rubens. Opcodes, input names, field names and
selector (shadow menu) block types follow the SPIKE App 3 project.json format.

Argument kinds: num, posnum, whole and text are primitive shadows; bool is a hexagonal
input; stack is a statement input; sel is a selector shadow block; field is a dropdown on
the block itself; var is a variable field.
"""

from __future__ import annotations

from dataclasses import dataclass, field

PORT_LETTERS = "ABCDEF"
PORTS = [(p, p) for p in PORT_LETTERS]
PAIRS = [(f"{a}+{b}", a + b) for a in PORT_LETTERS for b in PORT_LETTERS if a != b]

# SPIKE color codes as the app stores them, with the names the text form uses.
COLORS = [
    ("9", "red"),
    ("7", "yellow"),
    ("6", "green"),
    ("4", "azure"),
    ("3", "blue"),
    ("1", "magenta"),
    ("0", "black"),
    ("10", "white"),
    ("-1", "none"),
]
COLOR_BY_CODE = dict(COLORS)
COLOR_BY_NAME = {n: c for c, n in COLORS}
COLOR_OPTIONS = [(n, c) for c, n in COLORS]

# The app's More Motors and More Movement menus: stop mode and acceleration (deg/s^2 up, down).
STOP_OPTIONS = [("brake", "1"), ("hold position", "2"), ("coast", "0")]
ACCEL_OPTIONS = [("slow", "1000 1000"), ("medium", "3000 3000"), ("fast", "10000 10000")]

# Selector shadow blocks. The field name is field_<type> unless "field" says otherwise.
SELECTORS: dict[str, dict] = {
    "flippermove_custom-icon-direction": {"options": [("forward", "forward"), ("back", "back")]},
    "flippermove_movement-port-selector": {"options": PAIRS},
    "flippermove_rotation-wheel": {"value": "steering"},
    "flippermove_custom-set-move-distance-number": {"value": "number"},
    "flippermotor_multiple-port-selector": {"options": PORTS},
    "flippermotor_single-motor-selector": {"options": PORTS},
    "flippermotor_custom-icon-direction": {
        "options": [("clockwise", "clockwise"), ("counterclockwise", "counterclockwise")]
    },
    "flipperlight_matrix-5x5-brightness-image": {"value": "matrix"},
    "flipperlight_color-selector-vertical": {"options": [o for o in COLOR_OPTIONS if o[1] != "-1"]},
    "flippersound_custom-piano": {"value": "number"},
    "flipperevents_color-sensor-selector": {"options": PORTS},
    "flipperevents_distance-sensor-selector": {"options": PORTS},
    "flipperevents_color-selector": {"options": COLOR_OPTIONS},
    "flippersensors_color-sensor-selector": {"options": PORTS},
    "flippersensors_distance-sensor-selector": {"options": PORTS},
    "flippersensors_color-selector": {"options": COLOR_OPTIONS},
    "flippersensors_force-sensor-selector": {"options": PORTS},
    "flippermoremotor_multiple-port-selector": {"options": PORTS},
    "flippermoremotor_single-motor-selector": {"options": PORTS},
    # The acceleration menus name their field "acceleration", not field_<type>.
    "flippermoremove_menu_acceleration": {"options": ACCEL_OPTIONS, "field": "acceleration"},
    "flippermoremotor_menu_acceleration": {"options": ACCEL_OPTIONS, "field": "acceleration"},
    "flipperevents_force-sensor-selector": {"options": PORTS},
}

FORCE_OPTIONS = [("pressed", "pressed"), ("hard pressed", "hardpressed"), ("released", "released")]
MOVE_UNITS = [
    ("rotations", "rotations"),
    ("degrees", "degrees"),
    ("seconds", "seconds"),
    ("cm", "cm"),
    ("in", "inches"),
]
MOTOR_UNITS = [("rotations", "rotations"), ("degrees", "degrees"), ("seconds", "seconds")]
DIST_UNITS = [("%", "%"), ("cm", "cm"), ("in", "inches")]
DIST_CMP = [("closer than", "<"), ("exactly at", "="), ("further than", ">")]
CMP = [("<", "<"), ("=", "="), (">", ">")]
SMILEY = "9909999099000009000909990"


@dataclass(frozen=True)
class Arg:
    name: str
    kind: str  # num, posnum, whole, text, bool, stack, sel, field, var
    default: object = None
    selector: str | None = None
    options: tuple = ()


@dataclass(frozen=True)
class BlockSpec:
    op: str
    cat: str
    kind: str  # stack, hat, cap, reporter, boolean
    msg: str  # wording with %NAME for each argument
    args: tuple[Arg, ...] = field(default_factory=tuple)
    ext: str | None = None

    def arg(self, name: str) -> Arg | None:
        return next((a for a in self.args if a.name == name), None)


def sel(name: str, selector: str, default) -> Arg:
    return Arg(name, "sel", default, selector)


def num(name: str, default) -> Arg:
    return Arg(name, "num", default)


def fld(name: str, options, default=None) -> Arg:
    opts = tuple(tuple(o) for o in options)
    return Arg(name, "field", default if default is not None else opts[0][1], options=opts)


def B(op, cat, kind, msg, *args, ext=None) -> BlockSpec:  # noqa: N802
    return BlockSpec(op, cat, kind, msg, tuple(args), ext)


BLOCKS: list[BlockSpec] = [
    # Movement
    B(
        "flippermove_move",
        "movement",
        "stack",
        "move %DIRECTION for %VALUE %UNIT",
        sel("DIRECTION", "flippermove_custom-icon-direction", "forward"),
        num("VALUE", 10),
        fld("UNIT", MOVE_UNITS, "rotations"),
    ),
    B(
        "flippermove_steer",
        "movement",
        "stack",
        "move %STEERING for %VALUE %UNIT",
        sel("STEERING", "flippermove_rotation-wheel", 30),
        num("VALUE", 10),
        fld("UNIT", MOVE_UNITS, "rotations"),
    ),
    B(
        "flippermove_startMove",
        "movement",
        "stack",
        "start moving %DIRECTION",
        sel("DIRECTION", "flippermove_custom-icon-direction", "forward"),
    ),
    B(
        "flippermove_startSteer",
        "movement",
        "stack",
        "start moving %STEERING",
        sel("STEERING", "flippermove_rotation-wheel", 30),
    ),
    B("flippermove_stopMove", "movement", "stack", "stop moving"),
    B(
        "flippermove_movementSpeed",
        "movement",
        "stack",
        "set movement speed to %SPEED %",
        num("SPEED", 50),
    ),
    B(
        "flippermove_setMovementPair",
        "movement",
        "stack",
        "set movement motors to %PAIR",
        sel("PAIR", "flippermove_movement-port-selector", "AB"),
    ),
    B(
        "flippermove_setDistance",
        "movement",
        "stack",
        "set 1 motor rotation to %DISTANCE %UNIT moved",
        sel("DISTANCE", "flippermove_custom-set-move-distance-number", 17.5),
        fld("UNIT", [("cm", "cm"), ("in", "inches")], "cm"),
    ),
    B(
        "flippermoremove_startDualSpeed",
        "movement",
        "stack",
        "start moving at %LEFT %RIGHT % speed",
        num("LEFT", 50),
        num("RIGHT", 50),
        ext="flippermoremove",
    ),
    B(
        "flippermoremove_movementSetStopMethod",
        "movement",
        "stack",
        "set movement motors to %STOP at stop",
        fld("STOP", STOP_OPTIONS, "1"),
        ext="flippermoremove",
    ),
    B(
        "flippermoremove_movementSetAcceleration",
        "movement",
        "stack",
        "set movement acceleration to %ACCELERATION",
        sel("ACCELERATION", "flippermoremove_menu_acceleration", "3000 3000"),
        ext="flippermoremove",
    ),
    # More Motors
    B(
        "flippermoremotor_motorSetStopMethod",
        "motors",
        "stack",
        "%PORT set motor to %STOP at stop",
        sel("PORT", "flippermoremotor_multiple-port-selector", "A"),
        fld("STOP", STOP_OPTIONS, "1"),
        ext="flippermoremotor",
    ),
    B(
        "flippermoremotor_motorSetAcceleration",
        "motors",
        "stack",
        "%PORT set acceleration to %ACCELERATION",
        sel("PORT", "flippermoremotor_multiple-port-selector", "A"),
        sel("ACCELERATION", "flippermoremotor_menu_acceleration", "3000 3000"),
        ext="flippermoremotor",
    ),
    B(
        "flippermoremotor_motorSetDegreeCounted",
        "motors",
        "stack",
        "%PORT set relative position to %VALUE",
        sel("PORT", "flippermoremotor_multiple-port-selector", "A"),
        num("VALUE", 0),
        ext="flippermoremotor",
    ),
    B(
        "flippermoremotor_position",
        "motors",
        "reporter",
        "%PORT relative position",
        sel("PORT", "flippermoremotor_single-motor-selector", "A"),
        ext="flippermoremotor",
    ),
    # Motors
    B(
        "flippermotor_motorTurnForDirection",
        "motors",
        "stack",
        "%PORT run %DIRECTION for %VALUE %UNIT",
        sel("PORT", "flippermotor_multiple-port-selector", "A"),
        sel("DIRECTION", "flippermotor_custom-icon-direction", "clockwise"),
        num("VALUE", 1),
        fld("UNIT", MOTOR_UNITS, "rotations"),
    ),
    B(
        "flippermotor_motorStartDirection",
        "motors",
        "stack",
        "%PORT start motor %DIRECTION",
        sel("PORT", "flippermotor_multiple-port-selector", "A"),
        sel("DIRECTION", "flippermotor_custom-icon-direction", "clockwise"),
    ),
    B(
        "flippermotor_motorStop",
        "motors",
        "stack",
        "%PORT stop motor",
        sel("PORT", "flippermotor_multiple-port-selector", "A"),
    ),
    B(
        "flippermotor_motorSetSpeed",
        "motors",
        "stack",
        "%PORT set speed to %SPEED %",
        sel("PORT", "flippermotor_multiple-port-selector", "A"),
        num("SPEED", 75),
    ),
    B(
        "flippermotor_absolutePosition",
        "motors",
        "reporter",
        "%PORT position",
        sel("PORT", "flippermotor_single-motor-selector", "A"),
    ),
    B(
        "flippermotor_speed",
        "motors",
        "reporter",
        "%PORT speed",
        sel("PORT", "flippermotor_single-motor-selector", "A"),
    ),
    # Light
    B(
        "flipperlight_lightDisplayImageOnForTime",
        "light",
        "stack",
        "turn on %MATRIX for %VALUE seconds",
        sel("MATRIX", "flipperlight_matrix-5x5-brightness-image", SMILEY),
        num("VALUE", 2),
    ),
    B(
        "flipperlight_lightDisplayImageOn",
        "light",
        "stack",
        "turn on %MATRIX",
        sel("MATRIX", "flipperlight_matrix-5x5-brightness-image", SMILEY),
    ),
    B(
        "flipperlight_lightDisplayText",
        "light",
        "stack",
        "write %TEXT",
        Arg("TEXT", "text", "Hello"),
    ),
    B("flipperlight_lightDisplayOff", "light", "stack", "turn off pixels"),
    B(
        "flipperlight_centerButtonLight",
        "light",
        "stack",
        "set center button light to %COLOR",
        sel("COLOR", "flipperlight_color-selector-vertical", "3"),
    ),
    # Sound
    B(
        "flippersound_beepForTime",
        "sound",
        "stack",
        "play beep %NOTE for %DURATION seconds",
        sel("NOTE", "flippersound_custom-piano", 60),
        num("DURATION", 0.2),
    ),
    B(
        "flippersound_beep",
        "sound",
        "stack",
        "start playing beep %NOTE",
        sel("NOTE", "flippersound_custom-piano", 60),
    ),
    B("flippersound_stopSound", "sound", "stack", "stop all sounds"),
    # Events
    B("flipperevents_whenProgramStarts", "events", "hat", "when program starts"),
    B(
        "flipperevents_whenButton",
        "events",
        "hat",
        "when %BUTTON button %EVENT",
        fld("BUTTON", [("left", "left"), ("right", "right")], "left"),
        fld("EVENT", [("pressed", "pressed"), ("released", "released")], "pressed"),
    ),
    B(
        "flipperevents_whenColor",
        "events",
        "hat",
        "%PORT when color is %OPTION",
        sel("PORT", "flipperevents_color-sensor-selector", "A"),
        sel("OPTION", "flipperevents_color-selector", "9"),
    ),
    B(
        "flipperevents_whenDistance",
        "events",
        "hat",
        "%PORT when %COMPARATOR %VALUE %UNIT",
        sel("PORT", "flipperevents_distance-sensor-selector", "A"),
        fld("COMPARATOR", DIST_CMP, "<"),
        num("VALUE", 15),
        fld("UNIT", DIST_UNITS, "cm"),
    ),
    B(
        "flipperevents_whenPressed",
        "events",
        "hat",
        "%PORT when %OPTION",
        sel("PORT", "flipperevents_force-sensor-selector", "A"),
        fld("OPTION", FORCE_OPTIONS),
    ),
    B("flipperevents_whenCondition", "events", "hat", "when %CONDITION", Arg("CONDITION", "bool")),
    B("flipperevents_whenTimer", "events", "hat", "when timer > %VALUE", num("VALUE", 5)),
    B(
        "event_whenbroadcastreceived",
        "events",
        "hat",
        "when I receive %BROADCAST_OPTION",
        Arg("BROADCAST_OPTION", "broadcast"),
    ),
    B(
        "event_broadcast",
        "events",
        "stack",
        "broadcast %BROADCAST_INPUT",
        Arg("BROADCAST_INPUT", "broadcast_input"),
    ),
    B(
        "event_broadcastandwait",
        "events",
        "stack",
        "broadcast %BROADCAST_INPUT and wait",
        Arg("BROADCAST_INPUT", "broadcast_input"),
    ),
    # Control
    B("control_wait", "control", "stack", "wait %DURATION seconds", Arg("DURATION", "posnum", 1)),
    B(
        "control_repeat",
        "control",
        "stack",
        "repeat %TIMES %SUBSTACK",
        Arg("TIMES", "whole", 10),
        Arg("SUBSTACK", "stack"),
    ),
    B("control_forever", "control", "cap", "forever %SUBSTACK", Arg("SUBSTACK", "stack")),
    B(
        "control_if",
        "control",
        "stack",
        "if %CONDITION then %SUBSTACK",
        Arg("CONDITION", "bool"),
        Arg("SUBSTACK", "stack"),
    ),
    B(
        "control_if_else",
        "control",
        "stack",
        "if %CONDITION then %SUBSTACK else %SUBSTACK2",
        Arg("CONDITION", "bool"),
        Arg("SUBSTACK", "stack"),
        Arg("SUBSTACK2", "stack"),
    ),
    B("control_wait_until", "control", "stack", "wait until %CONDITION", Arg("CONDITION", "bool")),
    B(
        "control_repeat_until",
        "control",
        "stack",
        "repeat until %CONDITION %SUBSTACK",
        Arg("CONDITION", "bool"),
        Arg("SUBSTACK", "stack"),
    ),
    B(
        "flippercontrol_stop",
        "control",
        "cap",
        "stop %STOP_OPTION",
        fld(
            "STOP_OPTION",
            [
                ("all", "all"),
                ("this stack", "this stack"),
                ("other stacks", "other stacks"),
                ("and exit program", "program"),
            ],
            "all",
        ),
        ext="flippercontrol",
    ),
    # Sensors
    B(
        "flippersensors_isColor",
        "sensors",
        "boolean",
        "%PORT is color %VALUE ?",
        sel("PORT", "flippersensors_color-sensor-selector", "A"),
        sel("VALUE", "flippersensors_color-selector", "9"),
    ),
    B(
        "flippersensors_color",
        "sensors",
        "reporter",
        "%PORT color",
        sel("PORT", "flippersensors_color-sensor-selector", "A"),
    ),
    B(
        "flippersensors_isReflectivity",
        "sensors",
        "boolean",
        "%PORT reflection %COMPARATOR %VALUE % ?",
        sel("PORT", "flippersensors_color-sensor-selector", "A"),
        fld("COMPARATOR", CMP, "<"),
        num("VALUE", 50),
    ),
    B(
        "flippersensors_reflectivity",
        "sensors",
        "reporter",
        "%PORT reflected light",
        sel("PORT", "flippersensors_color-sensor-selector", "A"),
    ),
    B(
        "flippersensors_isDistance",
        "sensors",
        "boolean",
        "%PORT is %COMPARATOR %VALUE %UNIT ?",
        sel("PORT", "flippersensors_distance-sensor-selector", "A"),
        fld("COMPARATOR", DIST_CMP, "<"),
        num("VALUE", 15),
        fld("UNIT", DIST_UNITS, "cm"),
    ),
    B(
        "flippersensors_distance",
        "sensors",
        "reporter",
        "%PORT distance in %UNIT",
        sel("PORT", "flippersensors_distance-sensor-selector", "A"),
        fld("UNIT", DIST_UNITS, "cm"),
    ),
    B(
        "flippersensors_isPressed",
        "sensors",
        "boolean",
        "%PORT is %OPTION ?",
        sel("PORT", "flippersensors_force-sensor-selector", "A"),
        fld("OPTION", FORCE_OPTIONS),
    ),
    B(
        "flippersensors_force",
        "sensors",
        "reporter",
        "%PORT pressure in %UNIT",
        sel("PORT", "flippersensors_force-sensor-selector", "A"),
        fld("UNIT", [("newtons", "newton"), ("%", "percent")], "newton"),
    ),
    B(
        "flippersensors_buttonIsPressed",
        "sensors",
        "boolean",
        "is %BUTTON button %EVENT ?",
        fld("BUTTON", [("left", "left"), ("right", "right")], "left"),
        fld("EVENT", [("pressed", "pressed"), ("released", "released")], "pressed"),
    ),
    B(
        "flippersensors_orientationAxis",
        "sensors",
        "reporter",
        "%AXIS angle",
        fld("AXIS", [("pitch", "pitch"), ("roll", "roll"), ("yaw", "yaw")], "pitch"),
    ),
    B("flippersensors_resetYaw", "sensors", "stack", "set yaw angle to 0"),
    B("flippersensors_timer", "sensors", "reporter", "timer"),
    B("flippersensors_resetTimer", "sensors", "stack", "reset timer"),
    # Operators
    B("operator_add", "operators", "reporter", "%NUM1 + %NUM2", num("NUM1", ""), num("NUM2", "")),
    B(
        "operator_subtract",
        "operators",
        "reporter",
        "%NUM1 - %NUM2",
        num("NUM1", ""),
        num("NUM2", ""),
    ),
    B(
        "operator_multiply",
        "operators",
        "reporter",
        "%NUM1 * %NUM2",
        num("NUM1", ""),
        num("NUM2", ""),
    ),
    B(
        "operator_divide",
        "operators",
        "reporter",
        "%NUM1 / %NUM2",
        num("NUM1", ""),
        num("NUM2", ""),
    ),
    B(
        "operator_random",
        "operators",
        "reporter",
        "pick random %FROM to %TO",
        num("FROM", 1),
        num("TO", 10),
    ),
    B(
        "operator_gt",
        "operators",
        "boolean",
        "%OPERAND1 > %OPERAND2",
        Arg("OPERAND1", "text", ""),
        Arg("OPERAND2", "text", "50"),
    ),
    B(
        "operator_lt",
        "operators",
        "boolean",
        "%OPERAND1 < %OPERAND2",
        Arg("OPERAND1", "text", ""),
        Arg("OPERAND2", "text", "50"),
    ),
    B(
        "operator_equals",
        "operators",
        "boolean",
        "%OPERAND1 = %OPERAND2",
        Arg("OPERAND1", "text", ""),
        Arg("OPERAND2", "text", "50"),
    ),
    B(
        "operator_and",
        "operators",
        "boolean",
        "%OPERAND1 and %OPERAND2",
        Arg("OPERAND1", "bool"),
        Arg("OPERAND2", "bool"),
    ),
    B(
        "operator_or",
        "operators",
        "boolean",
        "%OPERAND1 or %OPERAND2",
        Arg("OPERAND1", "bool"),
        Arg("OPERAND2", "bool"),
    ),
    B("operator_not", "operators", "boolean", "not %OPERAND", Arg("OPERAND", "bool")),
    B(
        "operator_join",
        "operators",
        "reporter",
        "join %STRING1 %STRING2",
        Arg("STRING1", "text", "apple "),
        Arg("STRING2", "text", "banana"),
    ),
    B("operator_mod", "operators", "reporter", "%NUM1 mod %NUM2", num("NUM1", ""), num("NUM2", "")),
    B("operator_round", "operators", "reporter", "round %NUM", num("NUM", "")),
    B(
        "operator_mathop",
        "operators",
        "reporter",
        "%OPERATOR of %NUM",
        fld(
            "OPERATOR",
            [
                (o, o)
                for o in (
                    "abs",
                    "floor",
                    "ceiling",
                    "sqrt",
                    "sin",
                    "cos",
                    "tan",
                    "asin",
                    "acos",
                    "atan",
                    "ln",
                    "log",
                    "e ^",
                    "10 ^",
                )
            ],
            "abs",
        ),
        num("NUM", ""),
    ),
    # Variables
    B(
        "data_setvariableto",
        "variables",
        "stack",
        "set %VARIABLE to %VALUE",
        Arg("VARIABLE", "var"),
        Arg("VALUE", "text", "0"),
    ),
    B(
        "data_changevariableby",
        "variables",
        "stack",
        "change %VARIABLE by %VALUE",
        Arg("VARIABLE", "var"),
        num("VALUE", 1),
    ),
    B("data_variable", "variables", "reporter", "%VARIABLE", Arg("VARIABLE", "var")),
]

BLOCK_BY_OP: dict[str, BlockSpec] = {b.op: b for b in BLOCKS}

# Primitive shadow blocks and their Scratch 3 inline codes.
PRIMITIVES = {
    "math_number": (4, "NUM"),
    "math_positive_number": (5, "NUM"),
    "math_whole_number": (6, "NUM"),
    "text": (10, "TEXT"),
}
PRIMITIVE_BY_CODE = {
    4: "math_number",
    5: "math_positive_number",
    6: "math_whole_number",
    7: "math_number",
    8: "math_number",
    10: "text",
}
KIND_SHADOW = {
    "num": "math_number",
    "posnum": "math_positive_number",
    "whole": "math_whole_number",
    "text": "text",
}
EXT_ORDER = [
    "flipperevents",
    "flippermove",
    "flippermotor",
    "flippersensors",
    "flipperlight",
    "flippersound",
    "flippercontrol",
    "flippermoremove",
    "flippermoremotor",
]


def extension_of(op: str) -> str | None:
    spec = BLOCK_BY_OP.get(op)
    if spec and spec.ext:
        return spec.ext
    ns = op.split("_")[0]
    return ns if ns.startswith("flipper") else None
