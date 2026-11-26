"""The twelve random changes, their settings and a seeded sampler.

Each change has three settings: off, a little and a lot. A setting holds numbers, and a
run draws a random value between the normal condition and that number, so a run at
"a lot" for Dusty wheels gets a grip somewhere from 70% to 100% of normal. Wobbly gears is
the exception: its numbers are a range of backlash, and a run draws a value inside it.

Every change draws from its own random generator, seeded from the run seed and the
change's key. Turning one change on or off doesn't change the values another change draws,
so a run replays exactly from its seed and settings.

The numbers come from the Testing section of docs/virtual-environment.md and are starting
values to tune against real robots. A test file can replace any of them under
``random_changes.numbers``.
"""

from __future__ import annotations

import copy
import random
from dataclasses import dataclass, field

OFF, A_LITTLE, A_LOT = "off", "a-little", "a-lot"
LEVELS = (OFF, A_LITTLE, A_LOT)
LEVEL_NAMES = {OFF: "Off", A_LITTLE: "A little", A_LOT: "A lot"}


@dataclass(frozen=True)
class Change:
    key: str
    name: str
    description: str
    numbers: dict = field(default_factory=dict)  # level -> numbers for that level
    shows: dict = field(default_factory=dict)  # level -> the numbers in words
    available: bool = True  # False until the work it needs lands (Bendy beams, M12)


CHANGES: tuple[Change, ...] = (
    Change(
        "start_position",
        "Start position a bit off",
        "The robot starts a few millimeters off and turned a little",
        {
            A_LITTLE: {"distance_mm": 3.0, "heading_deg": 1.0},
            A_LOT: {"distance_mm": 10.0, "heading_deg": 3.0},
        },
        {A_LITTLE: "3 mm and 1 degree", A_LOT: "10 mm and 3 degrees"},
    ),
    Change(
        "mission_models",
        "Mission models moved a bit",
        "Every mission model sits a little off its spot on the mat",
        {
            A_LITTLE: {"distance_mm": 2.0, "heading_deg": 1.0},
            A_LOT: {"distance_mm": 6.0, "heading_deg": 3.0},
        },
        {A_LITTLE: "2 mm and 1 degree", A_LOT: "6 mm and 3 degrees"},
    ),
    Change(
        "dusty_wheels",
        "Dusty wheels",
        "Both tires have a little less grip",
        {A_LITTLE: {"grip": 0.90}, A_LOT: {"grip": 0.70}},
        {A_LITTLE: "90% of normal", A_LOT: "70% of normal"},
    ),
    Change(
        "one_wheel_slips",
        "One wheel slips more",
        "One tire has less grip than the other",
        {A_LITTLE: {"less": 0.10}, A_LOT: {"less": 0.25}},
        {A_LITTLE: "10% less than the other", A_LOT: "25% less than the other"},
    ),
    Change(
        "dusty_mat",
        "Dusty mat",
        "Some patches of the mat are slippery",
        {A_LITTLE: {"grip": 0.90, "patch_mm": 100.0}, A_LOT: {"grip": 0.70, "patch_mm": 100.0}},
        {A_LITTLE: "90% of normal", A_LOT: "70% of normal"},
    ),
    Change(
        "bumpy_mat",
        "Bumpy mat",
        "The mat has small waves in it",
        {A_LITTLE: {"height_mm": 1.0}, A_LOT: {"height_mm": 3.0}},
        {A_LITTLE: "1 mm high", A_LOT: "3 mm high"},
    ),
    Change(
        "table_not_level",
        "Table not level",
        "The whole table tilts a little",
        {A_LITTLE: {"tilt_deg": 0.5}, A_LOT: {"tilt_deg": 1.5}},
        {A_LITTLE: "0.5 degrees", A_LOT: "1.5 degrees"},
    ),
    Change(
        "low_battery",
        "Low battery",
        "Motors are a little slower and weaker",
        {A_LITTLE: {"level": 0.95}, A_LOT: {"level": 0.85}},
        {A_LITTLE: "95%", A_LOT: "85%"},
    ),
    Change(
        "wobbly_gears",
        "Wobbly gears",
        "Gears wiggle a little before they turn the next gear",
        # No measured backlash exists for LEGO gears (docs/research/backlash-slip-flex.md).
        # These ranges bracket the 0.1 mm placeholder in physics/world.py.
        {A_LITTLE: {"backlash_mm": [0.05, 0.10]}, A_LOT: {"backlash_mm": [0.20, 0.30]}},
        {A_LITTLE: "0.05 to 0.1 mm per gear", A_LOT: "0.2 to 0.3 mm per gear"},
    ),
    Change(
        "worn_tires",
        "Worn tires",
        "Tires are a little smaller, so each turn goes less far",
        {A_LITTLE: {"smaller": 0.005}, A_LOT: {"smaller": 0.015}},
        {A_LITTLE: "0.5% smaller", A_LOT: "1.5% smaller"},
    ),
    Change(
        "room_light",
        "Different room light",
        "The color sensors read a little brighter or darker",
        {A_LITTLE: {"points": 3.0}, A_LOT: {"points": 10.0}},
        {A_LITTLE: "3 points either way", A_LOT: "10 points either way"},
    ),
    Change(
        "bendy_beams",
        "Bendy beams",
        "Long beams and axles bend a little under load",
        {A_LITTLE: {"flex": "low"}, A_LOT: {"flex": "high"}},
        {A_LITTLE: "low end of the estimate", A_LOT: "high end of the estimate"},
        available=False,
    ),
)

BY_KEY = {c.key: c for c in CHANGES}

PRESETS = {
    "perfect-conditions": ("Perfect conditions", {c.key: OFF for c in CHANGES}),
    "practice-table": (
        "Practice table",
        {c.key: (A_LITTLE if c.available else OFF) for c in CHANGES},
    ),
}

# Other spellings a test file may use for a change.
ALIASES = {
    "one_wheel_slips_more": "one_wheel_slips",
    "different_room_light": "room_light",
    "mission_models_moved": "mission_models",
    "start_position_off": "start_position",
}


def level(value) -> str:
    """A setting from a test file: off, a-little or a-lot, in any common spelling."""
    if value is False or value is None:
        return OFF
    if value is True:
        return A_LITTLE
    v = str(value).strip().lower().replace("_", "-").replace(" ", "-")
    v = {"none": OFF, "little": A_LITTLE, "lot": A_LOT, "a-bit": A_LITTLE}.get(v, v)
    if v not in LEVELS:
        raise ValueError(f"'{value}' isn't a setting. Use off, a-little or a-lot.")
    return v


def preset_key(name: str) -> str:
    k = str(name).strip().lower().replace("_", "-").replace(" ", "-")
    if k not in PRESETS:
        raise ValueError(f"'{name}' isn't a preset. Use perfect-conditions or practice-table.")
    return k


def change_key(name: str) -> str:
    k = str(name).strip().lower().replace("-", "_").replace(" ", "_")
    k = ALIASES.get(k, k)
    if k not in BY_KEY:
        raise ValueError(
            f"'{name}' isn't a random change. The changes are: " + ", ".join(BY_KEY) + "."
        )
    return k


@dataclass
class Settings:
    """Which changes are on, how strong, and the numbers behind each setting."""

    levels: dict[str, str]
    numbers: dict[str, dict[str, dict]]
    preset: str = "perfect-conditions"

    @staticmethod
    def preset_only(name: str = "perfect-conditions") -> Settings:
        key = preset_key(name)
        return Settings(dict(PRESETS[key][1]), default_numbers(), key)

    @staticmethod
    def from_dict(data: dict | None) -> Settings:
        """Settings from a test file's ``random_changes`` block."""
        data = dict(data or {})
        s = Settings.preset_only(data.pop("preset", "perfect-conditions"))
        overrides = data.pop("numbers", None) or {}
        for name, value in data.items():
            key = change_key(name)
            lv = level(value)
            if lv != OFF and not BY_KEY[key].available:
                lv = OFF  # Bendy beams waits for the M12 flex work
            s.levels[key] = lv
        for name, per_level in overrides.items():
            key = change_key(name)
            for lv, nums in (per_level or {}).items():
                s.numbers[key].setdefault(level(lv), {}).update(nums or {})
        return s

    def only(self, key: str, lv: str = A_LOT) -> Settings:
        """These settings with every change off except one."""
        levels = {k: OFF for k in self.levels}
        levels[key] = lv
        return Settings(levels, copy.deepcopy(self.numbers), self.preset)

    def changed(self) -> bool:
        """True when the levels differ from the preset they started from."""
        return self.levels != PRESETS[self.preset][1]

    def summary(self) -> str:
        """One line such as "Practice table, Start position a bit off set to A lot"."""
        name = PRESETS[self.preset][0]
        base = PRESETS[self.preset][1]
        diffs = [
            f"{BY_KEY[k].name} set to {LEVEL_NAMES[v]}"
            for k, v in self.levels.items()
            if v != base[k]
        ]
        return ", ".join([name] + diffs)

    def to_dict(self) -> dict:
        return {"preset": self.preset, "levels": dict(self.levels), "numbers": self.numbers}


def default_numbers() -> dict[str, dict[str, dict]]:
    return {c.key: copy.deepcopy(c.numbers) for c in CHANGES}


def _rng(seed: int, key: str) -> random.Random:
    return random.Random(f"{int(seed)}:{key}")


def draw(settings: Settings, seed: int, mission_models: list[str] | None = None) -> dict:
    """The random values for one run: change key -> values, for every change that is on.

    The values are plain numbers and strings, so they go into a JSON report as they are.
    """
    out: dict[str, dict] = {}
    for c in CHANGES:
        lv = settings.levels.get(c.key, OFF)
        if lv == OFF:
            continue
        n = settings.numbers[c.key][lv]
        r = _rng(seed, c.key)
        out[c.key] = _DRAW[c.key](r, n, mission_models or [])
    return out


def _offset(r: random.Random, n: dict) -> dict:
    import math

    d = r.uniform(0.0, n["distance_mm"])
    a = r.uniform(0.0, 2 * math.pi)
    return {
        "x_mm": round(d * math.cos(a), 3),
        "y_mm": round(d * math.sin(a), 3),
        "heading_deg": round(r.uniform(-n["heading_deg"], n["heading_deg"]), 3),
    }


def _scale(lo: float, r: random.Random) -> float:
    return round(r.uniform(lo, 1.0), 4)


_DRAW = {
    "start_position": lambda r, n, _m: _offset(r, n),
    "mission_models": lambda r, n, m: {"models": {name: _offset(r, n) for name in m}},
    "dusty_wheels": lambda r, n, _m: {"grip": _scale(n["grip"], r)},
    "one_wheel_slips": lambda r, n, _m: {
        "side": r.choice(["left", "right"]),
        "less": round(r.uniform(0.0, n["less"]), 4),
    },
    "dusty_mat": lambda r, n, _m: {
        "grip": _scale(n["grip"], r),
        "patch_mm": n["patch_mm"],
        "patch_seed": r.randrange(2**31),
    },
    "bumpy_mat": lambda r, n, _m: {
        "height_mm": round(r.uniform(0.0, n["height_mm"]), 3),
        "wave_seed": r.randrange(2**31),
    },
    "table_not_level": lambda r, n, _m: {
        "tilt_deg": round(r.uniform(0.0, n["tilt_deg"]), 4),
        "direction_deg": round(r.uniform(0.0, 360.0), 2),
    },
    "low_battery": lambda r, n, _m: {"level": _scale(n["level"], r)},
    "wobbly_gears": lambda r, n, _m: {"backlash_mm": round(r.uniform(*n["backlash_mm"]), 4)},
    "worn_tires": lambda r, n, _m: {"smaller": round(r.uniform(0.0, n["smaller"]), 5)},
    "room_light": lambda r, n, _m: {"points": round(r.uniform(-n["points"], n["points"]), 2)},
    "bendy_beams": lambda r, n, _m: {"flex": n["flex"]},
}


def describe(key: str, values: dict) -> str:
    """A drawn value in words, such as "Dusty wheels, grip 76% of normal"."""
    name = BY_KEY[key].name
    v = values
    if key == "start_position":
        return (
            f"{name}, {abs(v['x_mm']):.1f} mm {'right' if v['x_mm'] >= 0 else 'left'}, "
            f"{abs(v['y_mm']):.1f} mm {'up' if v['y_mm'] >= 0 else 'down'}, "
            f"turned {abs(v['heading_deg']):.1f} degrees "
            f"{'left' if v['heading_deg'] >= 0 else 'right'}"
        )
    if key == "mission_models":
        return f"{name}, {len(v['models'])} models moved"
    if key in ("dusty_wheels", "dusty_mat"):
        return f"{name}, grip {v['grip'] * 100:.0f}% of normal"
    if key == "one_wheel_slips":
        return f"{name}, {v['side']} tire {v['less'] * 100:.0f}% less grip"
    if key == "bumpy_mat":
        return f"{name}, waves {v['height_mm']:.1f} mm high"
    if key == "table_not_level":
        return f"{name}, {v['tilt_deg']:.2f} degrees toward {v['direction_deg']:.0f} degrees"
    if key == "low_battery":
        return f"{name}, motors at {v['level'] * 100:.0f}%"
    if key == "wobbly_gears":
        return f"{name}, {v['backlash_mm']:.2f} mm of wiggle per gear"
    if key == "worn_tires":
        return f"{name}, tires {v['smaller'] * 100:.1f}% smaller"
    if key == "room_light":
        return f"{name}, {v['points']:+.1f} points"
    return f"{name}, {v.get('flex', '')}"
