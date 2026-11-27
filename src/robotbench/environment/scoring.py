"""Score missions against a FieldState and the FieldEvents of a match.

Every condition kind in the Scoring conditions section of docs/ux/studio-ux.md is here.
``score`` gives each mission's points with a result per condition, so the match result can
show "Passed" or "Failed" with the measured value.

Conditions that look at the whole match ("at any time") read FieldEvents with kind
"condition". ``watched`` lists those conditions with a key each, and ``Watcher`` turns a
stream of FieldStates into the events, so a world that reports a FieldState every hub tick
needs no scoring code of its own.
"""

from __future__ import annotations

import fnmatch
import math
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.environment import geometry as geo
from robotbench.environment.schema import (
    AllCond,
    AnyTimeCond,
    AtStartCond,
    ByDockCond,
    CountCond,
    Environment,
    InAreaCond,
    JointCond,
    Mission,
    OneOfCond,
    OpposingTeamCond,
    OrientationCond,
    TeamPieceCond,
    TouchingCond,
    UnknownCond,
)
from robotbench.environment.state import FieldEvent, FieldState, MatchSetup

NOT_SCORED = "Not scored in the app"

_AXES = {"x": (0, 1), "y": (1, 1), "z": (2, 1), "-x": (0, -1), "-y": (1, -1), "-z": (2, -1)}
_FACING = {
    "up": (0, 0, 1),
    "down": (0, 0, -1),
    "north": (0, 1, 0),
    "south": (0, -1, 0),
    "east": (1, 0, 0),
    "west": (-1, 0, 0),
}


@dataclass
class CondResult:
    text: str
    passed: bool
    points: int = 0
    measured: str = ""
    scored: bool = True  # False for a condition the app can't check
    id: str | None = None


@dataclass
class MissionResult:
    id: str
    name: str
    points: int
    conditions: list[CondResult] = field(default_factory=list)
    zeroed: str | None = None  # why the mission scores 0, if a rule set it to 0
    not_scored: str | None = None  # why the app can't score this mission

    def line(self) -> str:
        return f"{self.id} {self.name}: {self.points}"


@dataclass
class MatchScore:
    missions: list[MissionResult]
    inspection_points: int = 0
    tokens_left: int | None = None
    token_points: int = 0

    @property
    def mission_points(self) -> int:
        return sum(m.points for m in self.missions)

    @property
    def total(self) -> int:
        return self.mission_points + self.inspection_points + self.token_points


# --- the evaluator ------------------------------------------------------------------------


class Scorer:
    def __init__(self, env: Environment, setup: MatchSetup | None = None):
        self.env = env
        self.setup = setup or MatchSetup(docks=env.default_docks())

    # body helpers

    def _bodies(self, state: FieldState, pattern: str) -> list[str]:
        if any(c in pattern for c in "*?["):
            return sorted(n for n in state.bodies if fnmatch.fnmatchcase(n, pattern))
        if pattern in state.bodies:
            return [pattern]
        if "." not in pattern:  # a model id: every body of that model
            return sorted(n for n in state.bodies if n.split(".", 1)[0] == pattern)
        return []

    @staticmethod
    def _sub(ref: str, subst: str | None) -> str:
        return subst if ref == "$" and subst is not None else ref

    def _touching(self, state: FieldState, body: str, other: str) -> tuple[bool, str]:
        near = set()
        for b in self._bodies(state, body) or [body]:
            near |= state.touching_any(b)
        if other == "anything":
            hits = near
        elif other == "equipment":
            eq = state.equipment()
            hits = {n for n in near if n in eq}
        elif other == "robot":
            hits = {n for n in near if n == "robot" or n.startswith("robot.")}
        elif other == "mat":
            hits = {n for n in near if n == "mat"}
        else:
            targets = set(self._bodies(state, other)) or {other}
            hits = near & targets
        return bool(hits), ", ".join(sorted(hits))

    def area_shape(self, state: FieldState, area: str) -> list[geo.Point] | None:
        a = self.env.areas.get(area)
        if a is None:
            return None
        if a.points is not None:
            return [tuple(p) for p in a.points]
        ref = a.model if "." in a.model else f"{a.model}.base"
        body = state.bodies.get(ref)
        if body is None:
            names = self._bodies(state, a.model)
            body = state.bodies.get(names[0]) if names else None
        if body is None:
            m = self.env.model(a.model.split(".")[0])
            if m is None or m.at is None:
                return None
            pos, rot = (m.at[0], m.at[1], 0.0), geo.rotation_z(m.at[2])
        else:
            pos, rot = body.position, np.asarray(body.rotation, float)
        c = rot @ np.asarray(a.box.center, float) + np.asarray(pos, float)
        box = geo.Box(tuple(c), tuple(s / 2 for s in a.box.size), rot)
        return box.footprint()

    def relation(self, state: FieldState, body: str, area: str) -> geo.Relation | None:
        if (body, area) in state.areas:
            return state.areas[(body, area)]
        b = state.bodies.get(body)
        shape = self.area_shape(state, area)
        if b is None or shape is None:
            return None
        return geo.relation(b.box().footprint(), shape)

    def dock_of(self, state: FieldState, model: str) -> str | None:
        docks = {**self.setup.docks, **state.docks}
        return next((d for d, m in docks.items() if m == model), None)

    # conditions

    def describe(self, c) -> str:
        if c.text:
            return c.text
        if isinstance(c, JointCond):
            if c.between:
                return f"{c.joint} between {c.between[0]:g} and {c.between[1]:g} {c.unit}"
            if c.above is not None and c.below is not None:
                return f"{c.joint} between {c.above:g} and {c.below:g} {c.unit}"
            if c.above is not None:
                return f"{c.joint} above {c.above:g} {c.unit}"
            return f"{c.joint} below {c.below:g} {c.unit}"
        if isinstance(c, OrientationCond):
            return f"{c.orientation} {c.axis} axis facing {c.facing}"
        if isinstance(c, TouchingCond):
            return f"{c.touching} {'touching' if c.value else 'not touching'} {c.other}"
        if isinstance(c, InAreaCond):
            how = {
                "completely": "completely in",
                "partly": "at least partly in",
                "outside": "completely outside",
            }[c.how]
            return f"{c.in_area} {how} {c.area}"
        if isinstance(c, AtStartCond):
            return f"{c.at_start} in its starting position"
        if isinstance(c, CountCond):
            return f"count of {c.count} where {self.describe(c.where)}"
        if isinstance(c, AnyTimeCond):
            return f"at any time: {self.describe(c.at_any_time)}"
        if isinstance(c, OneOfCond):
            return "only one of: " + "; ".join(self.describe(x) for x in c.one_of)
        if isinstance(c, AllCond):
            return " and ".join(self.describe(x) for x in c.all)
        if isinstance(c, ByDockCond):
            return f"depends on the dock {c.model} sits on"
        if isinstance(c, TeamPieceCond):
            return f"team piece {c.team_piece}: {self.describe(c.where)}"
        if isinstance(c, OpposingTeamCond):
            return "needs an opposing team"
        return "condition kind this app doesn't have"

    def check(
        self, c, state: FieldState, events: list[FieldEvent], key: str, subst: str | None = None
    ) -> CondResult:
        """Evaluate one condition. ``points`` is what it earns on its own if it passes."""
        r = self._check(c, state, events, key, subst)
        r.id = getattr(c, "id", None)
        if r.passed and getattr(c, "unless", None) is not None:
            u = self.check(c.unless, state, events, key + ".unless", subst)
            if u.passed:
                r.passed, r.points = False, 0
                r.measured = (
                    (r.measured + "; " if r.measured else "")
                    + "but "
                    + (u.text if not u.measured else f"{u.text} ({u.measured})")
                )
        if not r.passed:
            r.points = 0
        return r

    def _check(self, c, state, events, key, subst) -> CondResult:
        text = self.describe(c)
        if isinstance(c, UnknownCond):
            return CondResult(text, False, 0, NOT_SCORED, scored=False)
        if isinstance(c, OpposingTeamCond):
            return CondResult(text, False, 0, NOT_SCORED, scored=False)
        if isinstance(c, JointCond):
            name = self._sub(c.joint, subst)
            if name not in state.joints:
                return CondResult(text, False, 0, f"No reading for {name}")
            v = state.joints[name]
            lo, hi = c.between if c.between else (c.above, c.below)
            ok = (lo is None or v > lo) and (hi is None or v < hi)
            return CondResult(text, ok, c.points, f"{name} at {v:.0f} {c.unit}")
        if isinstance(c, OrientationCond):
            b = state.bodies.get(self._sub(c.orientation, subst))
            if b is None:
                return CondResult(text, False, 0, f"{c.orientation} isn't on the field")
            i, s = _AXES[c.axis]
            v = np.asarray(b.rotation, float)[:, i] * s
            ang = math.degrees(math.acos(max(-1.0, min(1.0, float(v @ _FACING[c.facing])))))
            return CondResult(
                text,
                ang <= c.within_deg,
                c.points,
                f"{ang:.0f} degrees off {c.facing}, needs within {c.within_deg:g}",
            )
        if isinstance(c, TouchingCond):
            body = self._sub(c.touching, subst)
            if not self._bodies(state, body):
                return CondResult(text, False, 0, f"{body} isn't on the field")
            hit, names = self._touching(state, body, self._sub(c.other, subst))
            meas = f"touching {names}" if hit else f"not touching {c.other}"
            return CondResult(text, hit == c.value, c.points, meas)
        if isinstance(c, InAreaCond):
            body = self._sub(c.in_area, subst)
            rel = self.relation(state, body, c.area)
            if rel is None:
                return CondResult(text, False, 0, f"{body} or {c.area} isn't on the field")
            ok = {
                "completely": rel == "completely",
                "partly": rel != "outside",
                "outside": rel == "outside",
            }[c.how]
            word = {"completely": "completely in", "partly": "partly in", "outside": "outside"}[rel]
            return CondResult(text, ok, c.points, f"{body} {word} {c.area}")
        if isinstance(c, AtStartCond):
            name = self._sub(c.at_start, subst)
            b = state.bodies.get(name)
            if b is None:
                return CondResult(text, False, 0, f"{name} isn't on the field")
            if b.start_position is None:
                return CondResult(text, False, 0, f"No start position for {name}")
            d = float(np.linalg.norm(np.subtract(b.position, b.start_position)))
            r0 = np.asarray(b.start_rotation if b.start_rotation is not None else np.eye(3))
            tr = float(np.trace(r0.T @ np.asarray(b.rotation, float)))
            ang = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
            ok = d <= c.within_mm and ang <= c.within_deg
            return CondResult(
                text,
                ok,
                c.points,
                f"{name} {d:.0f} mm and {ang:.0f} degrees from its start "
                f"position, needs within {c.within_mm:g} mm and "
                f"{c.within_deg:g} degrees",
            )
        if isinstance(c, CountCond):
            pats = [c.count] if isinstance(c.count, str) else c.count
            names = sorted({n for p in pats for n in self._bodies(state, p)})
            hits = [
                n for n in names if self.check(c.where, state, events, key + ".where", n).passed
            ]
            n = len(hits) if c.max is None else min(len(hits), c.max)
            need = c.at_least if c.at_least is not None else 1
            ok = n >= need
            pts = c.points_each * n if c.points_each else c.points
            return CondResult(text, ok, pts, f"{len(hits)} of {len(names)}")
        if isinstance(c, AnyTimeCond):
            happened = any(e.kind == "condition" and e.key == key and e.value for e in events)
            now = self.check(c.at_any_time, state, events, key + ".inner", subst).passed
            ok = happened or now
            when = next(
                (e.time_s for e in events if e.kind == "condition" and e.key == key and e.value),
                None,
            )
            meas = (
                f"happened at {when:.1f} s"
                if when is not None
                else ("true at the end" if now else "never happened")
            )
            return CondResult(text, ok, c.points, meas)
        if isinstance(c, AllCond):
            parts = [self.check(x, state, events, f"{key}.{i}", subst) for i, x in enumerate(c.all)]
            ok = all(p.passed for p in parts)
            scored = all(p.scored for p in parts)
            meas = "; ".join(p.measured for p in parts if p.measured)
            return CondResult(text, ok, c.points, meas, scored=scored)
        if isinstance(c, OneOfCond):
            parts = [
                self.check(x, state, events, f"{key}.{i}", subst) for i, x in enumerate(c.one_of)
            ]
            best = max((p for p in parts if p.passed), key=lambda p: p.points, default=None)
            if best is None:
                return CondResult(text, False, 0, "; ".join(p.measured for p in parts))
            return CondResult(text, True, best.points or c.points, f"{best.text} passes")
        if isinstance(c, ByDockCond):
            dock = self.dock_of(state, c.model)
            if dock is None:
                return CondResult(text, False, 0, f"{c.model} isn't on a dock")
            inner = c.by_dock.get(dock)
            if inner is None:
                return CondResult(text, False, 0, f"No condition for the {dock} dock")
            r = self.check(inner, state, events, f"{key}.{dock}", subst)
            return CondResult(
                f"{text} ({dock}): {r.text}",
                r.passed,
                c.points or r.points,
                r.measured,
                scored=r.scored,
            )
        if isinstance(c, TeamPieceCond):
            body = f"piece:{c.team_piece}"
            if body not in state.bodies:
                return CondResult(text, False, 0, f"No team piece in the {c.team_piece} slot")
            r = self.check(c.where, state, events, key + ".where", body)
            return CondResult(text, r.passed, c.points, r.measured)
        raise TypeError(f"unknown condition {type(c).__name__}")

    # missions

    def mission(self, m: Mission, state: FieldState, events: list[FieldEvent]) -> MissionResult:
        out = MissionResult(m.id, m.name, 0)
        if not m.score:
            # A mission listed from the rulebook whose conditions aren't written yet.
            out.not_scored = f"{m.id} isn't scored yet."
            return out
        unknown = [c for c in _walk(m.score + m.zero_if) if isinstance(c, UnknownCond)]
        if unknown:
            out.not_scored = (
                f"{m.id} uses a condition kind this app doesn't have. "
                "That mission won't be scored. Update the app."
            )
            out.conditions = [
                CondResult(self.describe(c), False, 0, NOT_SCORED, False) for c in m.score
            ]
            return out
        results = [self.check(c, state, events, f"{m.id}.score.{i}") for i, c in enumerate(m.score)]
        by_id = {c.id: r for c, r in zip(m.score, results, strict=True) if c.id}
        for c, r in zip(m.score, results, strict=True):
            if c.bonus_for:
                base = by_id.get(c.bonus_for)
                if base is None or not base.passed:
                    if r.passed:
                        r.measured += f"; needs {c.bonus_for} to pass first"
                    r.passed, r.points = False, 0
        out.conditions = results
        out.points = sum(r.points for r in results if r.passed)
        for i, z in enumerate(m.zero_if):
            r = self.check(z, state, events, f"{m.id}.zero_if.{i}")
            if r.passed:
                out.zeroed = f"{m.id} scores 0, because {r.text}."
                out.points = 0
                break
        if m.no_equipment and out.points:
            for model in m.models:
                hit, names = self._touching(state, model, "equipment")
                if hit:
                    out.zeroed = (
                        f"{m.id} scores 0, because a mission model that touches "
                        "your equipment when the match ends can't score for this "
                        f"mission ({model} touches {names})."
                    )
                    out.points = 0
                    break
        return out


def _walk(conds: Iterable) -> Iterable:
    for c in conds:
        if c is None:
            continue
        yield c
        for attr in ("where", "at_any_time", "unless"):
            sub = getattr(c, attr, None)
            if sub is not None:
                yield from _walk([sub])
        for attr in ("all", "one_of"):
            yield from _walk(getattr(c, attr, None) or [])
        if isinstance(c, ByDockCond):
            yield from _walk(c.by_dock.values())


def score(
    env: Environment,
    state: FieldState,
    events: list[FieldEvent] | None = None,
    setup: MatchSetup | None = None,
    tokens_left: int | None = None,
    inspection_points: int = 0,
) -> MatchScore:
    """Score every mission, then add the inspection points and the precision tokens."""
    s = Scorer(env, setup)
    events = events or []
    results = [s.mission(m, state, events) for m in env.missions]
    pts = 0
    if tokens_left is not None and env.rules.precision_tokens is not None:
        pts = env.rules.precision_tokens.points_for(tokens_left)
    return MatchScore(results, inspection_points, tokens_left, pts)


# --- the score of one run, for the test runner and the Program tab -----------------------


def environment_folder(path) -> Path | None:
    """The environment folder a field path names, or None for a mat image or no field.

    A test file's ``field`` and a project's ``environment`` setting may name the folder or
    its environment.yaml.
    """
    if path is None:
        return None
    p = Path(path)
    if p.is_file() and p.name == "environment.yaml":
        return p.parent
    if p.is_dir() and (p / "environment.yaml").is_file():
        return p
    return None


def summary(match: MatchScore) -> dict:
    """A MatchScore as plain data: total, points per mission id, and a list for display."""
    out = {
        "total": match.total,
        "missions": {m.id: m.points for m in match.missions},
        "list": [
            {
                "id": m.id,
                "name": m.name,
                "points": m.points,
                "not_scored": m.not_scored,
                "zeroed": m.zeroed,
                # What each condition asks for and whether it was done, for the Program
                # tab's score box.
                "conditions": [
                    {"text": c.text, "passed": c.passed, "points": c.points, "scored": c.scored}
                    for c in m.conditions
                ],
            }
            for m in match.missions
        ],
    }
    return out


def score_run(field_path, world=None, hub=None) -> dict | None:
    """Score the field at the end of a run. None when the field isn't an environment.

    A world whose ``field_state()`` or ``state()`` gives a FieldState is scored as it
    stands, with its ``field_events()`` or ``events()``. ``physics.field.FieldWorld`` has
    ``field_state``. Any other world is scored on the field as it was set up at the start
    of the match, with placeholder boxes for the model bodies: the MuJoCo world of a run on
    a mat image has no mission models. ``in_home`` is in the result only when the world
    gives a FieldState.
    """
    from robotbench.environment.field import StaticField
    from robotbench.environment.load import load

    folder = environment_folder(field_path)
    if folder is None:
        return None
    loaded = load(folder)
    get_state = getattr(world, "field_state", None) or getattr(world, "state", None)
    get_events = getattr(world, "field_events", None) or getattr(world, "events", None)
    state = get_state() if callable(get_state) else None
    if isinstance(state, FieldState):
        events = get_events() if callable(get_events) else []
        out = summary(score(loaded.env, state, events))
        out["in_home"] = state.home is not None
    else:
        st = StaticField(loaded, measure=False)
        st.step(0.0)
        out = summary(score(loaded.env, st.state(), st.events()))
        out["static_field"] = True
    out["environment"] = f"{loaded.env.season}, version {loaded.env.version}"
    return out


# --- watching conditions during a match ---------------------------------------------------


def watched(env: Environment) -> list[tuple[str, object]]:
    """Every "at any time" condition with the key its FieldEvents carry.

    Conditions inside a count or a team piece are evaluated per body, so they're watched
    with the body name: the key is the same and the physics reports any body.
    """
    out = []

    def visit(c, key):
        if c is None:
            return
        if isinstance(c, AnyTimeCond):
            out.append((key, c.at_any_time))
        if getattr(c, "unless", None) is not None:
            visit(c.unless, key + ".unless")
        if isinstance(c, AllCond):
            for i, x in enumerate(c.all):
                visit(x, f"{key}.{i}")
        if isinstance(c, OneOfCond):
            for i, x in enumerate(c.one_of):
                visit(x, f"{key}.{i}")
        if isinstance(c, ByDockCond):
            for d, x in c.by_dock.items():
                visit(x, f"{key}.{d}")
        if isinstance(c, CountCond | TeamPieceCond):
            visit(c.where, key + ".where")

    for m in env.missions:
        for i, c in enumerate(m.score):
            visit(c, f"{m.id}.score.{i}")
        for i, c in enumerate(m.zero_if):
            visit(c, f"{m.id}.zero_if.{i}")
    return out


class Watcher:
    """Turns FieldStates, one per hub tick, into "condition" FieldEvents."""

    def __init__(self, env: Environment, setup: MatchSetup | None = None):
        self.scorer = Scorer(env, setup)
        self.conditions = watched(env)
        self.last: dict[str, bool] = {}

    def observe(self, state: FieldState) -> list[FieldEvent]:
        out = []
        for key, cond in self.conditions:
            v = self.scorer.check(cond, state, [], key).passed
            if v != self.last.get(key, False):
                out.append(FieldEvent(state.time_s, "condition", key, v))
            self.last[key] = v
        return out
