"""The field at the start of a match, and the world interface the match runner calls.

``start_state`` builds a FieldState with every mission model body standing where the
environment places it, its box measured from the TDL file. It's what the environment
editor's "Check scoring" mode starts from, and what a world without field contact reports.

``FieldWorld`` is the interface from SIM-38 in docs/simulator-requirements.md, which the
physics session builds. Until it exists, ``StaticField`` stands in: the robot is set where
``place_robot`` puts it, the models don't move, and ``state`` and ``events`` report that
field. It's enough for launch checks, inspection, plan checks and "Check scoring".
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from technik.environment import boxes as bx
from technik.environment import geometry as geo
from technik.environment.load import Loaded
from technik.environment.schema import ModelEntry
from technik.environment.scoring import Watcher
from technik.environment.state import BodyState, FieldEvent, FieldState, MatchSetup

PLACEHOLDER_HALF = (10.0, 10.0, 10.0)  # box for a body of a model not transcribed yet


def model_pose(loaded: Loaded, m: ModelEntry, setup: MatchSetup) -> tuple[float, float,
                                                                         float] | None:
    """Where a model sits: its own position, or its dock's for a model on a dock."""
    env = loaded.env
    variant = next((v for v in env.variants if v.id == (setup.variant or
                                                         env.default_variant())), None)
    if variant:
        for ch in variant.changes:
            if ch.model == m.id and ch.at is not None:
                return ch.at
    if m.mount == "dock":
        docks = setup.docks or env.default_docks()
        dock = next((d for d, mid in docks.items() if mid == m.id), None)
        d = next((x for x in env.docks if x.id == dock), None)
        if d is None or d.model is None:
            return None
        dm = env.model(d.model)
        return dm.at if dm else None
    return m.at


def body_boxes(loaded: Loaded, m: ModelEntry) -> dict[str, geo.Box]:
    """One box per declared body, in the model's own frame (mm, z up, on the mat).

    A body is every rigid group that holds one of the part ids it lists. Rigid groups no
    declared body names go to the body called "base", if there is one.
    """
    from technik.solve.mechanism import analyze
    from technik.tdl import assemble

    asm = assemble.load(loaded.path(m.file))
    mech = analyze(asm)
    local = {b.name: b for b in bx.local_boxes(asm)}
    by_inst = {inst.id: local.get(bx.part_name(inst)) for inst in asm.placed()}
    groups: dict[str, set[int]] = {}
    for name, parts in m.bodies.items():
        for p in parts:
            if (p, "main") in mech.group_of:
                groups.setdefault(name, set()).add(mech.group(p))
    claimed = set().union(*groups.values()) if groups else set()
    if "base" in m.bodies:
        groups.setdefault("base", set()).update(
            g for g in range(len(mech.bodies)) if g not in claimed)
    all_boxes = [b for b in by_inst.values() if b is not None]
    dz = -min(b.bottom() for b in all_boxes) if all_boxes else 0.0
    out = {}
    for name, gs in groups.items():
        parts = [by_inst.get(iid) for g in gs for iid, _ in mech.bodies[g]]
        parts = [p for p in parts if p is not None]
        if parts:
            whole = bx.overall(parts, f"{m.id}.{name}")
            c = np.asarray(whole.center) + np.array([0.0, 0.0, dz])
            out[name] = geo.Box(tuple(c), whole.half, whole.rotation, whole.name)
    return out


def start_state(loaded: Loaded, setup: MatchSetup | None = None,
                measure: bool = True) -> FieldState:
    """The field before the first launch, with every placed model's bodies.

    With ``measure`` False, or for a model not transcribed yet, each body gets a small
    placeholder box at the model's position, which is enough for the scoring to name it.
    """
    env = loaded.env
    setup = setup or MatchSetup(docks=env.default_docks(), variant=env.default_variant())
    st = FieldState(docks=dict(setup.docks or env.default_docks()))
    for m in env.models:
        pose = model_pose(loaded, m, setup)
        if pose is None:
            continue
        x, y, h = pose
        r = geo.rotation_z(h)
        measured: dict[str, geo.Box] = {}
        if measure and m.transcribed and loaded.path(m.file).exists():
            measured = body_boxes(loaded, m)
        for name in m.bodies:
            b = measured.get(name)
            if b is None:
                box = geo.Box((x, y, PLACEHOLDER_HALF[2]), PLACEHOLDER_HALF, r)
            else:
                box = b.moved(x, y, h)
            p = tuple(float(v) for v in box.center)
            rot = np.asarray(box.rotation, float)
            kind = "piece" if m.mount == "loose" else "model"
            st.add(BodyState(f"{m.id}.{name}", p, rot, box.half, kind, p, rot.copy()))
            if box.bottom() <= 1.0:
                st.touch(f"{m.id}.{name}", "mat")
        for j in m.joints:
            st.joints[f"{m.id}.{j}"] = 0.0
    return st


class FieldWorld(Protocol):
    """What the app needs from a world on a field (SIM-38). Names may change."""

    def reset(self, seed: int | None = None, referee_setup: int | None = None,
              docks: dict[str, str] | None = None, variant: str | None = None,
              random_changes: dict | None = None) -> None: ...

    def step(self, dt: float, refs: dict[str, tuple[float, float]]) -> None: ...

    def state(self) -> FieldState: ...

    def events(self) -> list[FieldEvent]: ...

    def place_robot(self, pose: tuple[float, float, float], attachments: list[str]) -> None:
        ...


@dataclass
class StaticField:
    """A FieldWorld with no contact: models stay put and the robot is set by hand."""

    loaded: Loaded
    robot_boxes: list[geo.Box] = field(default_factory=list)  # robot frame, mm
    setup: MatchSetup | None = None
    measure: bool = True
    time_s: float = 0.0
    _state: FieldState | None = None
    _events: list[FieldEvent] = field(default_factory=list)

    def __post_init__(self):
        self.reset()

    def reset(self, seed=None, referee_setup=None, docks=None, variant=None,
              random_changes=None) -> None:
        env = self.loaded.env
        base = self.setup or MatchSetup(docks=env.default_docks(),
                                        variant=env.default_variant())
        self.setup = MatchSetup(docks=docks or base.docks, variant=variant or base.variant,
                                referee_setup=referee_setup, team_pieces=base.team_pieces)
        self._state = start_state(self.loaded, self.setup, self.measure)
        self._watch = Watcher(env, self.setup)
        self._events = []
        self.time_s = 0.0

    def step(self, dt: float, refs=None) -> None:
        self.time_s += dt
        self._state.time_s = self.time_s
        self._events += self._watch.observe(self._state)

    def place_robot(self, pose, attachments=()) -> None:
        x, y, h = pose
        placed = bx.place(self.robot_boxes, x, y, h) if self.robot_boxes else []
        for n in [n for n in self._state.bodies if n == "robot" or n.startswith("robot.")]:
            del self._state.bodies[n]
        if placed:
            whole = bx.overall(placed, "robot")
            self._state.add(BodyState("robot", whole.center, np.asarray(whole.rotation),
                                      whole.half, "robot"))

    def state(self) -> FieldState:
        return self._state

    def events(self) -> list[FieldEvent]:
        out, self._events = self._events, []
        return out
