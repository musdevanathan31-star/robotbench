"""The field state and events that the scoring and the match rules read.

The physics session produces these (SIM-31 and SIM-32 in docs/simulator-requirements.md):
one FieldState per hub tick, or at least at the end of each launch and the match, and a
FieldEvent for each watched condition that changes, each unplanned contact, a stuck robot
and a tip. Tests and the environment editor's "Check scoring" mode build them by hand.

Body names are "<model id>.<body>" for mission model bodies and loose pieces (``m03.rock``,
``m02.seed-1``), "robot" or "robot.<part>" for the robot, "<attachment>.<part>" for
attachments, "piece:<slot>" for a team-built piece, and "mat" for the mat. Joint names are
"<model id>.<joint>" (``m03.flag``), in degrees for a hinge and mm for a slide.

Coordinates are the mat coordinates in ``geometry``: mm from the mat's bottom left corner, z
up.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal

import numpy as np

from robotbench.environment.geometry import Box, Relation

BodyKind = Literal["model", "piece", "robot", "equipment", "team-piece", "mat", "wall"]


@dataclass
class BodyState:
    """One rigid body: where it is now and where it was when the match started.

    ``position`` and ``rotation`` give the body frame in mat coordinates. ``half`` is the
    half size of the body's box along the body frame axes, centered on ``position``, which
    the area tests use. ``start_position`` and ``start_rotation`` are the pose after the
    referee setup was applied, before the first launch.
    """

    name: str
    position: tuple[float, float, float]
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    half: tuple[float, float, float] = (5.0, 5.0, 5.0)
    kind: BodyKind = "model"
    start_position: tuple[float, float, float] | None = None
    start_rotation: np.ndarray | None = None

    @property
    def model(self) -> str:
        """The mission model or attachment the body belongs to: the text before the dot."""
        return self.name.split(".", 1)[0]

    @property
    def is_equipment(self) -> bool:
        return self.kind in ("robot", "equipment", "team-piece")

    def box(self) -> Box:
        return Box(self.position, self.half, np.asarray(self.rotation, float), self.name)

    def start_box(self) -> Box | None:
        if self.start_position is None:
            return None
        r = self.start_rotation if self.start_rotation is not None else np.eye(3)
        return Box(self.start_position, self.half, np.asarray(r, float), self.name)


@dataclass
class FieldState:
    """Everything the scoring and the rules read at one moment of a match.

    ``areas`` is optional. When the physics reports the relation of a body to an area, the
    scoring uses it. Otherwise the scoring computes it from the body's box.
    ``docks`` maps each dock id to the model on it, as the match setup chose.
    """

    time_s: float = 0.0
    bodies: dict[str, BodyState] = field(default_factory=dict)
    joints: dict[str, float] = field(default_factory=dict)
    contacts: set[frozenset[str]] = field(default_factory=set)
    areas: dict[tuple[str, str], Relation] = field(default_factory=dict)
    docks: dict[str, str] = field(default_factory=dict)
    home: str | None = None  # home section holding the robot and all it touches, or None
    tipped: bool = False

    def add(self, body: BodyState) -> BodyState:
        self.bodies[body.name] = body
        return body

    def touch(self, a: str, b: str) -> None:
        self.contacts.add(frozenset((a, b)))

    def touching(self, a: str, b: str) -> bool:
        return frozenset((a, b)) in self.contacts

    def touching_any(self, a: str) -> set[str]:
        """Every body that touches a."""
        out = set()
        for pair in self.contacts:
            if a in pair:
                out |= pair - {a}
        return out

    def equipment(self) -> set[str]:
        return {n for n, b in self.bodies.items() if b.is_equipment}


EventKind = Literal[
    "condition",
    "contact",
    "stuck",
    "tipped",
    "wheel-lift",
    "snag",
    "release",
    "latch",
    "launch",
    "home",
    "interruption",
    "dropped",
]


@dataclass
class FieldEvent:
    """Something that happened during a match.

    ``kind`` "condition" means a watched scoring condition became true (``value`` True) or
    false again. ``key`` names the condition, as ``scoring.watched`` lists it. The other
    kinds come from the physics: "contact" is an unplanned hit (SIM-47) with the bodies and
    the peak force, "stuck" and "tipped" are robot states, "wheel-lift" is a tire off the
    mat (``key`` the tire), "snag" is an arm motor held at its torque limit by the field,
    "release" is a model let go by its Dual Lock or dock (``key`` the model), "latch" is a
    mission model's latch passing its detent (``key`` the joint), and "dropped" is
    equipment that left the robot.
    """

    time_s: float
    kind: EventKind
    key: str = ""
    value: bool = True
    bodies: tuple[str, ...] = ()
    peak_force_n: float | None = None
    text: str = ""


@dataclass
class MatchSetup:
    """The choices made before a match: docks, variant, referee setup and team pieces."""

    docks: dict[str, str] = field(default_factory=dict)  # dock id -> model id
    variant: str | None = None
    referee_setup: int | None = None  # setup number; None is the standard setup
    team_pieces: dict[str, str] = field(default_factory=dict)  # slot -> file in pieces/
