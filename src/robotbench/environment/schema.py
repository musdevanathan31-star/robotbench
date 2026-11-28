"""The environment.yaml format: one FLL Challenge robot game as data.

An environment folder holds ``environment.yaml``, a ``models/`` folder with one TDL file per
mission model, and optionally ``mat.png``. The format follows the "FLL environments" section
of docs/virtual-environment.md and the Environment editor and Scoring conditions sections of
docs/ux/studio-ux.md. docs/build/environment.md lists every field.
"""

from __future__ import annotations

from typing import Annotated, Any, Literal

from pydantic import (
    BaseModel,
    ConfigDict,
    Discriminator,
    Field,
    Tag,
    field_validator,
    model_validator,
)

FORMAT = "0.1"  # the newest environment.yaml format this app reads

CheckedAt = Literal["inspection", "launch", "match", "end"]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", populate_by_name=True)


# --- table, mat and areas -----------------------------------------------------------------


class Table(_Strict):
    inside_mm: tuple[float, float] = Field(description="Inside size between the border walls")
    wall_height_mm: float = 64
    wall_thickness_mm: float = 38
    mat_align: Literal["bottom-center", "bottom-left", "center"] = "bottom-center"


class Mat(_Strict):
    image: str | None = Field(None, description="Image file in the folder, or none yet")
    size_mm: tuple[float, float] = Field(description="Printed size of the mat")
    reference_marks: dict[str, tuple[float, float]] = Field(
        default_factory=dict, description="Printed features with known positions, for photos"
    )


class ModelBox(_Strict):
    """A box fixed to a mission model, in the model's own frame: x along its heading, z up."""

    center: tuple[float, float, float]
    size: tuple[float, float, float]


class Arc(_Strict):
    """A pie slice outline, such as a quarter circle home area in a mat corner."""

    center: tuple[float, float]
    radius: float
    from_deg: float = 0
    to_deg: float = 90
    segments: int = 24


class Area(_Strict):
    kind: Literal["home", "launch", "scoring"] = "scoring"
    name: str | None = None
    points: list[tuple[float, float]] | None = None
    arc: Arc | None = Field(None, description="Pie slice; becomes the points when loaded")
    home: str | None = Field(None, description="For a launch area, the home section it's in")
    model: str | None = Field(None, description="For a box fixed to a model, the model id")
    box: ModelBox | None = None

    @model_validator(mode="after")
    def _shape(self):
        if self.arc is not None:
            if self.points is not None:
                raise ValueError("an area has either points or an arc, not both")
            from robotbench.environment.geometry import arc_polygon

            a = self.arc
            self.points = [
                (round(x, 1), round(y, 1))
                for x, y in arc_polygon(
                    a.center[0], a.center[1], a.radius, a.from_deg, a.to_deg, a.segments
                )
            ]
        if (self.points is None) == (self.box is None):
            raise ValueError("an area needs either points or a box fixed to a model")
        if self.box is not None and not self.model:
            raise ValueError("an area with a box needs the model it's fixed to")
        if self.points is not None and len(self.points) < 3:
            raise ValueError("an area outline needs at least 3 corners")
        return self


# --- mission models, docks, referee setup, variants ---------------------------------------

Mount = Literal["dual-lock", "loose", "dock", "fixed", "taped"]


class ModelEntry(_Strict):
    id: str = Field(description="Short id used in body names, such as m03")
    name: str
    file: str = Field(description="TDL file, relative to the environment folder")
    at: tuple[float, float, float] | None = Field(
        None, description="x mm, y mm, heading degrees on the mat; none until placed"
    )
    mount: Mount = "dual-lock"
    release_n: float | None = Field(None, description="Force that pulls a Dual Lock mount loose")
    dock: str | None = Field(None, description="For a mount 'dock', the dock it sits on")
    transcribed: bool = True
    bodies: dict[str, list[str]] = Field(
        default_factory=dict,
        description="Body name -> TDL part ids in that rigid body (empty until transcribed)",
    )
    joints: dict[str, str] = Field(
        default_factory=dict, description="Joint name -> TDL part id of the part that moves"
    )
    mission: str | None = None
    notes: str | None = None

    @model_validator(mode="after")
    def _mount(self):
        if self.mount == "dual-lock" and self.release_n is None:
            self.release_n = 15.0
        return self


class Dock(_Strict):
    id: str
    name: str
    model: str | None = Field(None, description="Model id of the dock itself, if it's modeled")
    accepts: list[str] = Field(description="Model ids that can sit on this dock")
    default: str | None = None


class RefereeChoice(_Strict):
    name: str
    at: tuple[float, float, float]


class RefereePiece(_Strict):
    """A piece the rulebook lets the referee place at random before a match."""

    body: str = Field(description="Body or model the referee places, such as m04.katydid")
    anywhere_mm: float | None = None
    turn_deg: float | None = None
    choices: list[RefereeChoice] = Field(default_factory=list)
    seat: str | None = Field(
        None,
        description="Part of the body that sits in its slot, such as the 2x4 plate that drops "
        "into a recess. A shuffle moves the body by its seat, and a turn goes about it.",
    )
    shuffle: str | None = Field(
        None,
        description="Pieces with the same shuffle name trade seats at random, as M04's leaves "
        "and katydid trade recesses in the nest.",
    )
    text: str | None = None


class VariantChange(_Strict):
    model: str
    mount: Mount | None = None
    at: tuple[float, float, float] | None = None


class Variant(_Strict):
    id: str
    name: str
    default: bool = False
    changes: list[VariantChange] = Field(default_factory=list)
    text: str | None = None


class TeamSlot(_Strict):
    id: str = Field(description="Slot name, such as keystone-species")
    name: str
    mission: str | None = None
    equipment: bool = Field(True, description="Counts as equipment at inspection")


# --- rules --------------------------------------------------------------------------------


class Inspection(_Strict):
    checked_at: Literal["inspection"] = "inspection"
    height_limit_mm: float = 305
    all_in_launch_areas: bool = True
    one_launch_area_points: int = 0
    controllers: int = 1
    motors: int | None = 4
    sensor_types: list[str] | None = None


class LaunchRule(_Strict):
    checked_at: Literal["launch"] = "launch"
    robot_in_launch_area: bool = True
    moved_objects_in_launch_area: bool = True


class HomeRule(_Strict):
    checked_at: Literal["match"] = "match"
    sections: list[str] = Field(default_factory=list)
    no_handing_between_sections: bool = True
    interruption_costs_token: bool = True
    stop_in_place_free: bool = Field(True, description="Last launch may stop in place")
    referee_takes_pieces: bool = Field(True, description="Pieces got outside home go to the ref")


class PrecisionTokens(_Strict):
    checked_at: Literal["end"] = "end"
    start: int = 6
    points: dict[int, int] = Field(description="Tokens left -> points")

    def points_for(self, left: int) -> int:
        return self.points.get(max(0, min(left, self.start)), 0)


class Rules(_Strict):
    match_seconds: float = 150
    inspection: Inspection = Field(default_factory=Inspection)
    launch: LaunchRule = Field(default_factory=LaunchRule)
    home: HomeRule = Field(default_factory=HomeRule)
    precision_tokens: PrecisionTokens | None = None
    no_equipment_constraint: Literal["end"] = Field(
        "end", description="When the No Equipment Constraint is checked"
    )
    notes: list[str] = Field(default_factory=list)


# --- scoring conditions -------------------------------------------------------------------


class _Cond(_Strict):
    id: str | None = None
    text: str | None = None
    points: int = 0
    bonus_for: str | None = Field(None, description="Id of the condition this bonus needs")
    unless: Condition | None = Field(None, description="The condition fails when this passes")


class JointCond(_Cond):
    joint: str
    above: float | None = None
    below: float | None = None
    between: tuple[float, float] | None = None
    unit: Literal["deg", "mm"] = "deg"

    @model_validator(mode="after")
    def _limits(self):
        if self.above is None and self.below is None and self.between is None:
            raise ValueError("a joint condition needs above, below or between")
        return self


Axis = Literal["x", "y", "z", "-x", "-y", "-z"]


class OrientationCond(_Cond):
    orientation: str = Field(description="Body")
    axis: Axis = Field("z", description="The body's own axis")
    facing: Literal["up", "down", "north", "south", "east", "west"] = "down"
    within_deg: float = 30


class TouchingCond(_Cond):
    touching: str = Field(description="Body")
    other: str = Field(description="Body, pattern, 'mat', 'equipment', 'robot' or 'anything'")
    value: bool = True


class InAreaCond(_Cond):
    in_area: str = Field(description="Body")
    area: str
    how: Literal["completely", "partly", "outside"] = "completely"


class AtStartCond(_Cond):
    at_start: str = Field(description="Body")
    within_mm: float = 10
    within_deg: float = 15


class CountCond(_Cond):
    count: str | list[str] = Field(description="Body name patterns, such as m02.seed-*")
    where: Condition = Field(description="Condition with $ for each counted body")
    points_each: int = 0
    at_least: int | None = None
    max: int | None = None


class AnyTimeCond(_Cond):
    at_any_time: Condition


class OneOfCond(_Cond):
    one_of: list[Condition]


class AllCond(_Cond):
    all: list[Condition]


class ByDockCond(_Cond):
    model: str = Field(description="Model id whose dock decides")
    by_dock: dict[str, Condition]


class TeamPieceCond(_Cond):
    team_piece: str = Field(description="Slot id")
    where: Condition = Field(description="Condition with $ for the piece body")


class OpposingTeamCond(_Cond):
    opposing_team: bool = True


class UnknownCond(BaseModel):
    """A condition kind this app doesn't have. The mission isn't scored."""

    model_config = ConfigDict(extra="allow")
    id: str | None = None
    text: str | None = None
    points: int = 0
    bonus_for: str | None = None


KIND_KEYS = (
    "joint",
    "orientation",
    "touching",
    "in_area",
    "at_start",
    "count",
    "at_any_time",
    "one_of",
    "all",
    "by_dock",
    "team_piece",
    "opposing_team",
)


def _kind(v: Any) -> str:
    if isinstance(v, BaseModel):
        return _TAGS.get(type(v), "unknown")
    if isinstance(v, dict):
        for k in KIND_KEYS:
            if k in v:
                return k
    return "unknown"


Condition = Annotated[
    Annotated[JointCond, Tag("joint")]
    | Annotated[OrientationCond, Tag("orientation")]
    | Annotated[TouchingCond, Tag("touching")]
    | Annotated[InAreaCond, Tag("in_area")]
    | Annotated[AtStartCond, Tag("at_start")]
    | Annotated[CountCond, Tag("count")]
    | Annotated[AnyTimeCond, Tag("at_any_time")]
    | Annotated[OneOfCond, Tag("one_of")]
    | Annotated[AllCond, Tag("all")]
    | Annotated[ByDockCond, Tag("by_dock")]
    | Annotated[TeamPieceCond, Tag("team_piece")]
    | Annotated[OpposingTeamCond, Tag("opposing_team")]
    | Annotated[UnknownCond, Tag("unknown")],
    Discriminator(_kind),
]

_TAGS = {
    JointCond: "joint",
    OrientationCond: "orientation",
    TouchingCond: "touching",
    InAreaCond: "in_area",
    AtStartCond: "at_start",
    CountCond: "count",
    AnyTimeCond: "at_any_time",
    OneOfCond: "one_of",
    AllCond: "all",
    ByDockCond: "by_dock",
    TeamPieceCond: "team_piece",
    OpposingTeamCond: "opposing_team",
}

for _m in (
    _Cond,
    JointCond,
    OrientationCond,
    TouchingCond,
    InAreaCond,
    AtStartCond,
    CountCond,
    AnyTimeCond,
    OneOfCond,
    AllCond,
    ByDockCond,
    TeamPieceCond,
    OpposingTeamCond,
):
    _m.model_rebuild()


class Mission(_Strict):
    id: str
    name: str
    models: list[str] = Field(default_factory=list, description="Mission model ids")
    no_equipment: bool = Field(False, description="The No Equipment Constraint applies")
    score: list[Condition] = Field(default_factory=list)
    zero_if: list[Condition] = Field(default_factory=list)
    notes: str | None = None


# --- the whole file -----------------------------------------------------------------------


class Environment(_Strict):
    environment: str = Field(FORMAT, description="Format version of this file")
    season: str
    version: int = Field(1, description="Raised by the coach when rules or models change")
    update: str | None = Field(None, description="The season update this file matches")
    table: Table
    mat: Mat
    areas: dict[str, Area] = Field(default_factory=dict)
    models: list[ModelEntry] = Field(default_factory=list)
    docks: list[Dock] = Field(default_factory=list)
    referee_setup: list[RefereePiece] = Field(default_factory=list)
    variants: list[Variant] = Field(default_factory=list)
    rules: Rules = Field(default_factory=Rules)
    team_pieces: list[TeamSlot] = Field(default_factory=list)
    missions: list[Mission] = Field(default_factory=list)

    @field_validator("environment", mode="before")
    @classmethod
    def _fmt(cls, v):
        return str(v)

    @field_validator("areas", mode="before")
    @classmethod
    def _short_areas(cls, v):
        """Accept the short form ``home-left: [[x, y], ...]`` from the plan."""
        if not isinstance(v, dict):
            return v
        out = {}
        for name, a in v.items():
            if isinstance(a, list):
                kind = (
                    "home"
                    if name.startswith("home")
                    else ("launch" if name.startswith("launch") else "scoring")
                )
                a = {"kind": kind, "points": a}
            out[name] = a
        return out

    def model(self, mid: str) -> ModelEntry | None:
        return next((m for m in self.models if m.id == mid), None)

    def mission(self, mid: str) -> Mission | None:
        return next((m for m in self.missions if m.id == mid), None)

    def homes(self) -> list[str]:
        return [n for n, a in self.areas.items() if a.kind == "home"]

    def launch_areas(self) -> list[str]:
        return [n for n, a in self.areas.items() if a.kind == "launch"]

    def mat_offset(self) -> tuple[float, float]:
        """Where the mat's bottom left corner sits inside the walls, in mm."""
        W, H = self.table.inside_mm
        w, h = self.mat.size_mm
        if self.table.mat_align == "bottom-left":
            return 0.0, 0.0
        if self.table.mat_align == "center":
            return (W - w) / 2, (H - h) / 2
        return (W - w) / 2, 0.0

    def default_variant(self) -> str | None:
        d = next((v for v in self.variants if v.default), None)
        return d.id if d else (self.variants[0].id if self.variants else None)

    def default_docks(self) -> dict[str, str]:
        return {d.id: d.default for d in self.docks if d.default}
