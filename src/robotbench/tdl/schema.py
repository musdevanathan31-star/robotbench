"""Pydantic models of the TDL format, used to export a JSON Schema.

The validator in ``tdl.parse`` and ``tdl.assemble`` doesn't use these models, because it
needs line numbers and readable messages. The schema is for structured LLM output and for
editors that validate YAML against a JSON Schema.
"""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

Ref = str
Station = float
Side = Literal["+", "-"]


class _Opts(BaseModel):
    model_config = ConfigDict(extra="forbid")
    side: Side | None = Field(None, description="Side of the fixed connector for the moving part")
    angle: float | None = Field(None, description="Starting angle of a turning joint, degrees")
    spin: float | None = Field(None, description="Turn about the connector axis, degrees")
    flip: bool | None = Field(None, description="Reverse the male part end for end")
    slide: bool | None = Field(None, description="Let an axle slide in a round hole")
    drive: bool | None = Field(None, description="Input joint for animation")
    step: bool | None = Field(None, description="Start a new build step here")


class Insert(_Opts):
    insert: Ref = Field(description="Male part or part.connector")
    into: Ref | list[Ref] = Field(description="One or more holes, as part.connector")
    at: Station | list[Station] | None = Field(None, description="Station(s) in studs")


class Mount(_Opts):
    mount: Ref = Field(description="Part with the hole, or part.hole")
    on: Ref = Field(description="Male part or part.connector")
    at: Station | None = None


class Join(_Opts):
    join: list[Ref] = Field(min_length=2, max_length=2, description="Two holes")
    with_: str | None = Field(None, alias="with", description="Pin or axle catalog name")


class Stack(_Opts):
    stack: list[Ref] = Field(min_length=2, description="Holes in order along one pin or axle")
    with_: str | None = Field(None, alias="with")


class Pose(BaseModel):
    pos: list[float] = Field(default=[0, 0, 0], min_length=3, max_length=3)
    rot: list[float] = Field(default=[0, 0, 0], min_length=3, max_length=3)


class Place(BaseModel):
    model_config = ConfigDict(extra="forbid")
    place: str
    pose: Pose
    step: bool | None = None


class Mesh(BaseModel):
    model_config = ConfigDict(extra="forbid")
    mesh: list[str] = Field(min_length=2, max_length=2)
    step: bool | None = None


class Use(BaseModel):
    model_config = ConfigDict(extra="forbid")
    use: str
    as_: str | None = Field(None, alias="as")
    pose: Pose | None = None
    step: bool | None = None


class StepMarker(BaseModel):
    model_config = ConfigDict(extra="forbid")
    step: Literal[True]


Statement = Insert | Mount | Join | Stack | Place | Mesh | Use | StepMarker


class PartSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")
    part: str = Field(description="Catalog name such as beam-15, or ldraw:<number>")
    color: str | int | None = Field(None, description="LDraw color name or code")
    hidden: bool | None = None


class Subassembly(BaseModel):
    parts: dict[str, PartSpec | str]
    connect: list[Statement] = []
    ports: dict[str, Ref] = {}
    anchor: str | None = None


class Electronics(BaseModel):
    hub: str | None = None
    ports: dict[Literal["A", "B", "C", "D", "E", "F"], str] = {}


class TDL(BaseModel):
    model_config = ConfigDict(extra="forbid", title="TDL 0.1")
    tdl: Literal["0.1", 0.1]
    name: str | None = None
    description: str | None = None
    notes: str | None = None
    parts: dict[str, PartSpec | str]
    anchor: str | None = None
    connect: list[Statement] = []
    imports: dict[str, str] = {}
    subassemblies: dict[str, Subassembly] = {}
    ports: dict[str, Ref] = {}
    electronics: Electronics | None = None
    program: dict | str | None = None
    mount: list[Statement] = Field(
        [],
        description="In an attachment: the statements that hold it on the robot, in the "
        "robot file's names, with ATT for the attachment",
    )


def json_schema() -> dict:
    return TDL.model_json_schema(by_alias=True)
