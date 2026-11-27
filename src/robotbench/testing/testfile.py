"""Test files: what to run, where, for how long, the checks and the random changes.

The format is the plan's (docs/virtual-environment.md, "Test files") with the UX spec's
additions (docs/ux/studio-ux.md, "Test file additions"): ``kind``, ``attachments``,
``program_start``, ``referee_setup`` and ``variants``. Paths are relative to the test file.

``field`` is an environment folder or file, or a mat image. With a mat image, ``mat_size_mm``
gives its printed size (default 1200 x 900). Mat coordinates are in millimeters from the
mat's bottom-left corner, x to the right and y up. A start ``heading`` of 0 faces the robot
along +x, and 90 faces it along +y.

The start ``x`` and ``y`` place the center of the hub, seen from above. ``point`` names a
part (such as a color sensor) to place there instead; for a sensor that looks down, its
spot on the mat is placed. ``point: wheels`` places the middle between the two drive wheels,
which is the point the studio's start positions (positions.yaml) give.

``attachments`` lists attachment files, each a path or ``{file, mount}`` with the mount
statements of positions.yaml, where ``ATT`` names the attachment. The run mounts them on the
model as the Program tab does. ``position`` is the name of the start position a test was
made from, kept so the Tests tab can show it.

``compare`` lists more programs to run the same way, each ``{name, program}``, and
``program_name`` names the main program. The report then gives each program's pass count
side by side, such as "Without the gyro: 7 of 10. With the gyro: 9 of 10." Every program
gets the same random changes in run i, so the counts compare fairly.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from robotbench.testing.changes import Settings

CHECK_KINDS = ("score", "total", "robot_end", "no_tip", "robot_in_home")
MAT_SUFFIXES = (".png", ".jpg", ".jpeg", ".webp", ".bmp")


class TestFileError(ValueError):
    __test__ = False  # not a pytest test class


@dataclass
class Start:
    x: float = 0.0  # mm on the mat
    y: float = 0.0
    heading: float = 0.0  # degrees, 0 along +x, counterclockwise
    area: str | None = None
    point: str | None = None
    arms: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        d = {"x": self.x, "y": self.y, "heading": self.heading}
        for k in ("area", "point"):
            if getattr(self, k):
                d[k] = getattr(self, k)
        if self.arms:
            d["arms"] = self.arms
        return d


@dataclass
class Check:
    kind: str
    params: dict

    def label(self) -> str:
        """The check as a student reads it, such as "M01 scores at least 20"."""
        p = self.params
        if self.kind == "score":
            return f"{p['mission'].upper()} scores at least {p['at_least']:g}"
        if self.kind == "total":
            return f"The match scores at least {p['at_least']:g}"
        if self.kind == "robot_end":
            return f"The robot ends within {p['within_mm'] / 10:g} cm of the spot"
        if self.kind == "no_tip":
            return "The robot doesn't tip over"
        return "The robot ends in home"

    def to_dict(self) -> dict:
        return {"kind": self.kind, **self.params}


@dataclass
class TestSpec:
    __test__ = False  # not a pytest test class

    path: Path | None
    version: str
    kind: str
    model: Path | None
    program: Path | None
    field: Path | None
    mat_size_mm: tuple[float, float]
    start: Start
    seconds: float
    checks: list[Check]
    runs: int
    settings: Settings
    name: str = "Untitled test"
    seed: int = 1
    attachments: list[Path] = field(default_factory=list)
    mounts: list[list[str]] = field(default_factory=list)  # per attachment, its mount statements
    position: str | None = None
    program_start: list[str] = field(default_factory=list)
    referee_setup: str = "random"
    variants: list[str] = field(default_factory=list)
    match: Path | None = None
    program_name: str | None = None
    compare: list[tuple[str, Path]] = field(default_factory=list)  # (name, program)
    raw: dict = field(default_factory=dict)

    def with_program(self, program: Path, name: str | None = None) -> TestSpec:
        """The same test with another program, for one side of a comparison."""
        from dataclasses import replace

        return replace(self, program=program, program_name=name, compare=[])

    @property
    def field_is_mat(self) -> bool:
        return self.field is not None and self.field.suffix.lower() in MAT_SUFFIXES

    def to_dict(self) -> dict:
        """The test as the runner read it, with absolute paths, for the report."""

        def s(p):
            return str(p) if p is not None else None

        return {
            "name": self.name,
            "test": self.version,
            "kind": self.kind,
            "model": s(self.model),
            "attachments": [
                {"file": s(a), "mount": list(m)}
                for a, m in zip(self.attachments, self.mounts, strict=True)
            ],
            "position": self.position,
            "program": s(self.program),
            "field": s(self.field),
            "mat_size_mm": list(self.mat_size_mm),
            "start": self.start.to_dict(),
            "program_start": self.program_start,
            "seconds": self.seconds,
            "checks": [c.to_dict() for c in self.checks],
            "runs": self.runs,
            "seed": self.seed,
            "random_changes": self.settings.to_dict(),
            "referee_setup": self.referee_setup,
            "variants": self.variants,
            "match": s(self.match),
            "program_name": self.program_name,
            "compare": [{"name": n, "program": s(q)} for n, q in self.compare],
        }


def _check(item) -> Check:
    if not isinstance(item, dict) or not item:
        raise TestFileError(f"A check must be a mapping, such as {{no_tip: true}}, not {item!r}.")
    item = dict(item)
    if "score" in item:
        return Check(
            "score", {"mission": str(item["score"]), "at_least": float(item.get("at_least", 0))}
        )
    if "total" in item:
        v = item["total"]
        at_least = v.get("at_least", 0) if isinstance(v, dict) else item.get("at_least", v)
        return Check("total", {"at_least": float(at_least)})
    if "robot_end" in item:
        v = item["robot_end"] or {}
        try:
            return Check(
                "robot_end",
                {
                    "x": float(v["x"]),
                    "y": float(v["y"]),
                    "within_mm": float(v.get("within_mm", 30)),
                },
            )
        except KeyError as e:
            raise TestFileError(f"robot_end needs x and y, missing {e}.") from None
    if "no_tip" in item:
        return Check("no_tip", {"max_tilt_deg": float(item.get("max_tilt_deg", 45))})
    if "robot_in_home" in item or "end_in_home" in item:
        return Check("robot_in_home", {})
    raise TestFileError(
        f"Unknown check {item!r}. The checks are score, total, robot_end, no_tip and robot_in_home."
    )


def _compare(item, p) -> tuple[str, Path]:
    if not isinstance(item, dict) or not item.get("program"):
        raise TestFileError(
            "Each compare item needs a program, such as "
            f"{{name: With the gyro, program: x.llsp3}}, not {item!r}."
        )
    prog = p(item["program"])
    return str(item.get("name") or prog.stem), prog


def parse(data: dict, base: Path | None = None, path: Path | None = None) -> TestSpec:
    if not isinstance(data, dict) or "test" not in data:
        raise TestFileError("A test file starts with 'test: 0.2'.")
    base = base or Path.cwd()

    def p(v) -> Path | None:
        return None if v in (None, "") else (base / str(v)).resolve()

    kind = str(data.get("kind", "run"))
    if kind not in ("run", "match"):
        raise TestFileError(f"kind is run or match, not {kind!r}.")
    st = data.get("start") or {}
    start = Start(
        x=float(st.get("x", 0)),
        y=float(st.get("y", 0)),
        heading=float(st.get("heading", 0)),
        area=st.get("area"),
        point=st.get("point"),
        arms=dict(st.get("arms") or {}),
    )
    size = data.get("mat_size_mm") or (1200, 900)
    ps = data.get("program_start") or []
    atts = [a if isinstance(a, dict) else {"file": a} for a in data.get("attachments") or []]
    spec = TestSpec(
        path=path,
        version=str(data["test"]),
        kind=kind,
        model=p(data.get("model")),
        program=p(data.get("program")),
        field=p(data.get("field")),
        mat_size_mm=(float(size[0]), float(size[1])),
        start=start,
        seconds=float(data.get("seconds", 30)),
        checks=[_check(c) for c in data.get("checks") or []],
        runs=int(data.get("runs", 20)),
        settings=Settings.from_dict(data.get("random_changes")),
        name=str(
            data.get("name") or (path.stem.removesuffix(".test") if path else "Untitled test")
        ),
        seed=int(data.get("seed", 1)),
        attachments=[p(a.get("file")) for a in atts],
        mounts=[[str(x) for x in a.get("mount") or []] for a in atts],
        position=data.get("position") or None,
        program_start=[str(x) for x in (ps if isinstance(ps, list) else [ps])],
        referee_setup=str(data.get("referee_setup", "random")),
        variants=[str(v) for v in data.get("variants") or []],
        match=p(data.get("match")),
        program_name=str(data["program_name"]) if data.get("program_name") else None,
        compare=[_compare(c, p) for c in data.get("compare") or []],
        raw=data,
    )
    if spec.runs < 0:
        raise TestFileError("runs can't be negative.")
    if spec.kind == "run":
        missing = [k for k in ("model", "program") if getattr(spec, k) is None]
        if missing:
            raise TestFileError(f"A run test needs {' and '.join(missing)}.")
    elif spec.match is None:
        raise TestFileError("A match test needs match: with the match plan file.")
    return spec


def load(path: str | Path) -> TestSpec:
    from ruamel.yaml import YAML

    path = Path(path).resolve()
    data = YAML(typ="safe").load(path.read_text(encoding="utf-8"))
    return parse(data, path.parent, path)
