"""Season fields made from the VirtualSpike project's field files.

VirtualSpike (github.com/tools-for-fll/VirtualSpike, BSD-3-Clause) places each season's
mission models with a ``models/<year>/field.json``. Its scene is three.js in inches: the
origin is the middle of the table, x runs east, y up and z south (toward the home side), and
the inside of the walls is 93 x 45 in. The mat lies against the south wall, centered east
to west ("position": "sc"). A model's LDraw file is turned by pi about x and then by ``r``
degrees about y, so LDraw +X ends up along mat +x and LDraw +Z along mat +y at ``r`` = 0, and
a positive ``r`` turns the model clockwise seen from above.

``pose`` turns one entry into this repository's ``at: [x, y, heading]``: mm from the mat's
bottom-left corner, heading counterclockwise. ``write_season`` writes a season folder:
``environment.yaml`` and the models, copied from the TDL imports in
``examples/library/github-tools-for-fll--VirtualSpike/``, which keep each LDraw file's origin.

Run ``uv run python -m robotbench.environment.virtualspike <VirtualSpike checkout>`` to write
the three folders again. The checkout needs ``models/<year>/field.json``.
"""

from __future__ import annotations

import json
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path

INCH = 25.4
TABLE_IN = (93.0, 45.0)  # inside of VirtualSpike's walls


def pose(entry: dict, mat_width_in: float) -> tuple[float, float, float]:
    """(x mm, y mm, heading deg) on the mat for one field.json model entry.

    A list of headings (the krill, where VirtualSpike picks one at random) takes the first,
    and "random" (the loose coral segments) takes 0.
    """
    r = entry.get("r", 0)
    if isinstance(r, list):
        r = r[0]
    elif not isinstance(r, (int, float)):
        r = 0.0
    x = (float(entry["x"]) + mat_width_in / 2) * INCH
    y = (TABLE_IN[1] / 2 - float(entry["z"])) * INCH
    return round(x, 1), round(y, 1), round((-float(r)) % 360, 2)


@dataclass
class Piece:
    """One field.json model as an environment.yaml model entry."""

    file: str  # VirtualSpike file name, such as Dragon.ldr
    id: str
    name: str
    mission: str
    index: int = 0  # which entry with this file name, for files used more than once
    note: str | None = None


@dataclass
class Season:
    key: str  # folder name under examples/environments
    year: str  # VirtualSpike's models/<year>
    season: str
    pieces: list[Piece]
    header: str  # environment.yaml above the models: comments, table, mat and areas
    tail: str = ""  # environment.yaml below the models: rules and missions


def _slug(ldr: str) -> str:
    return ldr.removesuffix(".ldr").lower()


def model_lines(season: Season, fieldjson: dict) -> list[str]:
    width = float(fieldjson["mat"]["width"])
    seen: dict[str, int] = {}
    entries: dict[tuple[str, int], dict] = {}
    for e in fieldjson["models"]:
        if e.get("skip"):
            continue
        n = seen.get(e["filename"], 0)
        seen[e["filename"]] = n + 1
        entries[(e["filename"], n)] = e
    out = []
    for p in season.pieces:
        e = entries[(p.file, p.index)]
        x, y, h = pose(e, width)
        loose = bool(e.get("game_piece"))
        parts = [
            f"id: {p.id}",
            f"name: {json.dumps(p.name)}",
            f"mission: {p.mission}",
            f"file: models/{_slug(p.file)}.tdl.yaml",
            f"at: [{x:g}, {y:g}, {h:g}]",
        ]
        if loose:
            parts.append("mount: loose")
        parts.append("bodies: {base: []}")
        line = "  - {" + ", ".join(parts)
        if p.note:
            line += f",\n     notes: \"{p.note}\""
        out.append(line + "}")
    return out


def write_season(season: Season, vs_root: Path, library: Path, out: Path) -> None:
    fieldjson = json.loads((vs_root / "models" / season.year / "field.json").read_text())
    (out / "models").mkdir(parents=True, exist_ok=True)
    for f in sorted({p.file for p in season.pieces}):
        src = library / f"models-{season.year}-{_slug(f)}.tdl.yaml"
        shutil.copy2(src, out / "models" / f"{_slug(f)}.tdl.yaml")
    text = season.header.rstrip() + "\n\n"
    text += "models:\n" + "\n".join(model_lines(season, fieldjson)) + "\n"
    if season.tail.strip():
        text += "\n" + season.tail.strip() + "\n"
    (out / "environment.yaml").write_text(text, encoding="utf-8")


def main(argv: list[str]) -> int:
    from robotbench.environment.seasons_vs import SEASONS

    vs_root = Path(argv[0])
    repo = Path(__file__).resolve().parents[3]
    library = repo / "examples" / "library" / "github-tools-for-fll--VirtualSpike"
    for s in SEASONS:
        write_season(s, vs_root, library, repo / "examples" / "environments" / s.key)
        print("wrote", s.key)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
