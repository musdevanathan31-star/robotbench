"""Project folders for the studio app.

A project is an ordinary folder, so a team can keep it in git or copy it to a USB stick:

    project.yaml          name, environment folder and version, last choices
    robot.tdl.yaml        the robot
    attachments/          one TDL file per attachment, in the robot's coordinates
    jigs/                 passive models placed in home
    pieces/               team-built scoring pieces
    programs/             .llsp3 and .py programs
    positions.yaml        named start positions
    matches/              match plans
    tests/                test files
    runs/                 saved runs, one folder each
    reports/              test reports, one folder each
    .trash/               deleted items until the trash is emptied
    library/              copies of starter models the robot imports

"New project" always makes a new folder inside the chosen parent folder.
"""

from __future__ import annotations

import contextlib
import json
import re
import shutil
import time
from dataclasses import dataclass
from pathlib import Path

from robotbench.paths import cache_root

PROJECT_FILE = "project.yaml"
ROBOT_FILE = "robot.tdl.yaml"
FOLDERS = (
    "attachments",
    "jigs",
    "pieces",
    "programs",
    "matches",
    "tests",
    "runs",
    "reports",
    "results",
)
TRASH = ".trash"
FORMAT = "0.1"

EMPTY_ROBOT = """tdl: 0.1
name: {name}

parts: {{}}
"""


def examples_dir() -> Path:
    """The repository's examples folder (the app runs from a source checkout for now)."""
    return Path(__file__).resolve().parents[3] / "examples"


# Starting robots offered by "New project": label, folder under examples, main file.
STARTERS = {
    "advanced-driving-base": (
        "Advanced Driving Base",
        "spike/advanced-driving-base",
        "robot.tdl.yaml",
    ),
    "compact-driving-base": ("Compact driving base", "spike", "driving-base-simple.tdl.yaml"),
    "empty": ("Empty", None, None),
    "bioglow": (
        "BIOGLOW 2026-27",
        "spike/advanced-driving-base",
        "robot.tdl.yaml",
    ),
}
# "season:<folder>" starts the Advanced Driving Base on a season field in
# examples/environments. BIOGLOW keeps its own key, because it also brings attachments,
# programs and start positions.
SEASON_PREFIX = "season:"


def season_starters() -> list[dict]:
    """One starter per season field in examples/environments, newest season first."""
    from robotbench.environment.edit import season_fields

    out = []
    for r in season_fields(examples_dir() / "environments"):
        key = "bioglow" if r["key"] == Path(BIOGLOW_FIELD).name else SEASON_PREFIX + r["key"]
        out.append({"key": key, "label": r["name"]})
    return out


# Starters that also set up an FLL season: the robot is the Advanced Driving Base, and the
# rest comes from these folders under examples.
BIOGLOW = "fll/bioglow"
BIOGLOW_FIELD = "environments/bioglow-2026"
BIOGLOW_DOCKS = {"mine": "m13", "farm": "m14", "city": "m15"}


class ProjectError(Exception):
    """A problem with a project folder, with a message the app shows as it is."""


@dataclass
class Project:
    root: Path
    name: str
    settings: dict

    @property
    def robot(self) -> Path:
        return self.root / ROBOT_FILE

    def path(self, rel: str) -> Path:
        """A file inside the project. Refuses paths that leave the project folder."""
        p = (self.root / rel).resolve()
        if p != self.root and self.root not in p.parents:
            raise ProjectError(f"'{rel}' is outside the project folder.")
        return p

    def model_files(self) -> list[str]:
        """The robot, then attachments and team-built pieces, as project-relative paths."""
        out = [ROBOT_FILE] if self.robot.exists() else []
        for folder in ("attachments", "pieces", "jigs"):
            d = self.root / folder
            if d.is_dir():
                out += [f"{folder}/{p.name}" for p in sorted(d.glob("*.tdl.yaml"))]
        return out

    def environment(self) -> Path | None:
        """The environment folder named in project.yaml, absolute or relative to the
        project, or None without one."""
        env = (self.settings or {}).get("environment")
        if not env:
            return None
        p = Path(str(env)).expanduser()
        return p if p.is_absolute() else self.root / p

    def docks(self) -> dict:
        """The model the team puts on each dock, from project.yaml's ``docks``, such as
        ``{mine: m13, farm: m14, city: m15}``. Docks it leaves out take the environment's
        default."""
        d = (self.settings or {}).get("docks")
        return {str(k): str(v) for k, v in d.items()} if isinstance(d, dict) else {}

    def save_settings(self) -> None:
        _write_yaml(self.root / PROJECT_FILE, self.settings)


def _yaml():
    from ruamel.yaml import YAML

    y = YAML(typ="safe")
    y.default_flow_style = False
    return y


def _write_yaml(path: Path, data: dict) -> None:
    import io

    buf = io.StringIO()
    _yaml().dump(data, buf)
    path.write_text(buf.getvalue(), encoding="utf-8")


def unique_folder(parent: Path, name: str) -> Path:
    """parent/name, or parent/"name 2", "name 3" and so on when that folder exists."""
    clean = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "", name).strip().rstrip(".")
    if not clean:
        raise ProjectError("Type a project name.")
    candidate = parent / clean
    n = 2
    while candidate.exists():
        candidate = parent / f"{clean} {n}"
        n += 1
    return candidate


def _copy_starter(key: str, root: Path, name: str) -> None:
    if key.startswith(SEASON_PREFIX):
        key = "advanced-driving-base"
    if key not in STARTERS:
        raise ProjectError(f"Unknown starting robot '{key}'.")
    _label, folder, main = STARTERS[key]
    if folder is None:
        (root / ROBOT_FILE).write_text(EMPTY_ROBOT.format(name=name), encoding="utf-8")
        return
    src_dir = examples_dir() / folder
    src = src_dir / main
    if not src.exists():
        raise ProjectError(f"The starting robot file {src} isn't on this computer.")
    text = src.read_text(encoding="utf-8")
    imports = _imports(text)
    if imports:
        lib = Path("library") / ("advanced-driving-base" if key == "bioglow" else key)
        (root / lib).mkdir(parents=True, exist_ok=True)
        for rel in imports.values():
            target = root / lib / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src_dir / rel, target)
        text = _rewrite_imports(text, imports, lib.as_posix())
    (root / ROBOT_FILE).write_text(text, encoding="utf-8")


def _imports(text: str) -> dict[str, str]:
    from ruamel.yaml import YAML

    from robotbench.tdl.parse import quote_refs

    try:
        raw = YAML(typ="safe").load(quote_refs(text))
    except Exception:
        return {}
    imp = (raw or {}).get("imports") if isinstance(raw, dict) else None
    return {str(k): str(v) for k, v in imp.items()} if isinstance(imp, dict) else {}


def _rewrite_imports(text: str, imports: dict[str, str], prefix: str) -> str:
    lines = text.splitlines(keepends=True)
    out, inside = [], False
    for line in lines:
        if re.match(r"^imports\s*:", line):
            inside = True
        elif inside and line.strip() and not line.startswith((" ", "\t", "#")):
            inside = False
        if inside:
            m = re.match(r"^(\s+)([\w-]+)(\s*:\s*)(\S+)(.*)$", line.rstrip("\r\n"))
            if m and m.group(2) in imports and m.group(4) == imports[m.group(2)]:
                end = line[len(line.rstrip("\r\n")) :]
                line = f"{m.group(1)}{m.group(2)}{m.group(3)}{prefix}/{m.group(4)}{m.group(5)}{end}"
        out.append(line)
    return "".join(out)


AREA_NAMES = {"red": "launch-left", "blue": "launch-right"}


def _seed_bioglow(root: Path, settings: dict) -> None:
    """Set a new project up for BIOGLOW: the field, every attachment, every handout
    program and one start position per run in handouts/missions.yaml."""
    src = examples_dir() / BIOGLOW
    field = examples_dir() / BIOGLOW_FIELD
    if not (field / "environment.yaml").exists():
        raise ProjectError(f"The BIOGLOW field isn't on this computer. It should be in {field}.")
    for p in sorted(src.glob("*.tdl.yaml")):
        shutil.copy2(p, root / "attachments" / p.name)
    # Team pieces: a file per environment slot, such as pieces/keystone-species.tdl.yaml,
    # carried by every run of the slot's mission.
    slot_files: dict[str, list[dict]] = {}
    env_data = _yaml().load((field / "environment.yaml").read_text(encoding="utf-8")) or {}
    for slot in env_data.get("team_pieces") or []:
        p = src / "pieces" / f"{slot['id']}.tdl.yaml"
        if slot.get("mission") and p.exists():
            (root / "pieces").mkdir(exist_ok=True)
            shutil.copy2(p, root / "pieces" / p.name)
            slot_files.setdefault(str(slot["mission"]), []).append(
                {"slot": str(slot["id"]), "file": f"pieces/{p.name}"}
            )
    for p in sorted((src / "handouts" / "programs").glob("*.llsp3")):
        shutil.copy2(p, root / "programs" / p.name)
    from robotbench.studio.tests_tab import seed_examples

    seed_examples(root, field.resolve())
    # The mission attachments and their routes aren't in the repository, so a copy of the app
    # without them starts with no positions.
    missions_file = src / "handouts" / "missions.yaml"
    missions = (
        _yaml().load(missions_file.read_text(encoding="utf-8")) if missions_file.exists() else {}
    )
    positions = []
    for key, m in (missions or {}).items():
        runs = m.get("runs") or []
        mounts = m.get("attachments") or {}
        for i, run in enumerate(runs, 1):
            s = run.get("start") or {}
            program = f"{key}_run{i}.llsp3" if len(runs) > 1 else f"{key}.llsp3"
            atts = []
            for f in run.get("uses") or []:
                item = {"file": f"attachments/{f}"}
                mount = (mounts.get(f) or {}).get("mount")
                # "mount: []" stays: the robot pushes that attachment and doesn't carry it.
                if mount is not None:
                    item["mount"] = list(mount)
                atts.append(item)
            pos = {
                "name": f"{m.get('code', key.upper())} {run.get('name', i)}",
                "area": AREA_NAMES.get(str(s.get("area")), str(s.get("area"))),
                "x": s.get("x", 0),
                "y": s.get("y", 0),
                "heading": s.get("heading", 0),
                "attachments": atts,
            }
            pieces = slot_files.get(str(m.get("code", key.upper())))
            if pieces:
                pos["pieces"] = [dict(p) for p in pieces]
            if (root / "programs" / program).exists():
                pos["program"] = program
            from robotbench.studio.missionrun import run_arm_start

            up = run_arm_start(run)
            if up is not None:
                pos["arm_start"] = up
            positions.append(pos)
    if not positions:
        # Without the mission routes, start the robot in the left launch area facing east.
        positions.append(
            {
                "name": "Left launch area",
                "area": "launch-left",
                "x": 190,
                "y": 142,
                "heading": 0,
                "attachments": [],
            }
        )
    write_positions(root, positions)
    settings["environment"] = str(field.resolve())
    settings["environment_version"] = "BIOGLOW 2026-27"
    # The dock layout of the handouts and the team videos. The environment's defaults are
    # the referee's starting choice, and with them the M14 and M15 runs drive to the wrong
    # dock.
    settings["docks"] = dict(BIOGLOW_DOCKS)
    from robotbench.studio.match import seed_starter

    seed_starter(root, missions, BIOGLOW_DOCKS)
    first = positions[0] if positions else {}
    settings["last"] = {
        "start_position": first.get("name"),
        "program": first.get("program"),
        "area": first.get("area"),
    }


def _seed_season(key: str, settings: dict) -> None:
    """Put a new project on a season field from examples/environments."""
    from ruamel.yaml import YAML

    field = examples_dir() / "environments" / key
    f = field / "environment.yaml"
    if "/" in key or "\\" in key or not f.exists():
        raise ProjectError(f"The season field {key} isn't on this computer.")
    data = YAML(typ="safe").load(f.read_text(encoding="utf-8")) or {}
    settings["environment"] = str(field.resolve())
    settings["environment_version"] = str(data.get("season") or key)


def read_positions(root: Path) -> list[dict]:
    """The named start positions in positions.yaml. x and y are mat millimeters of the
    point midway between the drive wheels, heading 0 points east and 90 north."""
    try:
        data = _yaml().load((Path(root) / "positions.yaml").read_text(encoding="utf-8")) or {}
    except (OSError, ValueError):
        return []
    rows = data.get("positions") if isinstance(data, dict) else None
    out = []
    for p in rows or []:
        if isinstance(p, dict) and p.get("name"):
            out.append(p)
    return out


def save_position(root: Path, row: dict, keep: bool = False) -> None:
    """Put ``row`` in positions.yaml in place of the position with its name, or at the end.
    With ``keep``, the row's keys are merged into the saved position, and a key set to None
    is taken out."""
    rows = read_positions(root)
    for i, p in enumerate(rows):
        if p["name"] == row["name"]:
            if keep:
                for k, v in row.items():
                    if v is None:
                        p.pop(k, None)
                    else:
                        p[k] = v
            else:
                rows[i] = {k: v for k, v in row.items() if v is not None}
            break
    else:
        rows.append({k: v for k, v in row.items() if v is not None})
    write_positions(root, rows)


def write_positions(root: Path, positions: list[dict]) -> None:
    """Write positions.yaml with each position's keys in the order given."""
    import io

    from ruamel.yaml import YAML

    y = YAML()
    y.default_flow_style = False
    y.width = 4096  # one line per value, such as a place
    buf = io.StringIO()
    y.dump({"positions": positions}, buf)
    (Path(root) / "positions.yaml").write_text(buf.getvalue(), encoding="utf-8")


def new_project(parent: str | Path, name: str, robot: str = "advanced-driving-base") -> Project:
    """Make a new project folder inside ``parent`` and return it."""
    parent = Path(parent).expanduser()
    if not parent.is_dir():
        raise ProjectError(f"The folder {parent} doesn't exist.")
    root = unique_folder(parent, name)
    root.mkdir()
    try:
        for f in FOLDERS:
            (root / f).mkdir()
        _copy_starter(robot, root, name)
        (root / "positions.yaml").write_text("positions: []\n", encoding="utf-8")
        settings = {
            "project": FORMAT,
            "name": name,
            "environment": None,
            "environment_version": None,
            "last": {"start_position": None, "program": None, "area": None},
        }
        if robot == "bioglow":
            _seed_bioglow(root, settings)
        elif robot.startswith(SEASON_PREFIX):
            _seed_season(robot.removeprefix(SEASON_PREFIX), settings)
        _write_yaml(root / PROJECT_FILE, settings)
    except Exception:
        shutil.rmtree(root, ignore_errors=True)
        raise
    remember(root)
    return Project(root.resolve(), name, settings)


def open_project(folder: str | Path) -> Project:
    root = Path(folder).expanduser()
    if not root.is_dir():
        raise ProjectError(f"The folder {root} doesn't exist.")
    pf = root / PROJECT_FILE
    if not pf.exists():
        raise ProjectError(
            "This folder isn't a project. Choose another folder, or click New project."
        )
    try:
        settings = _yaml().load(pf.read_text(encoding="utf-8")) or {}
    except Exception as e:
        raise ProjectError(f"project.yaml can't be read: {e}") from e
    if not isinstance(settings, dict):
        raise ProjectError("project.yaml must be a YAML mapping.")
    for f in FOLDERS:
        (root / f).mkdir(exist_ok=True)
    remember(root)
    name = str(settings.get("name") or root.name)
    return Project(root.resolve(), name, settings)


def is_project(folder: str | Path) -> bool:
    return (Path(folder) / PROJECT_FILE).exists()


# --- recent projects -------------------------------------------------------------------


def _recent_file() -> Path:
    return cache_root() / "studio-recent.json"


def recent(limit: int = 20) -> list[dict]:
    """Recent projects, newest first, with ``found`` False for folders that are gone."""
    try:
        items = json.loads(_recent_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        items = []
    out = []
    for it in items[:limit]:
        path = Path(it.get("path", ""))
        out.append({**it, "found": (path / PROJECT_FILE).exists()})
    return out


def remember(root: Path) -> None:
    root = root.resolve()
    try:
        items = json.loads(_recent_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        items = []
    items = [it for it in items if it.get("path") != str(root)]
    name = root.name
    with contextlib.suppress(Exception):
        name = str((_yaml().load((root / PROJECT_FILE).read_text(encoding="utf-8")) or {})["name"])
    items.insert(0, {"path": str(root), "name": name, "opened": time.time()})
    with contextlib.suppress(OSError):
        _recent_file().write_text(json.dumps(items[:50], indent=1), encoding="utf-8")


def _scratch(path: Path) -> bool:
    """A folder under the system temp folder or a Temp, tmp or scratchpad folder."""
    import tempfile

    parts = {p.lower() for p in path.parts}
    if parts & {"temp", "tmp", "scratchpad"}:
        return True
    try:
        tmp = Path(tempfile.gettempdir()).resolve()
        return tmp == path.resolve() or tmp in path.resolve().parents
    except OSError:
        return False


def prune_recent() -> list[str]:
    """Remove recent projects whose folder is gone or is a scratch folder, such as the
    projects that tests and build checks make in temp folders. Returns the removed paths."""
    try:
        items = json.loads(_recent_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    keep, gone = [], []
    for it in items:
        path = Path(str(it.get("path", "")))
        if not str(it.get("path", "")) or not (path / PROJECT_FILE).exists() or _scratch(path):
            gone.append(str(it.get("path", "")))
        else:
            keep.append(it)
    if gone:
        with contextlib.suppress(OSError):
            _recent_file().write_text(json.dumps(keep, indent=1), encoding="utf-8")
    return gone


def forget(path: str) -> None:
    try:
        items = json.loads(_recent_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return
    items = [it for it in items if it.get("path") != path]
    _recent_file().write_text(json.dumps(items, indent=1), encoding="utf-8")
