"""Match plans: the launches of one match, saved as ``matches/<name>.yaml`` in a project.

A plan lists launches. Each launch names a start position from positions.yaml, which gives
the launch area (and so the home section), the attachments and the program. The plan adds
where the robot comes back to, how the program starts, the change time at the table before
the launch, and the launch's program time from the last match run (or an estimate from the
mission page's route). The rules engine in ``robotbench.environment.rules`` checks the plan.

The file:

    match: 0.1
    name: Three launches, left side
    launches:
      - position: M01 push bar
        comes_back_to: home-left      # a home section, or stop
        starts: right-away            # right-away, center, buttons, force
        buttons: [right, center]      # with starts: buttons
        change_s: 8
        seconds: 12.3                 # program time, or null for not run yet
        measured: true                # false when seconds is an estimate
    equipment_home: {attachments/m01-drone-survey.tdl.yaml: home-left}
    docks: {mine: m13, farm: m14, city: m15}
    variant: tree-not-taped
    referee: standard                 # standard or random
    random_changes: {preset: perfect-conditions, levels: {}}
    one_launch_area: false            # the team's inspection claim for the 20 points
"""

from __future__ import annotations

import io
import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path

from robotbench.environment import rules

FORMAT = "0.1"
FOLDER = "matches"
SUFFIX = ".yaml"
DEFAULT_CHANGE_S = 8.0
STARTS = ("right-away", "center", "buttons", "force")
STARTS_TEXT = {
    "right-away": "Right away",
    "center": "Center button",
    "buttons": "Button presses",
    "force": "Force sensor press",
}


@dataclass
class LaunchRow:
    position: str
    comes_back_to: str = ""  # a home section or "stop"; "" means the launch's own home
    starts: str = "right-away"
    buttons: list[str] = field(default_factory=list)
    change_s: float = DEFAULT_CHANGE_S
    seconds: float | None = None
    measured: bool = False

    @staticmethod
    def from_dict(d: dict) -> LaunchRow:
        starts = str(d.get("starts") or "right-away")
        secs = d.get("seconds")
        return LaunchRow(
            position=str(d.get("position") or ""),
            comes_back_to=str(d.get("comes_back_to") or ""),
            starts=starts if starts in STARTS else "right-away",
            buttons=[
                str(b) for b in d.get("buttons") or [] if str(b) in ("left", "center", "right")
            ],
            change_s=max(0.0, float(d.get("change_s", DEFAULT_CHANGE_S) or 0.0)),
            seconds=None if secs in (None, "") else max(0.0, float(secs)),
            measured=bool(d.get("measured", False)),
        )


@dataclass
class MatchPlan:
    name: str
    launches: list[LaunchRow] = field(default_factory=list)
    equipment_home: dict[str, str] = field(default_factory=dict)
    docks: dict[str, str] = field(default_factory=dict)
    variant: str | None = None
    referee: str = "standard"
    random_changes: dict = field(default_factory=dict)
    one_launch_area: bool = False

    @staticmethod
    def from_dict(d: dict, name: str = "") -> MatchPlan:
        rc = d.get("random_changes") or {}
        return MatchPlan(
            name=str(d.get("name") or name or "Match"),
            launches=[
                LaunchRow.from_dict(x) for x in d.get("launches") or [] if isinstance(x, dict)
            ],
            equipment_home={str(k): str(v) for k, v in (d.get("equipment_home") or {}).items()},
            docks={str(k): str(v) for k, v in (d.get("docks") or {}).items()},
            variant=d.get("variant") or None,
            referee="random" if d.get("referee") == "random" else "standard",
            random_changes={
                "preset": str(rc.get("preset") or "perfect-conditions"),
                "levels": {str(k): str(v) for k, v in (rc.get("levels") or {}).items()},
            },
            one_launch_area=bool(d.get("one_launch_area", False)),
        )

    def to_dict(self) -> dict:
        out = {"match": FORMAT, "name": self.name}
        out["launches"] = []
        for ln in self.launches:
            row = asdict(ln)
            if ln.starts != "buttons":
                row.pop("buttons")
            out["launches"].append(row)
        out["equipment_home"] = dict(self.equipment_home)
        out["docks"] = dict(self.docks)
        out["variant"] = self.variant
        out["referee"] = self.referee
        out["random_changes"] = self.random_changes or {
            "preset": "perfect-conditions",
            "levels": {},
        }
        out["one_launch_area"] = self.one_launch_area
        return out


# --- files ---------------------------------------------------------------------------------


def slug(name: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")
    return s or "match"


def plan_path(root: Path, file: str) -> Path:
    p = Path(root) / FOLDER / Path(str(file)).name
    if p.suffix != SUFFIX:
        p = p.with_name(p.name + SUFFIX)
    return p


def free_file(root: Path, name: str) -> str:
    base = slug(name)
    f = f"{base}{SUFFIX}"
    n = 2
    while (Path(root) / FOLDER / f).exists():
        f = f"{base}-{n}{SUFFIX}"
        n += 1
    return f


def _yaml():
    from ruamel.yaml import YAML

    y = YAML()
    y.default_flow_style = False
    return y


def read_plan(root: Path, file: str) -> MatchPlan:
    p = plan_path(root, file)
    data = _yaml().load(p.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{p.name} isn't a match plan.")
    return MatchPlan.from_dict(data, p.stem)


def write_plan(root: Path, file: str, plan: MatchPlan) -> Path:
    p = plan_path(root, file)
    p.parent.mkdir(parents=True, exist_ok=True)
    buf = io.StringIO()
    _yaml().dump(plan.to_dict(), buf)
    p.write_text(buf.getvalue(), encoding="utf-8")
    return p


def list_plans(root: Path) -> list[dict]:
    d = Path(root) / FOLDER
    out = []
    if d.is_dir():
        for p in sorted(d.glob(f"*{SUFFIX}")):
            try:
                name = read_plan(root, p.name).name
            except Exception:  # a broken file still shows, so it can be fixed or deleted
                name = p.stem
            out.append({"file": p.name, "name": name})
    return out


# --- what a launch is, from its start position ---------------------------------------------


def home_of(env, area: str | None) -> str | None:
    """The home section a launch area belongs to."""
    a = env.areas.get(area or "") if env is not None else None
    if a is not None and a.kind == "launch":
        return a.home
    return None


def attachment_files(pos: dict | None) -> list[str]:
    out = []
    for a in (pos or {}).get("attachments") or []:
        f = a if isinstance(a, str) else a.get("file")
        if f:
            out.append(str(f))
    return out


def attachment_name(file: str) -> str:
    """'attachments/m04-lucky-leaves.tdl.yaml' -> 'm04-lucky-leaves'."""
    return Path(file).name.removesuffix(".tdl.yaml")


def comes_back(env, row: LaunchRow, pos: dict | None, last: bool) -> str:
    """Where the launch comes back to: the plan's choice, or by default the launch's own
    home section, and "stop" for the last launch."""
    if row.comes_back_to:
        return row.comes_back_to
    if last:
        return "stop"
    return home_of(env, (pos or {}).get("area")) or "stop"


def equipment_homes(env, plan: MatchPlan, positions: list[dict]) -> dict[str, str]:
    """Each attachment's home section at the start of the match: the plan's choice, or the
    home section of the first launch that uses it."""
    by = {p["name"]: p for p in positions}
    out = {}
    for row in plan.launches:
        pos = by.get(row.position)
        home = home_of(env, (pos or {}).get("area"))
        for f in attachment_files(pos):
            if f not in out and home:
                out[f] = home
    for f, h in plan.equipment_home.items():
        if f in out:
            out[f] = h
    return out


def rules_plan(env, plan: MatchPlan, positions: list[dict]) -> rules.Plan:
    """The plan in the rules engine's terms."""
    by = {p["name"]: p for p in positions}
    n = len(plan.launches)
    launches = []
    for i, row in enumerate(plan.launches):
        pos = by.get(row.position)
        launches.append(
            rules.Launch(
                area=str((pos or {}).get("area") or "?"),
                attachments=[attachment_name(f) for f in attachment_files(pos)],
                comes_back_to=comes_back(env, row, pos, i == n - 1),
                change_s=row.change_s,
                seconds=row.seconds,
            )
        )
    homes = {attachment_name(f): h for f, h in equipment_homes(env, plan, positions).items()}
    return rules.Plan(launches, homes)


def problems(env, plan: MatchPlan, positions: list[dict], root: Path | None = None) -> list[dict]:
    """The plan's problems: the rules engine's home and clock checks, and start positions or
    programs that are missing. Each is {launch, text}, launch 0 for the whole plan."""
    out = []
    by = {p["name"]: p for p in positions}
    for i, row in enumerate(plan.launches, 1):
        pos = by.get(row.position)
        if pos is None:
            out.append({"launch": i, "text": f"Launch {i} has no start position. Pick one."})
            continue
        prog = pos.get("program")
        if not prog:
            out.append({"launch": i, "text": f"Launch {i}'s start position has no program."})
        elif root is not None and not (Path(root) / "programs" / str(prog)).exists():
            out.append({"launch": i, "text": f"Launch {i}'s program {prog} isn't in programs."})
    if not plan.launches:
        out.append({"launch": 0, "text": "The plan has no launches. Click Add launch."})
    if env is None:
        return out
    known = {p["name"] for p in positions}
    rp = rules_plan(env, plan, positions)
    keep = [ln.position in known for ln in plan.launches]
    # The rules engine numbers launches itself, so a missing position is checked above.
    for text in rules.plan_problems(env, rp):
        m = re.match(r"Launch (\d+)", text)
        k = int(m.group(1)) if m else 0
        if k and not keep[k - 1]:
            continue
        out.append({"launch": k, "text": text})
    return out


def timeline(env, plan: MatchPlan) -> dict:
    """The blocks of the 150 s bar: a change block before every launch but the first, and
    a launch block for each launch. Launches not run yet take no time."""
    length = env.rules.match_seconds if env is not None else 150.0
    blocks = []
    t = 0.0
    for i, row in enumerate(plan.launches, 1):
        if i > 1 and row.change_s > 0:
            blocks.append({"kind": "change", "launch": i, "start": t, "seconds": row.change_s})
            t += row.change_s
        s = row.seconds or 0.0
        blocks.append(
            {
                "kind": "launch",
                "launch": i,
                "start": t,
                "seconds": s,
                "known": row.seconds is not None,
                "measured": row.measured,
            }
        )
        t += s
    total = rules.plan_seconds(_secs_only(plan))
    return {"length": length, "total": total, "over": max(0.0, total - length), "blocks": blocks}


def _secs_only(plan: MatchPlan) -> rules.Plan:
    return rules.Plan([rules.Launch("", [], "stop", r.change_s, r.seconds) for r in plan.launches])


# --- the starter plan ----------------------------------------------------------------------


def route_seconds(route: list[dict]) -> float:
    """A rough program time for a mission page's route: wheel degrees at each move's speed
    on 56 mm wheels, 147 wheel degrees per 90 degrees of turn, and 0.3 s to start and stop
    each move."""
    t = 0.0
    for mv in route or []:
        speed = mv.get("speed")
        if "drive" in mv:
            deg = abs(float(mv["drive"])) * 360 / (math.pi * 5.6)
            t += deg / float(speed or 300) + 0.3
        elif "turn" in mv:
            deg = abs(float(mv["turn"])) * 147 / 90
            t += deg / float(speed or 150) + 0.3
        elif "arm" in mv:
            t += abs(float(mv["arm"])) / float(speed or 200) + 0.3
        elif "wait" in mv:
            t += float(mv["wait"]) / 1000
    return round(t, 1)


# The starter plan: launches from the left launch area whose attachments mount without the
# lift arm's pins pushed in (docs/build/fieldruns.md), so each one places on the robot.
STARTER_NAME = "Three launches, left side"
STARTER = (("m01", "push bar"), ("m03", "push frame"), ("m09", "ramps"))


def starter_plan(missions: dict, positions: list[dict], docks: dict | None = None) -> MatchPlan:
    """The BIOGLOW starter plan from handouts/missions.yaml and the project's positions."""
    names = {p["name"] for p in positions}
    plan = MatchPlan(STARTER_NAME, docks=dict(docks or {}))
    for key, run_name in STARTER:
        m = (missions or {}).get(key) or {}
        run = next((r for r in m.get("runs") or [] if r.get("name") == run_name), None)
        pos = f"{m.get('code', key.upper())} {run_name}"
        if run is None or pos not in names:
            continue
        plan.launches.append(
            LaunchRow(pos, seconds=route_seconds(run.get("route") or []), measured=False)
        )
    for i, row in enumerate(plan.launches):
        row.comes_back_to = "stop" if i == len(plan.launches) - 1 else "home-left"
    return plan


def seed_starter(root: Path, missions: dict, docks: dict | None = None) -> str | None:
    """Write the starter plan into a project's matches folder. Returns the file name, or
    None when the project's positions don't have the starter's launches."""
    from robotbench.studio.project import read_positions

    plan = starter_plan(missions, read_positions(root), docks)
    if not plan.launches:
        return None
    f = f"{slug(STARTER_NAME)}{SUFFIX}"
    if (Path(root) / FOLDER / f).exists():
        return f
    write_plan(root, f, plan)
    return f
