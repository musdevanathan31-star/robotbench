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
        ends_away: true               # the last match ended this launch outside home
        starts_outside: true          # the last match started it partly outside the launch area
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
    # From the last match: the robot didn't come back home, or started partly outside the
    # launch area.
    ends_away: bool = False
    starts_outside: bool = False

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
            ends_away=bool(d.get("ends_away", False)),
            starts_outside=bool(d.get("starts_outside", False)),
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
            for k in ("ends_away", "starts_outside"):
                if not row[k]:
                    row.pop(k)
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
# M01 goes last: its handout route ends partly in the right home, and a robot partly in a
# home section relaunches from that section, so a launch after it couldn't use the left side.
STARTER = (("m03", "push frame"), ("m09", "ramps"), ("m01", "push bar"))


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


# --- names a student reads -------------------------------------------------------------------


def program_label(file: str | None) -> str:
    """'m01.llsp3' -> 'Program M01', 'm11_run2.llsp3' -> 'Program M11 run 2'."""
    if not file:
        return "No program"
    stem = Path(str(file)).stem.replace("_", " ").replace("-", " ")
    stem = re.sub(r"(?<=[a-z])(?=\d)", " ", stem)
    stem = re.sub(r"\bm ?(\d+)\b", lambda m: "M" + m.group(1), stem)
    return f"Program {stem}"


def attachment_label(file: str) -> str:
    """'attachments/m01-drone-survey.tdl.yaml' -> 'M01 drone survey attachment'."""
    words = attachment_name(file).replace("_", " ").replace("-", " ")
    words = re.sub(r"\bm(\d+)\b", lambda m: "M" + m.group(1), words)
    words = words[:1].upper() + words[1:]
    return words if words.lower().endswith("attachment") else f"{words} attachment"


# --- the match result in plain words ---------------------------------------------------------
# The scoring engine reports each condition with a measured value in model and body ids
# ("m10-spider.habitat 0 mm and 0 degrees from its start position"). The result page shows
# one plain sentence per condition instead, made from the condition, the field state at the
# end of the match and the environment's model and area names.

_PREPOSITION = r"(around|inside|in|on|under|over|next to)\b"


def _strip_code(name: str) -> str:
    """'M10 spider habitat' -> 'spider habitat', 'M08 and M09 tree' -> 'tree'."""
    return re.sub(r"^(M\d+\s+(and\s+)?)+", "", name.strip())


def body_words(env, name: str) -> str:
    """A body as a student says it: 'm10-spider.habitat' -> 'spider habitat',
    'm12.support-tie' -> 'support tie', 'm02.seed-*' -> 'seed'."""
    if name.startswith("piece:"):
        return "team piece"
    model, _, part = name.partition(".")
    m = env.model(model) if env is not None else None
    mname = _strip_code(m.name).lower() if m is not None and m.name else ""
    if not part:
        return mname or model.replace("-", " ")
    words = re.sub(r"[-_*?\[\]]+", " ", part).strip()
    words = re.sub(r"\s*\d+$", "", words).strip() or words
    # A model with its own name, such as "M10 spider habitat", names its body better than
    # the body's id does. A mission's main model is named after the mission.
    mission = next((x for x in env.missions if x.id == m.mission), None) if mname else None
    if mname.endswith(words) and not (mission and mission.name.lower() == mname):
        return mname
    return re.sub(r"\blidar\b", "LiDAR", words)


def _other_words(env, other: str) -> str:
    return {
        "mat": "the mat",
        "equipment": "your robot or an attachment",
        "robot": "the robot",
        "anything": "anything",
    }.get(other, "the " + body_words(env, other))


def area_in_words(env, area: str) -> str:
    """'m12-post-space' (named 'Around the post') -> 'around the post',
    'm01-survey-area' (named 'Survey area') -> 'in the survey area'."""
    a = env.areas.get(area) if env is not None else None
    name = (getattr(a, "name", None) or area.split("-", 1)[-1].replace("-", " ")).strip()
    name = name[:1].lower() + name[1:]
    return name if re.match(_PREPOSITION, name) else "in the " + name


def _plural(word: str) -> str:
    if word.endswith("leaf"):
        return word[:-1] + "ves"
    return word if word.endswith("s") else word + "s"


def _num(text: str, pattern: str) -> float | None:
    m = re.search(pattern, text or "")
    return float(m.group(1)) if m else None


def explain(scorer, c, state, events, key: str, subst: str | None = None) -> str:
    """One plain sentence about how condition ``c`` ended in the field ``state``, such as
    'The spider habitat didn't move.' or 'The cane didn't move far enough.'"""
    from robotbench.environment import schema as sc

    env = scorer.env
    r = scorer.check(c, state, events, key, subst)
    meas = r.measured or ""

    def name_of(ref: str) -> str:
        return body_words(env, scorer._sub(ref, subst))

    if isinstance(c, sc.OpposingTeamCond):
        return "This needs the other team's robot, so the app can't score it."
    if not r.scored:
        return "The app can't score this one yet."
    missing = "isn't on the field" in meas
    if isinstance(c, sc.JointCond):
        thing = name_of(c.joint)
        if meas.startswith("No reading"):
            verb = "are" if thing.endswith("s") and not thing.endswith("ss") else "is"
            return f"The app can't tell where the {thing} {verb} yet."
        if r.passed:
            return f"The {thing} moved far enough."
        v = _num(meas, r" at (-?[\d.]+)")
        hi = c.between[1] if c.between else c.below
        if hi is not None and v is not None and v >= hi:
            return f"The {thing} moved too far."
        return f"The {thing} didn't move far enough."
    if isinstance(c, sc.OrientationCond):
        thing = name_of(c.orientation)
        if missing:
            return f"The {thing} isn't on this field."
        if c.facing == "down":
            return f"The {thing} flipped over." if r.passed else f"The {thing} didn't flip over."
        if c.facing == "up":
            return f"The {thing} is standing up." if r.passed else f"The {thing} isn't standing up."
        if r.passed:
            return f"The {thing} faces the right way."
        return f"The {thing} isn't turned the right way."
    if isinstance(c, sc.TouchingCond):
        thing = name_of(c.touching)
        if missing:
            return f"The {thing} isn't on this field."
        other = _other_words(env, scorer._sub(c.other, subst))
        touching_now = r.passed == c.value
        if not touching_now:
            return f"The {thing} isn't touching {other}."
        if c.value:
            return f"The {thing} is touching {other}."
        return f"The {thing} is still touching {other}."
    if isinstance(c, sc.InAreaCond):
        thing = name_of(c.in_area)
        if missing:
            return f"The app can't find the {thing} on this field."
        where = area_in_words(env, c.area)
        if c.how == "outside":
            if r.passed:
                noun = re.sub(_PREPOSITION + r"\s*", "", where, count=1)
                return f"The {thing} is all the way out of {noun}."
            return f"The {thing} is still {where}."
        if c.how == "completely":
            if r.passed:
                return f"The {thing} is all the way {where}."
            return f"The {thing} isn't all the way {where}."
        return f"The {thing} is {where}." if r.passed else f"The {thing} isn't {where}."
    if isinstance(c, sc.AtStartCond):
        thing = name_of(c.at_start)
        if missing:
            return f"The {thing} isn't on this field."
        if meas.startswith("No start position"):
            return f"The app can't tell where the {thing} started."
        if r.passed:
            return f"The {thing} didn't move."
        d = _num(meas, r" (\d+) mm and") or 0.0
        ang = _num(meas, r"and (\d+) degrees") or 0.0
        if d > c.within_mm:
            return f"The {thing} moved {max(1, round(d / 10))} cm from where it started."
        return f"The {thing} turned {round(ang)} degrees from where it started."
    if isinstance(c, sc.CountCond):
        pats = [c.count] if isinstance(c.count, str) else c.count
        noun = _plural(body_words(env, pats[0]))
        hits = int(_num(meas, r"^(\d+) of") or 0)
        total = int(_num(meas, r"of (\d+)") or 0)
        if total == 0:
            return f"No {noun} found."
        return f"{hits} of {total} {noun} count."
    if isinstance(c, sc.AnyTimeCond):
        when = _num(meas, r"happened at ([\d.]+)")
        if when is not None:
            return f"This happened at {when:.1f} s."
        if r.passed:
            return "This was true at the end."
        return "This didn't happen during the match."
    if isinstance(c, sc.AllCond):
        parts = [
            (scorer.check(x, state, events, f"{key}.{i}", subst).passed, x, i)
            for i, x in enumerate(c.all)
        ]
        pick = [p for p in parts if not p[0]] or parts
        return " ".join(explain(scorer, x, state, events, f"{key}.{i}", subst) for _, x, i in pick)
    if isinstance(c, sc.OneOfCond):
        for i, x in enumerate(c.one_of):
            if scorer.check(x, state, events, f"{key}.{i}", subst).passed:
                return explain(scorer, x, state, events, f"{key}.{i}", subst)
        return explain(scorer, c.one_of[0], state, events, f"{key}.0", subst)
    if isinstance(c, sc.ByDockCond):
        dock = scorer.dock_of(state, c.model)
        if dock is None:
            return f"The {body_words(env, c.model)} isn't on a dock."
        inner = c.by_dock.get(dock)
        if inner is None:
            return "The app has no rule for this dock."
        return explain(scorer, inner, state, events, f"{key}.{dock}", subst)
    if isinstance(c, sc.TeamPieceCond):
        body = f"piece:{c.team_piece}"
        if body not in state.bodies:
            return "You have no team piece for this."
        return explain(scorer, c.where, state, events, key + ".where", body)
    return ""


def explain_missions(env, setup, state, events, missions: list[dict]) -> None:
    """Add ``said``, one plain sentence, to every condition of a result's missions, and put
    the zero reason of a mission that touches equipment in plain words."""
    from robotbench.environment import scoring

    scorer = scoring.Scorer(env, setup)
    by = {m.id: m for m in env.missions}
    for res in missions:
        m = by.get(res["id"])
        if m is None:
            continue
        for i, (c, cr) in enumerate(zip(m.score, res.get("conditions") or [], strict=False)):
            try:
                cr["said"] = explain(scorer, c, state, events, f"{m.id}.score.{i}")
            except Exception:  # a sentence is a convenience; the points stand
                cr["said"] = ""
            if c.bonus_for and "to pass first" in (cr.get("measured") or ""):
                cr["said"] = (cr["said"] + " This only counts with the first part done.").strip()
        if "touches your equipment" in (res.get("zeroed") or ""):
            res["zeroed"] = (
                f"{m.id} scores 0, because your robot or an attachment is touching it "
                "at the end of the match."
            )


def event_words(text: str) -> str:
    """'Hit the wall at 0.0 s' -> 'Started touching the wall.'"""
    m = re.match(r"^Hit (.+) at 0\.0 s$", text or "")
    return f"Started touching {m.group(1)}." if m else text
