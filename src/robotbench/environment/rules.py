"""Match rules: the inspection, the launch check, home sections, the plan and the tokens.

Every check takes boxes on the mat, which ``boxes.assembly_boxes`` makes from an assembly or
the physics reports as BodyState boxes. Rule numbers in messages and comments are the
BIOGLOW rulebook's. The messages are the UX spec's (Field setup, Match planner, Running a
match).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from robotbench.environment import geometry as geo
from robotbench.environment.boxes import Electronics
from robotbench.environment.schema import Environment


@dataclass
class Check:
    name: str
    ok: bool
    text: str = "OK"
    points: int = 0
    checked_at: str = ""


def _shape(env: Environment, area: str) -> list[geo.Point]:
    a = env.areas[area]
    if a.points is None:
        raise ValueError(f"area {area} is fixed to a model and has no outline on the mat")
    return [tuple(p) for p in a.points]


def _worst(boxes: list[geo.Box], area: list[geo.Point]) -> tuple[float, str]:
    worst, name = 0.0, ""
    for b in boxes:
        d = geo.outside_by(b.footprint(), area)
        if d > worst:
            worst, name = d, b.name
    return worst, name


def _section_word(area: str) -> str:
    """'launch-left' -> 'left launch area', 'home-right' -> 'right home'."""
    kind, _, side = area.partition("-")
    if kind == "launch" and side:
        return f"{side} launch area"
    if kind == "home" and side:
        return f"{side} home"
    return area


# --- inspection ---------------------------------------------------------------------------


@dataclass
class Item:
    """One piece of equipment as the team sets it out for the referee."""

    name: str
    boxes: list[geo.Box]
    electronics: Electronics = field(default_factory=Electronics)


def _fits(env: Environment, items: list[Item], areas: list[str], limit: float):
    """(fits, problem text) for every box completely in one of the areas, under the limit."""
    shapes = {a: _shape(env, a) for a in areas}
    for it in items:
        for b in it.boxes:
            fp = b.footprint()
            if not any(geo.relation(fp, s) == "completely" for s in shapes.values()):
                d = min(geo.outside_by(fp, s) for s in shapes.values())
                where = "the launch area" if len(areas) == 1 else "the launch areas"
                return False, f"{it.name} outside {where} by {d:.0f} mm ({b.name})"
            if b.top() > limit + 1e-6:
                return False, (
                    f"{it.name} over {limit:.0f} mm by {b.top() - limit:.0f} mm ({b.name})"
                )
    return True, "OK"


def inspection(env: Environment, items: list[Item]) -> list[Check]:
    """The checks before the match (rule 11 and the equipment rules on page 14)."""
    r = env.rules.inspection
    launch = env.launch_areas()
    out = []
    if r.all_in_launch_areas and launch:
        ok, text = _fits(env, items, launch, r.height_limit_mm)
        out.append(
            Check(
                f"All equipment in the {len(launch)} launch areas, under "
                f"{r.height_limit_mm:.0f} mm",
                ok,
                text,
                checked_at="inspection",
            )
        )
    if r.one_launch_area_points and launch:
        one = next((a for a in launch if _fits(env, items, [a], r.height_limit_mm)[0]), None)
        out.append(
            Check(
                f"All equipment in one launch area, under {r.height_limit_mm:.0f} mm",
                True,
                f"Fits in one launch area, {r.one_launch_area_points} points"
                if one
                else "Needs both launch areas, 0 points",
                r.one_launch_area_points if one else 0,
                "inspection",
            )
        )
    total = Electronics(sensors=None)
    for it in items:
        total = total + it.electronics
    hubs = total.controllers
    out.append(
        Check(
            "One controller" if r.controllers == 1 else f"Up to {r.controllers} controllers",
            hubs <= r.controllers,
            "OK" if hubs <= r.controllers else f"{hubs} hubs. A match allows {r.controllers}",
            checked_at="inspection",
        )
    )
    if r.motors is not None:
        out.append(
            Check(
                f"Up to {r.motors} motors",
                total.motors <= r.motors,
                "OK"
                if total.motors <= r.motors
                else f"{total.motors} motors. A match allows {r.motors}",
                checked_at="inspection",
            )
        )
    if r.sensor_types is not None:
        bad = sorted(t for t in (total.sensors or {}) if t not in r.sensor_types)
        out.append(
            Check(
                "Allowed sensor types",
                not bad,
                "OK" if not bad else f"{', '.join(bad)} sensor isn't allowed",
                checked_at="inspection",
            )
        )
    return out


def inspection_points(checks: list[Check]) -> int:
    return sum(c.points for c in checks)


# --- launch -------------------------------------------------------------------------------


def launch_checks(
    env: Environment,
    area: str,
    robot: list[geo.Box],
    moved: list[geo.Box] | None = None,
    models: list[geo.Box] | None = None,
) -> list[Check]:
    """Rule 13: the robot and anything it will move completely in the launch area.

    ``moved`` are the loose pieces or equipment the robot will push or carry, and ``models``
    the mission model boxes, for the "Not touching mission models" check.
    """
    shape = _shape(env, area)
    out = []
    if env.rules.launch.robot_in_launch_area:
        d, name = _worst(robot, shape)
        out.append(
            Check(
                "Robot and attachments completely in the launch area (rule 13)",
                d <= 0,
                "OK" if d <= 0 else f"Outside the launch area by {max(d, 1):.0f} mm ({name})",
                checked_at="launch",
            )
        )
    if env.rules.launch.moved_objects_in_launch_area and moved:
        d, name = _worst(moved, shape)
        out.append(
            Check(
                "Anything the robot will move completely in the launch area (rule 13)",
                d <= 0,
                "OK"
                if d <= 0
                else f"{name or 'Loose piece'} outside the launch area by {max(d, 1):.0f} mm",
                checked_at="launch",
            )
        )
    if models is not None:
        hit = _touching(robot, models)
        out.append(
            Check(
                "Not touching mission models",
                hit is None,
                "OK" if hit is None else f"Touching {hit}",
                checked_at="launch",
            )
        )
    return out


def _touching(a: list[geo.Box], b: list[geo.Box]) -> str | None:
    for x in a:
        for y in b:
            if x.bottom() > y.top() or y.bottom() > x.top():
                continue
            if geo.relation(x.footprint(), y.footprint()) != "outside":
                return y.name
    return None


# --- home sections ------------------------------------------------------------------------


@dataclass
class HomeStatus:
    """Where the robot and everything it touches are, against the home sections."""

    completely_in: str | None  # the section holding all of them, if one does
    partly_in: list[str]  # sections that hold some of them
    completely_outside: bool


def home_status(env: Environment, boxes: list[geo.Box]) -> HomeStatus:
    homes = env.rules.home.sections or env.homes()
    shapes = {h: _shape(env, h) for h in homes}
    rel = {h: [geo.relation(b.footprint(), s) for b in boxes] for h, s in shapes.items()}
    full = next((h for h, rs in rel.items() if rs and all(r == "completely" for r in rs)), None)
    partly = [h for h, rs in rel.items() if any(r != "outside" for r in rs)]
    return HomeStatus(full, partly, not partly)


def launch_ended(env: Environment, boxes: list[geo.Box], left_home: bool) -> str | None:
    """The home section a launch ends in: the robot and all it touches completely in it,
    after it has left home (rule 15). None while the launch goes on."""
    if not left_home:
        return None
    return home_status(env, boxes).completely_in


# --- interruptions and precision tokens ---------------------------------------------------


@dataclass
class Interruption:
    time_s: float
    token_lost: bool
    return_to: list[str]  # home sections the robot may go back to
    text: str


def interrupt(
    env: Environment, boxes: list[geo.Box], time_s: float = 0.0, last_launch_stop: bool = False
) -> Interruption:
    """What happens when the technicians touch the robot (rule 15).

    ``boxes`` are the robot and every object it touches at that moment.
    """
    st = home_status(env, boxes)
    homes = env.rules.home.sections or env.homes()
    if st.completely_in is not None:
        return Interruption(
            time_s,
            False,
            [st.completely_in],
            f"Robot picked up in {_section_word(st.completely_in)}",
        )
    if last_launch_stop and env.rules.home.stop_in_place_free:
        return Interruption(
            time_s, False, [], "Robot stopped in place with no more launches. No token lost"
        )
    lost = env.rules.home.interruption_costs_token
    if st.completely_outside:
        return Interruption(
            time_s,
            lost,
            list(homes),
            f"Interrupted completely outside home at {time_s:.1f} s. Back to either home section",
        )
    sec = st.partly_in[0]
    return Interruption(
        time_s,
        lost,
        [sec],
        f"Interrupted partly outside home at {time_s:.1f} s. Back to {_section_word(sec)}",
    )


@dataclass
class Tokens:
    """The precision tokens left during a match."""

    env: Environment
    left: int = -1
    log: list[str] = field(default_factory=list)

    def __post_init__(self):
        pt = self.env.rules.precision_tokens
        if self.left < 0:
            self.left = pt.start if pt else 0

    def lose(self, why: str) -> None:
        if self.left > 0:
            self.left -= 1
        self.log.append(why)

    def apply(self, i: Interruption) -> None:
        if i.token_lost:
            self.lose(i.text)

    @property
    def points(self) -> int:
        pt = self.env.rules.precision_tokens
        return pt.points_for(self.left) if pt else 0

    def line(self) -> str:
        return f"Precision tokens {self.left} left, {self.points} points"


# --- the match plan -----------------------------------------------------------------------


@dataclass
class Launch:
    area: str  # launch area
    attachments: list[str] = field(default_factory=list)
    comes_back_to: str = "stop"  # a home section, or "stop" to stop in place
    change_s: float = 8.0  # time at the table before this launch
    seconds: float | None = None  # measured launch time, None if not run yet


@dataclass
class Plan:
    launches: list[Launch]
    equipment_home: dict[str, str] = field(default_factory=dict)  # item -> home section


def plan_problems(env: Environment, plan: Plan) -> list[str]:
    """The match planner's checks against the home rules (rule 14) and the clock."""
    out = []
    where = dict(plan.equipment_home)
    robot_at: str | None = None
    n = len(plan.launches)
    for i, ln in enumerate(plan.launches, start=1):
        a = env.areas.get(ln.area)
        if a is None or a.kind != "launch":
            out.append(f"Launch {i} starts in {ln.area}, which isn't a launch area.")
            continue
        home = a.home
        if robot_at is not None and home != robot_at:
            prev = (
                "stops in place"
                if robot_at == "stop"
                else f"comes back to {_section_word(robot_at)}"
            )
            out.append(
                f"Launch {i} starts in the {_section_word(ln.area)}, and launch {i - 1} {prev}."
            )
        if env.rules.home.no_handing_between_sections:
            for att in ln.attachments:
                h = where.get(att)
                if h is not None and h != home:
                    out.append(
                        f"Launch {i} starts in the {_section_word(ln.area)}, and the "
                        f"{att} is in {_section_word(h)}."
                    )
        if ln.comes_back_to == "stop":
            if i != n:
                out.append(f"Launch {i} stops in place, which only the last launch can do.")
        elif ln.comes_back_to not in (env.rules.home.sections or env.homes()):
            out.append(f"Launch {i} comes back to {ln.comes_back_to}, which isn't a home section.")
        for att in ln.attachments:
            where[att] = ln.comes_back_to if ln.comes_back_to != "stop" else "field"
        robot_at = ln.comes_back_to
    total = plan_seconds(plan)
    if total > env.rules.match_seconds:
        out.append(
            f"The plan is {total:.0f} s, {total - env.rules.match_seconds:.0f} s over "
            "the match length."
        )
    return out


def plan_seconds(plan: Plan) -> float:
    """The change times plus each measured launch time. The first change is setup time."""
    t = 0.0
    for i, ln in enumerate(plan.launches):
        if i > 0:
            t += ln.change_s
        t += ln.seconds or 0.0
    return t


# --- rules with the time each applies -----------------------------------------------------


def rule_list(env: Environment) -> list[tuple[str, str, str]]:
    """(rule, checked at, value) for the Rules tab and ``environment check``."""
    r = env.rules
    out = [("Match length (s)", "match", f"{r.match_seconds:g}")]
    i = r.inspection
    if i.all_in_launch_areas:
        out.append(
            (
                "All equipment fits in the launch areas, under the height limit",
                "inspection",
                f"Required, {i.height_limit_mm:g} mm",
            )
        )
    if i.one_launch_area_points:
        out.append(
            (
                "All equipment fits in one launch area, under the height limit",
                "inspection",
                f"{i.one_launch_area_points} points",
            )
        )
    sens = ", ".join(i.sensor_types) if i.sensor_types else "any"
    out.append(
        (
            "Controllers, motors and allowed sensor types",
            "inspection",
            f"{i.controllers} controller, {i.motors if i.motors is not None else 'any'} "
            f"motors, {sens} sensors",
        )
    )
    if r.launch.robot_in_launch_area:
        out.append(
            (
                "Robot and anything it will move fit completely in the launch area",
                "launch",
                "Required",
            )
        )
    if r.home.no_handing_between_sections:
        out.append(("Nothing handed between the home sections", "match", "Required"))
    if r.home.interruption_costs_token:
        out.append(("Interrupting the robot outside home", "match", "Lose one token"))
    if r.home.stop_in_place_free:
        out.append(("Stopping the robot in place with no more launches", "match", "No token lost"))
    if r.precision_tokens:
        pts = ", ".join(f"{k} left is {v}" for k, v in sorted(r.precision_tokens.points.items()))
        out.append(("Precision tokens", "end", f"{r.precision_tokens.start} at the start; {pts}"))
    marked = [m.id for m in env.missions if m.no_equipment]
    if marked:
        out.append(("No Equipment Constraint", "end", ", ".join(marked)))
    for note in r.notes:
        out.append((note, "not checked", ""))
    return out
