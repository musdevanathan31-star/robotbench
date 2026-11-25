"""Match rules on the BIOGLOW areas: inspection, launch, home sections, tokens and plans."""

from __future__ import annotations

from collections import Counter
from pathlib import Path

import pytest

from technik.environment import rules
from technik.environment.boxes import Electronics
from technik.environment.geometry import Box
from technik.environment.load import load

FOLDER = Path(__file__).parents[1] / "examples" / "environments" / "bioglow-2026"


@pytest.fixture(scope="module")
def env():
    return load(FOLDER).env


def robot(x=150, y=150, heading=45, height=120, name="robot"):
    """A 180 x 140 mm driving base standing on the mat."""
    return [Box.flat(x, y, 180, 140, height, heading, name=name)]


SPIKE = Electronics(1, 3, Counter({"color": 2, "distance": 1}))


def test_inspection_fits_one_launch_area(env):
    items = [rules.Item("Robot", robot(), SPIKE),
             rules.Item("Pusher", [Box.flat(80, 330, 60, 60, 50, name="pusher frame")])]
    checks = {c.name: c for c in rules.inspection(env, items)}
    assert all(c.ok for c in checks.values())
    one = checks["All equipment in one launch area, under 305 mm"]
    assert one.text == "Fits in one launch area, 20 points"
    assert rules.inspection_points(list(checks.values())) == 20


def test_inspection_two_launch_areas_and_height(env):
    items = [rules.Item("Robot", robot(), SPIKE),
             rules.Item("Arm", [Box.flat(1850, 150, 80, 80, 100, name="arm beam")])]
    checks = {c.name: c for c in rules.inspection(env, items)}
    assert checks["All equipment in the 2 launch areas, under 305 mm"].ok
    assert checks["All equipment in one launch area, under 305 mm"].text == (
        "Needs both launch areas, 0 points")
    tall = [rules.Item("Lift arm", robot(height=317, name="arm beam"), SPIKE)]
    c = rules.inspection(env, tall)[0]
    assert not c.ok and c.text == "Lift arm over 305 mm by 12 mm (arm beam)"


def test_inspection_electronics(env):
    two_hubs = Electronics(2, 5, Counter({"color": 1, "light": 1}))
    checks = {c.name: c for c in rules.inspection(env, [rules.Item("Robot", robot(),
                                                                    two_hubs)])}
    assert checks["One controller"].text == "2 hubs. A match allows 1"
    assert checks["Up to 4 motors"].text == "5 motors. A match allows 4"
    assert checks["Allowed sensor types"].text == "light sensor isn't allowed"


def test_launch_check_reports_the_part_and_distance(env):
    # The launch area is a quarter circle of 455 mm. The wheel box's far corner at (460, 40)
    # is 461.7 mm from the corner of the mat, so 7 mm outside it.
    body = robot(200, 150, 0)
    wheel = Box.flat(440, 30, 40, 20, 56, name="left drive wheel")
    checks = rules.launch_checks(env, "launch-left", body + [wheel])
    assert not checks[0].ok
    assert checks[0].text == "Outside the launch area by 7 mm (left drive wheel)"
    ok = rules.launch_checks(env, "launch-left", body)
    assert ok[0].ok and ok[0].text == "OK"


def test_launch_check_moved_objects_and_models(env):
    piece = [Box.flat(470, 20, 10, 10, 10, name="Loose piece")]
    model = [Box.flat(230, 150, 60, 60, 60, name="M03 rock")]
    checks = rules.launch_checks(env, "launch-left", robot(120, 120, 0), piece, model)
    assert [c.ok for c in checks] == [True, False, False]
    assert checks[1].text.startswith("Loose piece outside the launch area by")
    assert checks[2].text == "Touching M03 rock"


def test_home_status_and_interruptions(env):
    inside = robot(150, 150, 45)
    st = rules.home_status(env, inside)
    assert st.completely_in == "home-left"
    assert rules.launch_ended(env, inside, left_home=True) == "home-left"
    assert rules.launch_ended(env, inside, left_home=False) is None

    partly = robot(420, 150, 0)
    i = rules.interrupt(env, partly, 30.0)
    assert i.token_lost and i.return_to == ["home-left"]
    assert i.text == "Interrupted partly outside home at 30.0 s. Back to left home"

    out = robot(1000, 600, 0)
    i = rules.interrupt(env, out, 60.0)
    assert i.token_lost and i.return_to == ["home-left", "home-right"]

    last = rules.interrupt(env, out, 149.0, last_launch_stop=True)
    assert not last.token_lost

    tokens = rules.Tokens(env)
    for x in (rules.interrupt(env, partly), rules.interrupt(env, out), last):
        tokens.apply(x)
    assert tokens.left == 4 and tokens.points == 35
    assert tokens.line() == "Precision tokens 4 left, 35 points"


def test_object_touching_the_robot_counts_for_home(env):
    # The robot is home but drags a piece that's partly outside.
    piece = [Box.flat(470, 20, 30, 30, 20, name="seed")]
    assert rules.home_status(env, robot(150, 150, 45) + piece).completely_in is None
    assert rules.interrupt(env, robot(150, 150, 45) + piece).token_lost


def test_plan_problems(env):
    plan = rules.Plan(
        launches=[
            rules.Launch("launch-left", ["M03 pusher"], "home-right", seconds=40),
            rules.Launch("launch-left", ["M04 fork"], "home-left", seconds=50),
            rules.Launch("launch-left", [], "stop", seconds=60),
        ],
        equipment_home={"M03 pusher": "home-left", "M04 fork": "home-right"},
    )
    problems = rules.plan_problems(env, plan)
    assert problems == [
        "Launch 2 starts in the left launch area, and launch 1 comes back to right home.",
        "Launch 2 starts in the left launch area, and the M04 fork is in right home.",
        "The plan is 166 s, 16 s over the match length.",
    ]


def test_plan_stop_in_place_only_last(env):
    plan = rules.Plan([rules.Launch("launch-left", [], "stop"),
                       rules.Launch("launch-left", [], "home-left")])
    assert "Launch 1 stops in place, which only the last launch can do." in (
        rules.plan_problems(env, plan))


def test_rule_list_has_times(env):
    rows = rules.rule_list(env)
    times = {name: at for name, at, _ in rows}
    assert times["All equipment fits in one launch area, under the height limit"] == (
        "inspection")
    assert times["Robot and anything it will move fit completely in the launch area"] == (
        "launch")
    assert times["Interrupting the robot outside home"] == "match"
    assert times["Precision tokens"] == "end"
    assert times["No Equipment Constraint"] == "end"


@pytest.mark.library
def test_boxes_from_the_advanced_driving_base(ldraw):
    from technik.environment import boxes
    from technik.tdl import assemble

    path = Path(__file__).parents[1] / "examples" / "spike" / "advanced-driving-base" / (
        "robot.tdl.yaml")
    if not path.exists():
        pytest.skip("no Advanced Driving Base file")
    asm = assemble.load(path)
    bx = boxes.assembly_boxes(asm, 200, 200, 45)
    assert bx and min(b.bottom() for b in bx) == pytest.approx(0, abs=0.01)
    whole = boxes.overall(bx)
    assert 60 < whole.top() < 305
    e = boxes.electronics(asm)
    assert e.controllers == 1 and e.motors >= 2
