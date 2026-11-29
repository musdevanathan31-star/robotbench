"""Draw a route: word-block programs from drawn points (``spike.blocks.route``), and the
flat drive preview of a made program (``studio.routes``).

The solver tests use a robot with 88 mm wheels on ports A+E. A gyro turn's written yaw comes
from ``route.TURN_TABLE``, so a 90 degree turn writes the yaw whose measured turn is closest
to 90, about 88.
"""

from __future__ import annotations

import math

import pytest

from robotbench.spike.blocks import route as rt
from robotbench.spike.blocks import text

from .conftest import needs_attachments

HEAD = [
    "when program starts",
    "  set movement motors to A+E",
    "  set 1 motor rotation to 27.6 cm moved",
]


ORIGIN = rt.Pose(0.0, 0.0, 0.0)


def _lines(points, offset=(0.0, 0.0), start=ORIGIN):
    return rt.route_text(start, points, rt.Drive(offset=offset)).splitlines()


def _turn_lines(deg: int, left: bool) -> list[str]:
    return [
        "  set yaw angle to 0",
        f"  start moving {-100 if left else 100}",
        f"  wait until <(abs of (yaw angle)) > {deg}>",
        "  stop moving",
        "  wait 0.3 seconds",
    ]


def test_a_straight_leg_is_one_move_in_handout_style():
    assert _lines([rt.RoutePoint(300.0, 0.0)]) == HEAD + [
        "  set movement speed to 40 %",
        "  move forward for 30 cm",
    ]


def test_distances_round_to_half_a_centimeter():
    out = _lines([rt.RoutePoint(437.0, 0.0)])
    assert out[-1] == "  move forward for 43.5 cm"
    out = _lines([rt.RoutePoint(438.0, 0.0)])
    assert out[-1] == "  move forward for 44 cm"


def test_left_turn_starts_moving_minus_100_and_right_turn_plus_100():
    deg, got = rt.turn_written(90.0)
    assert got == pytest.approx(90.0, abs=1.0)
    assert 87 <= deg <= 89
    left = _lines([rt.RoutePoint(0.0, 300.0)])
    assert left[3:] == ["  set movement speed to 10 %"] + _turn_lines(deg, True) + [
        "  set movement speed to 40 %",
        "  move forward for 30 cm",
    ]
    right = _lines([rt.RoutePoint(0.0, -300.0)])
    assert right[3:9] == ["  set movement speed to 10 %"] + _turn_lines(deg, False)


def test_turn_angles_are_whole_degrees_and_small_turns_are_left_out():
    for want in (12.0, 45.0, 133.0, 170.0):
        deg, got = rt.turn_written(want)
        assert isinstance(deg, int)
        assert got == pytest.approx(want, abs=1.0)
    # A point 1 degree off straight ahead gets no turn.
    out = _lines([rt.RoutePoint(500.0, 500.0 * math.tan(math.radians(1.0)))])
    assert not any("yaw" in line for line in out)


def test_backward_leg_drives_back_without_turning_around():
    out = _lines([rt.RoutePoint(300.0, 0.0), rt.RoutePoint(100.0, 0.0, back=True)])
    assert out[3:] == [
        "  set movement speed to 40 %",
        "  move forward for 30 cm",
        "  move back for 20 cm",
    ]
    # Backing to a point to the left turns the back of the robot toward it: a right turn.
    plan = rt.solve(rt.Pose(0.0, 0.0, 0.0), [rt.RoutePoint(0.0, 300.0, back=True)], rt.Drive())
    kinds = [(s.kind, s.left, s.back) for s in plan.legs[0].steps]
    assert kinds == [("turn", False, False), ("move", False, True)]
    assert plan.legs[0].end.heading == pytest.approx(-90.0, abs=1.0)


def test_arm_steps_set_the_speed_once_and_turn_both_ways():
    arm = rt.Arm("D", 90, 30)
    out = _lines(
        [
            rt.RoutePoint(200.0, 0.0, arm=arm),
            rt.RoutePoint(400.0, 0.0, arm=rt.Arm("D", -45, 30)),
            rt.RoutePoint(600.0, 0.0, arm=rt.Arm("C", 120.4, 55)),
        ]
    )
    assert out[3:] == [
        "  set movement speed to 40 %",
        "  move forward for 20 cm",
        "  D set speed to 30 %",
        "  D run clockwise for 90 degrees",
        "  move forward for 20 cm",
        "  D run counterclockwise for 45 degrees",
        "  move forward for 20 cm",
        "  C set speed to 55 %",
        "  C run clockwise for 120 degrees",
    ]


def test_the_plan_tracks_rounding_so_errors_dont_add_up():
    # Five legs of 33.3 cm each way round a square: the last leg corrects the others.
    pts = [
        rt.RoutePoint(333.0, 0.0),
        rt.RoutePoint(333.0, 333.0),
        rt.RoutePoint(0.0, 333.0),
        rt.RoutePoint(0.0, 0.0),
    ]
    plan = rt.solve(rt.Pose(0.0, 0.0, 0.0), pts, rt.Drive())
    assert plan.legs[-1].miss_mm < 8.0


# --- a reference point away from the wheel center -------------------------------------------


def test_a_point_ahead_on_the_center_line_stops_the_wheels_short():
    # The front of the robot 100 mm ahead of the wheels reaches (400, 0) after 30 cm.
    assert (
        _lines([rt.RoutePoint(400.0, 0.0)], offset=(100.0, 0.0))[-1] == "  move forward for 30 cm"
    )
    # Straight up: turn left 90 and drive 20 cm, so the wheels end 10 cm short of the point.
    plan = rt.solve(
        rt.Pose(0.0, 0.0, 0.0), [rt.RoutePoint(0.0, 300.0)], rt.Drive(offset=(100.0, 0.0))
    )
    leg = plan.legs[0]
    assert [s.kind for s in leg.steps] == ["turn", "move"]
    assert leg.steps[1].cm == 20.0
    assert leg.end.y == pytest.approx(200.0, abs=6)
    assert leg.miss_mm < 6.0


def test_a_point_to_one_side_faces_off_the_target_by_asin_of_its_offset():
    # A spot 50 mm left of the wheels. To carry it to (400, 0) the robot faces right of the
    # target by asin(50 / 400) = 7.2 degrees and drives sqrt(400^2 - 50^2) = 396.9 mm.
    plan = rt.solve(
        rt.Pose(0.0, 0.0, 0.0), [rt.RoutePoint(400.0, 0.0)], rt.Drive(offset=(0.0, 50.0))
    )
    leg = plan.legs[0]
    assert leg.steps[0].kind == "turn" and not leg.steps[0].left
    assert leg.turned_at.heading == pytest.approx(-math.degrees(math.asin(50 / 400)), abs=1.0)
    assert leg.steps[1].cm == 39.5
    assert leg.miss_mm < 8.0


def test_a_point_behind_the_wheels_drives_farther():
    out = _lines([rt.RoutePoint(400.0, 0.0)], offset=(-80.0, 0.0))
    assert out[-1] == "  move forward for 48 cm"
    # Backing up, the point behind leads: the wheels stop 8 cm short of it.
    out = _lines([rt.RoutePoint(-400.0, 0.0, back=True)], offset=(-80.0, 0.0))
    assert out[-1] == "  move back for 32 cm"


def test_offset_points_reach_every_point_of_a_route():
    pts = [
        rt.RoutePoint(500.0, 200.0),
        rt.RoutePoint(700.0, -100.0),
        rt.RoutePoint(300.0, 0.0, back=True),
    ]
    for offset in ((120.0, 0.0), (60.0, 40.0), (-70.0, -30.0)):
        plan = rt.solve(rt.Pose(0.0, 0.0, 0.0), pts, rt.Drive(offset=offset))
        for leg in plan.legs:
            assert leg.miss_mm < 10.0, (offset, leg)


def test_turning_the_ghost_robot_adds_a_turn_and_keeps_the_point_on_target():
    p = rt.RoutePoint(400.0, 0.0, facing=90.0)
    plan = rt.solve(rt.Pose(0.0, 0.0, 0.0), [p], rt.Drive(offset=(100.0, 0.0)))
    leg = plan.legs[0]
    assert [s.kind for s in leg.steps] == ["turn", "move", "turn"]
    assert leg.steps[-1].left
    assert leg.end.heading == pytest.approx(90.0, abs=1.0)
    # The wheels end 100 mm below the point, so the front swings up onto it.
    assert (leg.end.x, leg.end.y) == pytest.approx((400.0, -100.0), abs=8.0)
    assert leg.miss_mm < 8.0


def test_a_point_too_close_to_the_side_says_so():
    plan = rt.solve(
        rt.Pose(0.0, 0.0, 0.0), [rt.RoutePoint(0.0, 40.0)], rt.Drive(offset=(0.0, -100.0))
    )
    assert "too close to the side" in plan.legs[0].note
    assert plan.legs[0].steps == []


def test_a_point_inside_the_reach_backs_up_and_says_so():
    plan = rt.solve(
        rt.Pose(0.0, 0.0, 0.0), [rt.RoutePoint(80.0, 0.0)], rt.Drive(offset=(150.0, 0.0))
    )
    leg = plan.legs[0]
    assert leg.steps[-1].back and leg.steps[-1].cm == 7.0
    assert "back up 7 cm" in leg.note


# --- the text goes into the editor and the SPIKE file --------------------------------------


def test_generated_text_parses_and_round_trips_through_llsp3(tmp_path):
    from robotbench.spike.blocks.model import read_llsp3, write_llsp3

    pts = [
        rt.RoutePoint(400.0, 100.0, arm=rt.Arm("D", 90, 30)),
        rt.RoutePoint(700.0, 300.0, facing=0.0),
        rt.RoutePoint(300.0, 200.0, back=True, arm=rt.Arm("D", -90, 30)),
    ]
    src = rt.route_text(rt.Pose(0.0, 0.0, 0.0), pts, rt.Drive(offset=(80.0, 20.0)))
    prog = text.parse(src, "Route")
    assert text.render(prog) == src
    out = write_llsp3(prog, tmp_path / "route.llsp3")
    assert text.render(read_llsp3(out)) == src


# --- the flat drive preview of a made program, BIOGLOW robot from home ------------------------

M01 = "M01 push bar"


@pytest.fixture(scope="module")
def bioglow(ldraw, tmp_path_factory):
    """The robot the drive preview tests use (M01 push bar start), at the M01 start."""
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live, preview
    from robotbench.studio import project as projects

    root = tmp_path_factory.mktemp("bioglow-route")
    proj = projects.new_project(root, "BIOGLOW", "bioglow")
    pos = next(p for p in projects.read_positions(proj.root) if p["name"] == M01)
    cat = default_catalog()
    rob = live.load_robot(proj.robot, cat, None, live.attachment_key(pos["attachments"]), proj.root)
    ref = field.reference(rob.asm, rob.mech)
    return {
        "robot": rob,
        "geo": preview.geometry(rob, cat),
        "start": field.start_from_mat(190.0, 140.0, 0.0, ref),
    }


def _preview_misses(bioglow, msg):
    from robotbench.studio import routes

    rob, geo, start = bioglow["robot"], bioglow["geo"], bioglow["start"]
    plan = routes.plan_for(rob, geo, start, msg)
    out = routes.check(rob, geo, start, plan, routes.points_from(msg["points"]))
    return plan, out


ROUTE = [{"x": 600, "y": 300}, {"x": 900, "y": 250}, {"x": 650, "y": 420, "back": True}]


@needs_attachments
@pytest.mark.library
def test_a_3_leg_route_from_home_ends_within_20_mm(bioglow):
    plan, out = _preview_misses(bioglow, {"steer": "middle", "points": ROUTE})
    assert plan.drive.left_port + plan.drive.right_port == "AE"
    assert out["misses"][-1] < 20.0, out["misses"]
    assert all(m < 20.0 for m in out["misses"]), out["misses"]


@needs_attachments
@pytest.mark.library
def test_the_front_of_the_robot_reaches_each_point_within_20_mm(bioglow):
    plan, out = _preview_misses(bioglow, {"steer": "front", "points": ROUTE})
    assert plan.drive.offset[0] > 50.0
    assert all(m < 20.0 for m in out["misses"]), out["misses"]


@needs_attachments
@pytest.mark.library
def test_a_spot_to_the_side_and_a_turned_ghost_reach_each_point_within_20_mm(bioglow):
    pts = [dict(ROUTE[0], facing=90.0), ROUTE[1], ROUTE[2]]
    for spot in ([120.0, 60.0], [-60.0, -40.0]):
        plan, out = _preview_misses(bioglow, {"steer": "spot", "spot": spot, "points": pts})
        assert plan.drive.offset == tuple(spot)
        assert all(m < 20.0 for m in out["misses"]), (spot, out["misses"])
