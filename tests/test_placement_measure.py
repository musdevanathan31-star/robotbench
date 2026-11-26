"""Placing the robot in a launch area: the distances from the bottom wall and the red or blue
line in whole centimeters, the facing words, the out-of-launch warning, the typed numbers and
saved start positions (``studio.placement``, ``studio.program_tab``)."""

from __future__ import annotations

import numpy as np
import pytest

from .test_startpose import _robot, _square

# A 180 x 180 mm robot whose model origin is its middle, and a 60 mm bar on its right side.
BOX = [(_square(0, 0, 90), 0.0, 100.0, "robot")]
WALLS = (-181.0, 0.0, 2181.0, 1143.0, 64.0)


def _launch(name="launch-left"):
    from robotbench.studio import placement

    if name == "launch-left":
        poly = np.array([[0, 0], [483, 0], [341.5, 341.5], [0, 483]], float)
        return placement.Launch(name, poly, 0.0, 1, "red line")
    poly = np.array([[2000, 0], [2000, 483], [1658.5, 341.5], [1517, 0]], float)
    return placement.Launch(name, poly, 2000.0, -1, "blue line")


def _measure(x, y, heading=0.0, robot=BOX, name="launch-left"):
    from robotbench.studio import placement
    from robotbench.studio.field import Reference
    from robotbench.studio.live import Start

    return placement.measure(_robot(robot), WALLS, _launch(name), Start(x, y, heading), Reference())


def test_the_numbers_are_the_handout_words():
    m = _measure(190, 140).message()
    assert m["text"] == "5 cm from the bottom wall, 10 cm from the red line"
    assert (m["wall_cm"], m["line_cm"], m["turn"]) == (5, 10, 0)
    assert m["facing"] == "Facing along the wall"
    assert m["outside"] is None
    # The rulers go from the robot's nearest edge straight to the wall and to the line.
    wall, line = m["rulers"]
    assert wall["to"][1] == 0 and wall["from"][1] == pytest.approx(50) and wall["cm"] == 5
    assert line["to"][0] == 0 and line["from"][0] == pytest.approx(100) and line["cm"] == 10


@pytest.mark.parametrize(
    ("heading", "words"),
    [
        (15, "Turned 15° left"),
        (-15, "Turned 15° right"),
        (90, "Facing away from the wall"),
        (270, "Facing the wall"),
        (180, "Facing the red line"),
        (100, "Facing away from the wall, turned 10° left"),
    ],
)
def test_facing_words_in_the_left_area(heading, words):
    assert _measure(400, 300, heading).message()["facing"] == words


def test_facing_words_in_the_right_area_face_west_along_the_wall():
    assert _measure(1700, 300, 180, name="launch-right").message()["facing"] == (
        "Facing along the wall"
    )
    assert _measure(1700, 300, 90, name="launch-right").message()["facing"] == (
        "Facing away from the wall"
    )
    m = _measure(1850, 140, 180, name="launch-right").message()
    assert m["text"] == "5 cm from the bottom wall, 6 cm from the blue line"


def test_past_the_red_line_says_how_far_and_what_to_do():
    m = _measure(40, 140).message()
    assert m["text"] == "5 cm from the bottom wall, 5 cm past the red line"
    assert m["outside"] == (
        "The back of the robot is 5 cm past the red line. Move it back into the launch area."
    )


def test_past_the_curved_line_names_the_attachment():
    bar = (
        np.array([[90, -40], [260, -40], [260, -10], [90, -10]], float),
        10.0,
        40.0,
        "attachment",
    )
    from robotbench.studio import placement
    from robotbench.studio.field import Reference
    from robotbench.studio.live import Start

    m = placement.measure(
        _robot([*BOX, bar]),
        WALLS,
        _launch(),
        Start(300, 140, 0),
        Reference(),
        {"attachment": "The push bar"},
    )
    assert m.outside.startswith("The push bar is ")
    assert m.outside.endswith(
        "cm past the curved line of the launch area. Move it back toward the corner."
    )


def test_typed_numbers_move_the_robot_to_them():
    from robotbench.studio import placement

    m = _measure(190, 140)
    to = placement.moved_to(m, _launch(), {"x": 190, "y": 140, "heading": 0}, wall_cm=6)
    assert (to["x"], to["y"]) == (190, 150)
    to = placement.moved_to(m, _launch(), {"x": 190, "y": 140, "heading": 0}, line_cm=12)
    assert (to["x"], to["y"]) == (210, 140)
    # In the right area the line is east of the robot, so more cm moves it west.
    m = _measure(1850, 140, 180, name="launch-right")
    to = placement.moved_to(
        m, _launch("launch-right"), {"x": 1850, "y": 140, "heading": 180}, line_cm=10
    )
    assert to["x"] == pytest.approx(1810)


def test_turning_keeps_both_distances():
    from robotbench.studio import placement
    from robotbench.studio.field import Reference, start_from_mat
    from robotbench.studio.live import Start

    x, y, h = placement.turned_to(
        _robot(BOX), WALLS, _launch(), Start(190, 140, 0), Reference(), 15
    )
    assert h == 15
    m = placement.measure(
        _robot(BOX), WALLS, _launch(), start_from_mat(x, y, h, Reference()), Reference()
    )
    assert m.wall_mm == pytest.approx(50, abs=0.01)
    assert m.line_mm == pytest.approx(100, abs=0.01)
    assert m.message()["facing"] == "Turned 15° left"


def test_push_back_to_the_line_touches_it_from_inside():
    from robotbench.studio import placement
    from robotbench.studio.field import Reference
    from robotbench.studio.live import Start

    s = placement.push_to_line(_robot(BOX), _launch(), Start(300, 140, 0), Reference(), WALLS)
    assert s.x == pytest.approx(90 + placement.CLEAR_MM, abs=0.01) and s.y == 140


def test_push_to_the_bottom_wall_picks_that_wall():
    from robotbench.studio import placement
    from robotbench.studio.field import Reference
    from robotbench.studio.live import Start
    from robotbench.studio.placement import Field

    fld = Field(WALLS)
    s, wall = placement.push_to_wall(_robot(BOX), fld, Start(-100, 600, 3), Reference(), "south")
    assert wall == "south" and s.heading == 0 and s.y == pytest.approx(90.5, abs=0.01)


def test_launch_areas_from_the_bioglow_field():
    from robotbench.studio import field, placement

    from .test_startpose import BIOGLOW

    areas = placement.launch_areas(field.read_field(BIOGLOW))
    assert areas["launch-left"].line_x == 0 and areas["launch-left"].side == 1
    assert areas["launch-right"].line_x == 2000 and areas["launch-right"].side == -1
    assert areas["launch-left"].line == "red line"
    assert placement.nearest_launch(areas, 1800) == "launch-right"


def test_save_position_replaces_by_name_and_merges(tmp_path):
    from robotbench.studio import project as projects

    (tmp_path / "positions.yaml").write_text("positions: []\n", encoding="utf-8")
    projects.save_position(tmp_path, {"name": "A", "area": "launch-left", "x": 1, "y": 2})
    projects.save_position(tmp_path, {"name": "B", "x": 5, "warning": None})
    projects.save_position(tmp_path, {"name": "A", "place": "here", "x": None}, keep=True)
    rows = projects.read_positions(tmp_path)
    assert [r["name"] for r in rows] == ["A", "B"]
    assert rows[0]["place"] == "here" and "x" not in rows[0] and rows[0]["y"] == 2
    assert "warning" not in rows[1]


def test_ports_have_plain_names():
    from robotbench.studio.live import device_label

    assert device_label("right/motor", "large motor", "right") == "right wheel motor"
    assert device_label("front/left_sensor", "color sensor") == "front left color sensor"
    assert device_label("rear/motor", "medium motor") == "back motor"


def test_touching_from_the_start_has_no_time():
    from robotbench.studio.live import event_line

    assert event_line({"kind": "contact", "model": "wall-south", "time_s": 0.0}, {}) == (
        "Started touching the wall"
    )
    assert event_line({"kind": "contact", "model": "m01", "time_s": 1.1}, {"m01": "M01"}) == (
        "Hit M01 at 1.1 s"
    )
