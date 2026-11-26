"""Area tests on oriented boxes, and the environment.yaml schema."""

from __future__ import annotations

import pytest

from robotbench.environment import geometry as geo
from robotbench.environment.load import EnvironmentError_, parse
from robotbench.environment.schema import AllCond, Environment, JointCond, UnknownCond

SQUARE = [(0, 0), (100, 0), (100, 100), (0, 100)]
# An L shape: the notch at the top right reaches into a box that sits in the corner.
ELL = [(0, 0), (100, 0), (100, 50), (50, 50), (50, 100), (0, 100)]


def test_completely_partly_outside():
    inside = geo.Box.flat(50, 50, 20, 20, 10)
    assert geo.relation(inside.footprint(), SQUARE) == "completely"
    edge = geo.Box.flat(100, 50, 20, 20, 10)
    assert geo.relation(edge.footprint(), SQUARE) == "partly"
    far = geo.Box.flat(200, 50, 20, 20, 10)
    assert geo.relation(far.footprint(), SQUARE) == "outside"


def test_lines_count_as_in():
    # A box whose side lies on the outline is completely in (rule 23).
    flush = geo.Box.flat(90, 50, 20, 20, 10)
    assert geo.relation(flush.footprint(), SQUARE) == "completely"
    # A box touching the outline from outside is partly in.
    touching = geo.Box.flat(110, 50, 20, 20, 10)
    assert geo.relation(touching.footprint(), SQUARE) == "partly"


def test_rotated_box_corner_pokes_out():
    # A 60 mm square turned 45 degrees at (65, 50) reaches x = 65 + 42.4 = 107.4.
    b = geo.Box.flat(65, 50, 60, 60, 10, heading=45)
    assert geo.relation(b.footprint(), SQUARE) == "partly"
    assert geo.outside_by(b.footprint(), SQUARE) == pytest.approx(7.43, abs=0.05)
    # The same box unturned fits.
    assert geo.relation(geo.Box.flat(65, 50, 60, 60, 10).footprint(), SQUARE) == "completely"


def test_concave_area_notch():
    # All four corners of this box are inside the L, but the notch corner (50, 50) is inside
    # the box, so part of the box is outside.
    b = geo.Box.flat(45, 45, 30, 30, 10, heading=45)
    corners = b.footprint()
    assert all(geo.contains(ELL, p) for p in corners)
    assert geo.relation(b.footprint(), ELL) == "partly"


def test_area_inside_box_is_partly():
    big = geo.Box.flat(50, 50, 400, 400, 10)
    assert geo.relation(big.footprint(), SQUARE) == "partly"


def test_tilted_box_footprint_and_height():
    import numpy as np

    # A 100 mm tall box tipped 90 degrees about x lies flat: 100 mm deep, 10 mm tall.
    r = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)
    b = geo.Box((50, 50, 5), (10, 5, 50), r)
    xs = [p[0] for p in b.footprint()]
    ys = [p[1] for p in b.footprint()]
    assert max(xs) - min(xs) == pytest.approx(20)
    assert max(ys) - min(ys) == pytest.approx(100)
    assert b.top() == pytest.approx(10)


def test_box_moved_by_pose():
    b = geo.Box((100, 0, 0), (1, 1, 1)).moved(1000, 500, 90)
    assert b.center[0] == pytest.approx(1000)
    assert b.center[1] == pytest.approx(600)


def test_arc_polygon_is_simple():
    p = geo.arc_polygon(0, 0, 450, 0, 90, 12)
    assert geo.is_simple(p)
    assert geo.polygon_area(p) == pytest.approx(3.14159 * 450**2 / 4, rel=0.01)


MINI = {
    "environment": "0.1",
    "season": "Test",
    "table": {"inside_mm": [2362, 1143]},
    "mat": {"size_mm": [2000, 1134]},
    "areas": {"home-left": [[0, 0], [400, 0], [400, 400], [0, 400]]},
}


def test_schema_short_areas_and_offsets():
    env = Environment.model_validate(MINI)
    assert env.areas["home-left"].kind == "home"
    assert env.mat_offset() == (181.0, 0.0)


def test_schema_newer_format_message():
    with pytest.raises(EnvironmentError_, match="format 0.3, and this app reads up to 0.1"):
        parse({**MINI, "environment": "0.3"})


def test_schema_conditions_by_key():
    env = Environment.model_validate(
        {
            **MINI,
            "missions": [
                {
                    "id": "M1",
                    "name": "One",
                    "score": [
                        {
                            "all": [
                                {"joint": "m1.arm", "above": 30},
                                {"touching": "m1.a", "other": "mat"},
                            ],
                            "points": 10,
                        },
                        {"glow": "m1.a", "points": 5},
                    ],
                }
            ],
        }
    )
    c = env.missions[0].score
    assert isinstance(c[0], AllCond) and isinstance(c[0].all[0], JointCond)
    assert isinstance(c[1], UnknownCond)


def test_schema_area_needs_shape():
    with pytest.raises(Exception, match="either points or a box"):
        Environment.model_validate({**MINI, "areas": {"x": {"kind": "scoring"}}})
