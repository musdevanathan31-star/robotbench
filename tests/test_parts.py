import numpy as np
import pytest

from technik.parts import connectors as cn
from technik.parts.snap import Cylinder, Section, _grid


def test_grid_offsets():
    pts = _grid("C 3 1 20 0")
    np.testing.assert_allclose([p[0] for p in pts], [-20, 0, 20])
    pts = _grid("2 C 2 10 40")
    assert sorted((p[0], p[2]) for p in pts) == [(0, -20), (0, 20), (10, -20), (10, 20)]


def _cyl(gender, secs):
    m = np.eye(4)
    return Cylinder(gender, tuple(Section(*s) for s in secs), m)


def test_pin_splits_at_collar():
    pin = _cyl("M", [("L_", 6.25, 2), ("R", 6, 16), ("R", 8, 4), ("R", 6, 16), ("_L", 6.25, 2)])
    assert cn.male_segments(pin) == [("pin", 0.0, 20.0), ("pin", 20.0, 40.0)]


def test_axle_pin_collar_rounds_to_a_stud():
    ap = _cyl("M", [("L_", 6.25, 2), ("R", 6, 16), ("R", 8, 2), ("A", 6, 20)])
    assert cn.male_segments(ap) == [("pin", 0.0, 20.0), ("axle", 20.0, 40.0)]


def test_axle_with_stop_keeps_full_length():
    a = _cyl("M", [("A", 6, 78), ("R", 8, 2)])
    assert cn.male_segments(a) == [("axle", 0.0, 80.0)]


def test_female_kinds():
    assert cn.female_kind(_cyl("F", [("R", 8, 2), ("R", 6, 16), ("R", 8, 2)])) == cn.PIN_HOLE
    assert cn.female_kind(_cyl("F", [("A", 6, 20)])) == cn.AXLE_HOLE
    assert cn.female_kind(_cyl("F", [("R", 4, 40)])) is None


def test_chain_order_follows_a_bent_arm():
    pts = np.array([[0, 0, 0], [0, 0, 20], [0, 0, 40], [16, 0, 52], [32, 0, 64]], float)
    assert cn.order_points(pts[[3, 0, 4, 1, 2]]) == [1, 3, 4, 0, 2]


@pytest.fixture(scope="module")
def cat(ldraw):
    from technik.parts.catalog import Catalog

    c = Catalog(ldraw)
    if c.shadow is None:
        pytest.skip("LDCad shadow library not in the cache; run `technik ldraw fetch`")
    return c


@pytest.mark.library
def test_beam_holes_from_end_a(cat):
    p = cat.get("beam-15")
    assert p.connector_names() and len(p.connectors) == 15
    for i in range(1, 16):
        c = p.connector(f"hole[{i}]")
        np.testing.assert_allclose(c.center, [0, 0, -160 + 20 * i], atol=1e-6)
        assert c.kind == cn.PIN_HOLE and abs(c.axis[1]) == pytest.approx(1)


@pytest.mark.library
@pytest.mark.parametrize(
    "name,expected",
    [
        ("pin", {"a": "pin", "b": "pin"}),
        ("pin-3-friction", {"a": "pin", "b": "pin", "c": "pin"}),
        ("axle-pin-friction", {"pin": "pin", "axle": "axle"}),
        ("axle-6", {"axle": "axle"}),
        ("bush", {"hole[1]": "axle_hole"}),
    ],
)
def test_male_and_small_part_names(cat, name, expected):
    p = cat.get(name)
    assert {c.name: c.kind for c in p.connectors} == expected


@pytest.mark.library
def test_axle_stations(cat):
    a = cat.get("axle-4").connector("axle")
    assert a.studs == pytest.approx(4)
    np.testing.assert_allclose(a.point(0), [-40, 0, 0])
    np.testing.assert_allclose(a.point(4), [40, 0, 0])


@pytest.mark.library
def test_motor_split_into_housing_and_output(cat):
    p = cat.get("spike-large-motor")
    assert [b.name for b in p.bodies] == ["main", "output"]
    out = p.connector("output")
    assert out.body == "output" and out.kind == cn.AXLE_HOLE
    np.testing.assert_allclose(out.center, [0, -40, 0], atol=1e-6)
    housing = [c for c in p.connectors if c.body == "main"]
    assert len(housing) == 32 and all(c.kind == cn.PIN_HOLE for c in housing)


@pytest.mark.library
def test_gear_teeth(cat):
    g = cat.get("gear-24")
    assert g.gear.teeth == 24 and g.gear.radius == pytest.approx(30)
    assert "center" in g.connector("hole[3]").aliases


@pytest.mark.library
def test_every_catalog_part_builds_with_unique_names(cat):
    no_connectors = {
        "brick-curved-3x2",
        "slope-1x2",
        "tile-2x2-round",
        "tile-1x1-round",
        "chicken",
        "pulley-tire",
    }
    for name in cat.names():
        p = cat.get(name)
        names = [c.name for c in p.connectors]
        assert len(names) == len(set(names)), name
        if name not in no_connectors:
            assert p.connectors, name


def test_stud_and_ball_connectors_come_from_ldcad_data(ldraw):
    from technik.parts.catalog import Catalog

    cat = Catalog(ldraw)
    if cat.shadow is None:
        pytest.skip("LDCad shadow library missing")
    plate = cat.get("plate-2x8-holes")
    studs = {c.name: c for c in plate.connectors if c.kind == "stud"}
    anti = {c.name: c for c in plate.connectors if c.kind == "antistud"}
    assert len(studs) == len(anti) == 16
    for name, c in anti.items():
        s = studs[name.replace("anti", "")]
        assert np.allclose(c.center[[0, 2]], s.center[[0, 2]])  # right under its stud
        assert np.allclose(c.axis, [0, -1, 0])  # pointing up into the plate
    tile = cat.get("tile-1x1-round")
    assert [c.kind for c in tile.connectors] == ["antistud"]
    towball = cat.get("pin-towball")
    ball = towball.connector("ball")
    assert np.allclose(ball.center, [-10, 0, 0]) and np.allclose(ball.axis, [-1, 0, 0])
    link = cat.get("link-6")
    assert sorted(c.name for c in link.connectors) == ["socket[1]", "socket[2]"]
    brick = cat.get("brick-2x4-axle-holes")
    assert sum(c.kind == "axle_hole" for c in brick.connectors) == 3
