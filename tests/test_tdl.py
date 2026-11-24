import numpy as np
import pytest

from technik.tdl.parse import parse_text, quote_refs

pytestmark = pytest.mark.library


def test_quote_refs_inside_flow_collections():
    text = "- {insert: a, into: [b.hole[3], c.hole[3]]}  # d.hole[1]\n"
    assert quote_refs(text) == '- {insert: a, into: ["b.hole[3]", "c.hole[3]"]}  # d.hole[1]\n'


def test_parse_errors_have_lines():
    _, diags = parse_text("tdl: 0.1\nparts:\n  a: {part: beam-3\n")
    assert diags[0].code == "E101" and diags[0].line is not None
    _, diags = parse_text("tdl: 0.1\nparts: {a: beam-3}\nconnect:\n  - {foo: a}\n")
    assert [d.code for d in diags] == ["E107"] and diags[0].line == 4


@pytest.fixture(scope="module")
def cat(ldraw):
    from technik.parts.catalog import Catalog

    c = Catalog(ldraw)
    if c.shadow is None:
        pytest.skip("LDCad shadow library missing")
    return c


def asm(cat, text):
    from technik.tdl.assemble import build

    doc, diags = parse_text(text)
    return build(doc, cat, diags)


BASE = """tdl: 0.1
parts:
  b1: {part: beam-15}
  b2: {part: beam-15}
  ax: {part: axle-5}
  g8: {part: gear-8}
  g24: {part: gear-24}
  ax2: {part: axle-5}
"""


def codes(a):
    return [d.code for d in a.diagnostics]


def test_axle_through_two_beams(cat):
    a = asm(
        cat,
        BASE
        + """connect:
  - {insert: ax, into: [b1.hole[3], b2.hole[3]], at: [1, 4]}
  - {insert: ax2, into: [b1.hole[5], b2.hole[5]], at: [1, 4]}
  - {mount: g8, on: ax, at: 2}
  - {mount: g24, on: ax2, at: 2}
""",
    )
    assert codes(a) == []
    inst = a.instances
    np.testing.assert_allclose(inst["b2"].matrix[:3, 3], [0, -60, 0], atol=1e-6)
    np.testing.assert_allclose(inst["g8"].matrix[:3, 3], [0, -20, -100], atol=1e-6)
    d = np.linalg.norm(inst["g24"].matrix[:3, 3] - inst["g8"].matrix[:3, 3])
    assert d == pytest.approx(40)


def test_join_puts_second_beam_on_positive_side(cat):
    a = asm(
        cat,
        """tdl: 0.1
parts: {b1: beam-5, b2: beam-5}
connect:
  - join: [b1.hole[1], b2.hole[1]]
  - join: [b1.hole[5], b2.hole[5]]
""",
    )
    assert codes(a) == []
    np.testing.assert_allclose(a.instances["b2"].matrix[:3, 3], [0, -20, 0], atol=1e-6)
    assert sum(i.auto for i in a.instances.values()) == 2


def test_join_side_minus_and_angle(cat):
    a = asm(
        cat,
        """tdl: 0.1
parts: {b1: beam-5, b2: beam-5}
connect:
  - {join: [b1.hole[1], b2.hole[1]], side: "-", angle: 90}
""",
    )
    b2 = a.instances["b2"]
    hole = b2.world(b2.part.connector("hole[1]"))
    np.testing.assert_allclose(hole[:3, 3], [0, 20, -40], atol=1e-6)
    # Below b1 but the same way up, and turned 90 degrees so its long axis lies along x.
    np.testing.assert_allclose(b2.matrix[:3, 1], [0, 1, 0], atol=1e-6)
    assert abs(b2.matrix[0, 2]) == pytest.approx(1)


@pytest.mark.parametrize(
    "stmt,code",
    [
        ("{insert: ax, into: b1.hole[16], at: 1}", "E106"),
        ("{insert: ax, into: b9.hole[1], at: 1}", "E105"),
        ("{insert: ax, into: b1.hole[1], at: 7}", "E202"),
        ("{insert: g8, into: b1.hole[1]}", "E106"),
        ("{insert: ax, into: b1.hole[1], at: 1, side: up}", "E108"),
        ("{mount: g8, on: ax, at: 1, spin: 45}", "E204"),
    ],
)
def test_connection_diagnostics(cat, stmt, code):
    a = asm(cat, BASE + f"connect:\n  - {stmt}\n")
    assert code in codes(a), codes(a)


def test_unknown_part_type_suggests(cat):
    a = asm(cat, "tdl: 0.1\nparts: {b: beam-16}\n")
    d = [d for d in a.diagnostics if d.code == "E103"][0]
    assert "beam-15" in d.fix or "beam-1" in d.fix


def test_two_parts_in_one_hole(cat):
    a = asm(
        cat,
        BASE
        + """connect:
  - {insert: ax, into: b1.hole[1], at: 1}
  - {insert: ax2, into: b1.hole[1], at: 1}
""",
    )
    assert "E205" in codes(a)


def test_loop_gap_reported(cat):
    a = asm(
        cat,
        BASE
        + """connect:
  - {insert: ax, into: [b1.hole[3], b2.hole[3]], at: [1, 4]}
  - {insert: ax2, into: [b1.hole[5], b2.hole[6]], at: [1, 4]}
""",
    )
    assert "E401" in codes(a)


def test_unplaced_part(cat):
    a = asm(cat, BASE)
    assert codes(a).count("E303") == 5


def test_mpd_round_trip(cat, ldraw):
    from technik.export.ldraw import to_mpd
    from technik.ldraw.model import load_text

    a = asm(
        cat,
        BASE
        + """connect:
  - {insert: ax, into: [b1.hole[3], b2.hole[3]], at: [1, 4]}
  - {mount: g8, on: ax, at: 2}
""",
    )
    m = load_text(to_mpd(a), "x.mpd", library=ldraw)
    placed = {i.id: i for i in a.placed()}
    assert len(m.instances) == len(placed)
    got = sorted(tuple(np.round(i.matrix[:3, 3], 3)) for i in m.instances)
    want = sorted(tuple(np.round(i.matrix[:3, 3], 3)) for i in placed.values())
    assert got == want


def test_second_pin_fixes_the_angle(cat):
    a = asm(
        cat,
        """tdl: 0.1
parts: {b1: beam-7, arm: beam-bent-4x4}
connect:
  - join: [b1.hole[1], arm.hole[1]]
  - join: [b1.hole[3], arm.hole[3]]
""",
    )
    assert codes(a) == []
    arm = a.instances["arm"]
    p = arm.world(arm.part.connector("hole[3]"))[:3, 3]
    np.testing.assert_allclose(p[[0, 2]], [0, -20], atol=1e-6)


def test_wrong_hole_still_reports_gap(cat):
    a = asm(
        cat,
        """tdl: 0.1
parts: {b1: beam-7, b2: beam-7}
connect:
  - join: [b1.hole[1], b2.hole[1]]
  - join: [b1.hole[3], b2.hole[4]]
""",
    )
    assert "E401" in codes(a)
