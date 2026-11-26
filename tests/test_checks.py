"""One test per diagnostic code, plus mechanism checks: gear ratios, DOF and loop closure."""

import numpy as np
import pytest

from robotbench.tdl.diagnostics import CODES
from robotbench.tdl.parse import parse_text

from .conftest import DATA

pytestmark = pytest.mark.library
EXAMPLES = DATA.parent.parent / "examples"


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    c = Catalog(ldraw)
    if c.shadow is None:
        pytest.skip("LDCad shadow library missing")
    return c


def run(cat, text, checks=True):
    from robotbench.tdl.assemble import build
    from robotbench.tdl.check import run_checks

    doc, diags = parse_text(text)
    a = build(doc, cat, diags)
    if checks and a.placed():
        run_checks(a)
    return a


def codes(a):
    return [d.code for d in a.diagnostics]


GEAR_ON_MOTOR = """tdl: 0.1
parts:
  motor: {{part: spike-medium-motor}}
  gear: {{part: {gear}}}
  p1: {{part: pin-friction}}
  p2: {{part: pin-friction}}
connect:
  - {{insert: p1.a, into: gear.{h1}}}
  - {{insert: p2.a, into: gear.{h2}}}
  - {{insert: p1.b, into: motor.output_pin[1]}}
  - {{insert: p2.b, into: motor.{o2}}}
"""


FRAME = """tdl: 0.1
parts:
  b1: {part: beam-9}
  b2: {part: beam-9}
  ax_a: {part: axle-5}
  ax_b: {part: axle-5}
"""
AXLES = """  - {insert: ax_a, into: [b1.hole[1], b2.hole[1]], at: [1, 4]}
  - {insert: ax_b, into: [b1.hole[3], b2.hole[3]], at: [1, 4]}
"""

CASES = {
    "E101": "tdl: 0.1\nparts: {a: [\n",
    "E102": "parts: {a: beam-3}\n",
    "E103": "tdl: 0.1\nparts: {a: beam-99}\n",
    "E104": "tdl: 0.1\nparts: {a: {part: beam-3, color: plaid}}\n",
    "E105": "tdl: 0.1\nparts: {a: beam-3}\nconnect:\n  - {join: [a.hole[1], z.hole[1]]}\n",
    "E106": "tdl: 0.1\nparts: {a: beam-3, b: beam-3}\nconnect:\n"
    "  - {join: [a.hole[4], b.hole[1]]}\n",
    "E107": "tdl: 0.1\nparts: {a: beam-3}\nconnect:\n  - {bolt: a}\n",
    "E108": "tdl: 0.1\nparts: {a: beam-3, b: beam-3}\nconnect:\n"
    "  - {join: [a.hole[1], b.hole[1]], side: left}\n",
    "E109": "tdl: 0.1\nsubassemblies:\n  s: {parts: {x: beam-3}}\nparts: {a: beam-3}\n"
    "connect:\n  - {use: s, as: t}\n  - {use: s, as: t}\n",
    "E201": "tdl: 0.1\nparts: {a: beam-2-axle, p: pin}\nconnect:\n"
    "  - {insert: p.a, into: a.hole[1]}\n",
    "E202": FRAME + "connect:\n  - {insert: ax_a, into: b1.hole[1], at: 6}\n",
    "E203": FRAME
    + "  g1: {part: gear-8}\n  g2: {part: gear-24}\nconnect:\n"
    + AXLES
    + "  - {mount: g1, on: ax_a, at: 2}\n  - {mount: g2, on: ax_b, at: 3}\n"
    "  - {mesh: [g1, g2]}\n",
    "E204": FRAME
    + "  g1: {part: gear-8}\nconnect:\n"
    + AXLES
    + "  - {mount: g1, on: ax_a, at: 2, spin: 30}\n",
    "E205": FRAME + "connect:\n  - {insert: ax_a, into: b1.hole[1], at: 1}\n"
    "  - {insert: ax_b, into: b1.hole[1], at: 1}\n",
    "E301": "tdl: 0.1\nparts: {a: beam-7, b: beam-7}\nconnect:\n"
    "  - {place: b, pose: {pos: [0, 0, 0.5]}}\n",
    "E302": "tdl: 0.1\nparts: {a: beam-3, b: beam-3, p: pin}\nconnect:\n"
    "  - {insert: p.a, into: a.hole[1]}\n  - {insert: p.a, into: b.hole[1]}\n",
    "E303": "tdl: 0.1\nparts: {a: beam-3, b: beam-3}\n",
    "E401": "tdl: 0.1\nparts: {a: beam-7, b: beam-7}\nconnect:\n"
    "  - {join: [a.hole[1], b.hole[1]]}\n  - {join: [a.hole[3], b.hole[5]]}\n",
    "E402": FRAME + "  m: {part: spike-large-motor}\n  g24: {part: gear-24}\n"
    "  g16a: {part: gear-16}\n  g8: {part: gear-8}\n  g16b: {part: gear-16}\n"
    "connect:\n" + AXLES + "  - {mount: g24, on: ax_a, at: 2}\n  - {mount: g16a, on: ax_a, at: 3}\n"
    "  - {mount: g8, on: ax_b, at: 2}\n  - {mount: g16b, on: ax_b, at: 3}\n"
    "  - {insert: ax_a, into: m.output, at: 0}\nelectronics: {ports: {A: m}}\n",
    "W503": "tdl: 0.1\nparts: {m: spike-medium-motor}\n",
    "W504": "tdl: 0.1\nparts: {a: 'ldraw:3002'}\n",
    "W505": FRAME + "connect:\n  - {insert: ax_a, into: b1.hole[1]}\n",
    "W506": "tdl: 0.1\nparts: {a: beam-3, b: beam-3}\nconnect:\n"
    "  - {place: b, pose: {pos: [5, 0, 0]}}\n",
    "W507": FRAME
    + "  g1: {part: gear-8}\n  g2: {part: gear-16}\nconnect:\n"
    + AXLES
    + "  - {mount: g1, on: ax_a, at: 2}\n  - {mount: g2, on: ax_b, at: 2}\n",
    "W508": GEAR_ON_MOTOR.format(gear="gear-24", h1="hole[1]", h2="hole[5]", o2="output_pin[2]"),
}


def test_every_code_has_a_case():
    assert set(CASES) == set(CODES)


@pytest.mark.parametrize("code", sorted(CASES))
def test_diagnostic(cat, code):
    a = run(cat, CASES[code])
    assert code in codes(a), codes(a)
    d = next(d for d in a.diagnostics if d.code == code)
    assert d.message


def test_reduction_ratios_match_hand_calculation(cat):
    from robotbench.solve.mechanism import analyze, body_speeds
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml", cat)
    m = analyze(a)
    assert sorted(g.teeth for g in m.meshes) == [(8, 24), (8, 40)]
    sp = body_speeds(m, {"motor": 1050})
    speed = {m.group_name(g): w for g, w in sp.items() if w is not None}
    # 8:24 then 8:40 is 15:1, and two external meshes keep the direction.
    assert np.linalg.norm(speed["mid_axle"]) == pytest.approx(350)
    assert np.linalg.norm(speed["out_axle"]) == pytest.approx(70)
    assert float(speed["out_axle"] @ speed["in_axle"]) > 0
    assert float(speed["mid_axle"] @ speed["in_axle"]) < 0


def test_four_bar_closes_with_one_dof(cat):
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "mechanisms" / "four-bar.tdl.yaml", cat)
    assert codes(a) == []
    m = analyze(a)
    assert m.dof == 1
    assert len(m.idle) == 2


def test_describe_mentions_ratio(cat):
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import describe, run_checks

    a = load(EXAMPLES / "reduction.tdl.yaml", cat)
    text = describe(a, run_checks(a, collisions=False))
    assert "out_axle 70 deg/s, same direction" in text
    assert "3:1" in text and "5:1" in text


def test_gear_pinned_through_opposite_holes_is_centered(cat):
    a = run(
        cat,
        GEAR_ON_MOTOR.format(
            gear="gear-28-double-bevel", h1="hole[1]", h2="hole[5]", o2="output_pin[3]"
        ),
    )
    assert "W508" not in codes(a), [d.message for d in a.diagnostics]


@pytest.mark.library
def test_two_motors_driving_one_part_can_turn():
    """Repeat 5 Times anchors on the crank its two motors turn together, and both motor
    housings hang from that crank through the motor joints. Neither motor is locked."""
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    a = load(EXAMPLES / "spike" / "lessons" / "repeat-5-times" / "book1.tdl.yaml")
    run_checks(a, collisions=False)
    assert "E402" not in [d.code for d in a.diagnostics]
