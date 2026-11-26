"""Files with thousands of parts: unknown part types, loose parts and the overlap sweep."""

import time

import numpy as np
import pytest

pytestmark = pytest.mark.library

N = 3000


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    return Catalog(ldraw)


def _build(cat, text):
    from robotbench.tdl.assemble import build
    from robotbench.tdl.parse import parse_text

    doc, diags = parse_text(text)
    return build(doc, cat, diags)


def test_unknown_part_types_build_quickly(cat):
    # A few dozen unknown type names, each used by many parts, as an importer that keeps
    # LDraw primitives produces. The known parts matter because the close-match search for
    # an unknown id runs over them. Before the fix this build took 17 s.
    parts = "".join(f"  p{k}: {{part: no-such-part-{k % 40}}}\n" for k in range(N))
    parts += "".join(f"  b{k}: {{part: beam-3}}\n" for k in range(N))
    places = "".join(f"  - {{place: p{k}, pose: {{pos: [{k}, 0, 0]}}}}\n" for k in range(N))
    places += "".join(f"  - {{place: b{k}, pose: {{pos: [{4 * k}, 0, 0]}}}}\n" for k in range(N))
    text = f"tdl: 0.1\nanchor: b0\nparts:\n{parts}connect:\n{places}"
    from robotbench.tdl.assemble import build
    from robotbench.tdl.parse import parse_text

    doc, diags = parse_text(text)
    t = time.perf_counter()
    a = build(doc, cat, diags)
    took = time.perf_counter() - t
    codes = [d.code for d in a.diagnostics]
    assert codes.count("E103") == N
    assert "E105" not in codes
    assert took < 5.0
    with_hint = [d for d in a.diagnostics if d.code == "E103" and "Did you mean" in (d.fix or "")]
    assert len(with_hint) <= 20


def test_unknown_id_still_reports_e105_with_suggestion(cat):
    a = _build(
        cat,
        "tdl: 0.1\nparts:\n  beam_a: {part: beam-5}\n  axle: {part: axle-3}\n"
        "connect:\n  - {insert: axle, into: beam_b.hole[1]}\n",
    )
    e105 = [d for d in a.diagnostics if d.code == "E105"]
    assert len(e105) == 1
    assert "beam_a" in (e105[0].fix or "")


def test_isolated_parts_analyze_to_six_dof_each(cat):
    from robotbench.solve.mechanism import analyze

    parts = "".join(f"  b{k}: {{part: beam-3}}\n" for k in range(N))
    places = "".join(f"  - {{place: b{k}, pose: {{pos: [{4 * k}, 0, 0]}}}}\n" for k in range(N))
    a = _build(cat, f"tdl: 0.1\nparts:\n{parts}connect:\n{places}")
    mech = analyze(a)
    assert len(mech.bodies) == N
    assert mech.dof == 6 * (N - 1)


def _all_pairs(boxes):
    from robotbench.solve.collide import DEPTH

    out = []
    for x in range(len(boxes)):
        for y in range(x + 1, len(boxes)):
            lo = max(boxes[x][0][0], boxes[y][0][0]) + DEPTH
            hi = min(boxes[x][1][0], boxes[y][1][0]) - DEPTH
            if lo < hi:
                out.append((x, y))
    return out


def test_box_sweep_matches_the_pair_loop():
    from robotbench.solve.collide import _box_pairs

    rng = np.random.default_rng(3)
    for size in (0, 1, 2, 50, 400):
        lo = rng.uniform(-200, 200, (size, 3))
        boxes = [(p, p + rng.uniform(0, 40, 3)) for p in lo]
        # Thin and equal boxes too, where the DEPTH margin and ties matter.
        boxes += [(np.zeros(3), np.full(3, 2.5)), (np.zeros(3), np.full(3, 3.5))] * 2
        assert _box_pairs(boxes) == _all_pairs(boxes)


def test_overlaps_skip_parts_without_triangles(cat, monkeypatch):
    import robotbench.solve.collide as collide

    a = _build(
        cat,
        "tdl: 0.1\nparts:\n  a: {part: beam-5}\n  b: {part: beam-5}\n  c: {part: beam-5}\n"
        "connect:\n  - {place: a}\n  - {place: b}\n  - {place: c}\n",
    )
    real = collide._world_mesh

    def empty_c(asm, iid):
        if iid == "c":
            return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), np.int64)
        return real(asm, iid)

    monkeypatch.setattr(collide, "_world_mesh", empty_c)
    assert [(o.a, o.b) for o in collide.find_overlaps(a)] == [("a", "b")]
