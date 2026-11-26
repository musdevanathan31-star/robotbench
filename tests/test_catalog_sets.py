"""M19: the SPIKE set builds in examples/spike use catalog parts and connect where they can."""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pytest

SPIKE = Path(__file__).parent.parent / "examples" / "spike"

# Parts that keep a 'place' statement or a posed 'use', by file. Each is an anchor, a loose
# object, a part that rests without a joint, or a gap listed in docs/build/catalog.md.
ALLOWED_POSES = {
    "advanced-driving-base/front.tdl.yaml": {"beam9"},
    "advanced-driving-base/rear.tdl.yaml": {"base_beam_a"},
    "advanced-driving-base/robot.tdl.yaml": {"rear"},
    "competition/crates/book1.tdl.yaml": {"green_brick", "blue_brick", "red_brick", "yellow_brick"},
    "competition/dozer/dozer-on-adb.tdl.yaml": {"dozer"},
    "competition/driving-base-tools-accessories/book1.tdl.yaml": {"cube", "stand"},
    "competition/driving-base-tools-accessories/stand.tdl.yaml": {"base"},
    "competition/driving-base/book1.tdl.yaml": {"frame"},
    "competition/game-module/book1.tdl.yaml": {"arm_l_azure", "arm_r_azure", "rack"},
    "competition/hopper/book1.tdl.yaml": {"clip_yellow", "hub"},
    "competition/markers/book1.tdl.yaml": {"a_wheel", "b_wheel"},
    "lessons/automate-it/book2.tdl.yaml": {"frame_a"},
    "lessons/automate-it/book3.tdl.yaml": {"gear_a", "gear_b"},
    "lessons/brain-game/book2.tdl.yaml": {"deck", "tray_back", "tray_front"},
    "lessons/break-dance/book1.tdl.yaml": {"hub", "rod"},
    "lessons/broken/book1.tdl.yaml": {"arm_lift", "block_h_1"},
    "lessons/broken/book2.tdl.yaml": {"arm"},
    "lessons/goal/book1.tdl.yaml": {"hub"},
    "lessons/goal/book2.tdl.yaml": {
        "ball_beam",
        "spin_gear_1",
        "goal_beam_back",
        "brick_red_1",
        "brick_red_2",
        "brick_yellow_1",
        "brick_yellow_2",
        "brick_green_1",
        "brick_green_2",
    },
    "lessons/going-the-distance/book1.tdl.yaml": {"clip"},
    "lessons/going-the-distance/book2.tdl.yaml": {"pupil_l", "pupil_r"},
    "lessons/going-the-distance/going-the-distance.tdl.yaml": {"pupil_l", "pupil_r"},
    "lessons/help/book1.tdl.yaml": {"color_sensor", "yellow_1"},
    "lessons/ideas-the-lego-way/book1.tdl.yaml": {"eye_brick"},
    "lessons/keep-it-really-safe/book2.tdl.yaml": {"hub"},
    "lessons/keep-ti-safe/book2.tdl.yaml": {"valuable_brick_1", "valuable_gear"},
    "lessons/out-of-order/book1.tdl.yaml": {"bridge_green_1"},
    "lessons/place-your-order/book2.tdl.yaml": {
        "marker",
        "pair_magenta",
        "pair_red",
        "pair_blue",
        "pair_green",
    },
    "lessons/rain-of-shine/book1.tdl.yaml": {"motor_a"},
    "lessons/rain-of-shine/rain-of-shine.tdl.yaml": {"motor_a"},
    "lessons/repeat-5-times/book1.tdl.yaml": {"crank_a"},
    "lessons/repeat-5-times/repeat-5-times.tdl.yaml": {"crank_a"},
    "lessons/supercleaup/book1.tdl.yaml": {"base", "motor"},
    "lessons/supercleaup/book2.tdl.yaml": {"base", "motor"},
    "lessons/supercleaup/book3.tdl.yaml": {"hub"},
    "lessons/track-your-packages/book1.tdl.yaml": {"base", "h_beam"},
    "lessons/track-your-packages/book2.tdl.yaml": {"pk", "frame"},
    "lessons/veggie-love/book2.tdl.yaml": {"carriage/motor", "sweeper/rack"},
    "lessons/what-is-this/book1.tdl.yaml": {"base"},
    "lessons/what-is-this/what-is-this.tdl.yaml": {"base"},
    "lessons/wind-speed/book1.tdl.yaml": {"hub"},
    "lessons/wind-speed/book2.tdl.yaml": {"motor"},
    "lessons/wind-speed/wind-speed.tdl.yaml": {"hub"},
}

PLACE = re.compile(r"\{place:\s*([\w/\-]+)")
POSED_USE = re.compile(r"use:\s*[\w\-]+,\s*as:\s*([\w\-]+),\s*pose:")


def _files() -> list[Path]:
    return sorted(SPIKE.rglob("*.tdl.yaml"))


def _rel(p: Path) -> str:
    return p.relative_to(SPIKE).as_posix()


def test_spike_examples_name_no_raw_ldraw_parts():
    bad = [(_rel(p), m) for p in _files() for m in re.findall(r"ldraw:\w+", p.read_text("utf-8"))]
    assert not bad


def test_spike_examples_place_only_parts_that_cannot_connect():
    extra = {}
    for p in _files():
        text = p.read_text("utf-8")
        posed = set(PLACE.findall(text)) | set(POSED_USE.findall(text))
        new = posed - ALLOWED_POSES.get(_rel(p), set())
        if new:
            extra[_rel(p)] = sorted(new)
    assert not extra, f"place or posed use where the allow list has none: {extra}"


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    c = Catalog(ldraw)
    if c.shadow is None:
        pytest.skip("LDCad shadow library not in the cache; run `robotbench ldraw fetch`")
    return c


@pytest.mark.library
def test_set_parts_added_for_m19(cat):
    for name in (
        "brick-2x4",
        "plate-2x8",
        "brick-curved-2x2",
        "brick-curved-8x2",
        "pin-with-hole",
        "tile-1x1-round-eye",
        "cross-block-2x3",
    ):
        assert cat.get(name).connectors, name
    assert cat.resolve_name("ldraw:3001") == "brick-2x4"


@pytest.mark.library
def test_curved_slope_antistuds_lie_on_its_flat_underside(cat):
    slope = cat.get("brick-curved-2x2")
    anti = [c for c in slope.connectors if c.kind == "antistud"]
    assert len(anti) == 4 and len(slope.connectors) == 4
    assert all(c.center[1] == pytest.approx(-2) for c in anti)
    blade = cat.get("brick-curved-8x2")
    assert {c.kind for c in blade.connectors} == {"antistud"}


@pytest.mark.library
def test_curved_panel_has_bottom_pin_holes(cat):
    panel = cat.get("panel-curved-3x11")
    zs = [panel.connector(f"bottom[{i}]").center[2] for i in range(1, 6)]
    assert zs == [-80, -40, 0, 40, 80]
    assert np.allclose(panel.connector("bottom[1]").axis, [0, 1, 0])


@pytest.mark.library
def test_chicken_stands_on_one_stud(cat):
    assert [c.kind for c in cat.get("chicken").connectors] == ["antistud"]


@pytest.mark.library
@pytest.mark.parametrize(
    "path",
    [
        "lessons/rain-of-shine/book1.tdl.yaml",
        "lessons/design-for-someone/book1.tdl.yaml",
        "lessons/place-your-order/book1.tdl.yaml",
        "lessons/keep-it-really-safe/book2.tdl.yaml",
        "competition/game-module/book1.tdl.yaml",
    ],
)
def test_converted_builds_have_no_errors_or_loose_parts(cat, path):
    from robotbench.parts.catalog import Catalog
    from robotbench.tdl.assemble import load

    asm = load(SPIKE / path, Catalog(cat.library, cat.shadow))
    bad = [str(d) for d in asm.diagnostics if d.severity == "error" or d.code in ("W504", "W506")]
    assert not bad


@pytest.mark.library
@pytest.mark.parametrize(
    ("path", "lower", "upper"),
    [
        ("lessons/help/book1.tdl.yaml", "green_1", "green_2"),
        ("competition/driving-base-tools-accessories/cube.tdl.yaml", "blue_1", "blue_2"),
        ("lessons/keep-ti-safe/book2.tdl.yaml", "valuable_brick_1", "valuable_brick_2"),
    ],
)
def test_stacked_bricks_sit_one_brick_height_apart(cat, path, lower, upper):
    # A brick's bottom tube is also listed as hole[i], 8 LDU above its antistud. A stud in
    # hole[i] sinks the upper brick 8 LDU, so the files join the antistuds.
    from robotbench.parts.catalog import Catalog
    from robotbench.tdl.assemble import load

    asm = load(SPIKE / path, Catalog(cat.library, cat.shadow))
    a, b = asm.instances[lower].matrix, asm.instances[upper].matrix
    offset = np.linalg.inv(a) @ b
    assert np.allclose(offset[:3, 3], [0, -24, 0])
