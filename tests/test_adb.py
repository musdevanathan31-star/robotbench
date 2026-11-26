"""Regression checks for the Advanced Driving Base transcription (milestone M13)."""

from __future__ import annotations

import numpy as np
import pytest

from .conftest import DATA

pytestmark = [pytest.mark.library, pytest.mark.slow]

ADB = DATA.parent.parent / "examples" / "spike" / "advanced-driving-base"
BOOKS = ["front", "right", "left", "rear", "robot"]
LDU_PER_MM = 2.5


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    c = Catalog(ldraw)
    if c.shadow is None:
        pytest.skip("LDCad shadow library missing")
    return c


@pytest.fixture(scope="module")
def robot(cat):
    from robotbench.tdl.assemble import load

    return load(ADB / "robot.tdl.yaml", cat)


def _lowest(asm, iid: str) -> float:
    """The lowest point of a part, in LDU. LDraw's -Y is up, so the lowest point has the largest y."""
    from robotbench.solve.collide import _world_mesh

    return float(_world_mesh(asm, iid)[0][:, 1].max())


@pytest.mark.parametrize("book", BOOKS)
def test_book_file_places_with_no_errors_or_overlaps(cat, book):
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(ADB / f"{book}.tdl.yaml", cat)
    assert len(asm.placed()) == len(asm.instances)
    run_checks(asm)
    errors = [str(d) for d in asm.diagnostics if d.severity == "error"]
    assert errors == []


def test_robot_has_234_parts(robot):
    assert len(robot.instances) == 234
    assert len(robot.placed()) == 234


def test_wheels_and_casters_touch_the_floor(robot):
    floor = max(_lowest(robot, i.id) for i in robot.placed() if not i.hidden)
    contacts = {
        "left wheel": "right/wheel",
        "right wheel": "left/wheel",
        "left caster ball": "front/left_ball",
        "right caster ball": "front/right_ball",
    }
    gaps_mm = {name: (floor - _lowest(robot, iid)) / LDU_PER_MM for name, iid in contacts.items()}
    assert all(g <= 1.0 for g in gaps_mm.values()), gaps_mm


def test_wheels_turn_about_the_robot_side_axis(robot):
    from robotbench.solve.collide import _world_mesh

    for iid in ("right/wheel", "left/wheel"):
        pos = _world_mesh(robot, iid)[0]
        size = pos.max(0) - pos.min(0)
        # 88 mm across in X and Y, narrow along Z (the robot's left-right axis)
        assert np.allclose(size[:2], 88 * LDU_PER_MM, atol=2.5), size
        assert size[2] < 0.25 * size[0], size
