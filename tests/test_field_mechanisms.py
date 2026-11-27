"""Moving parts of the BIOGLOW mission models in FieldWorld: a steady push or pull on a
named joint moves it, and the mission's scoring condition flips."""

from __future__ import annotations

import math

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"


@pytest.fixture(scope="module")
def bioglow(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(COMPACT, BIOGLOW, start=(250, 200, 45))


def _missions(world) -> dict:
    from robotbench.environment.scoring import score_run

    return score_run(BIOGLOW, world)["missions"]


def _push(world, joint: str, amount: float, seconds: float = 1.0) -> float:
    """Push a named joint with a steady force (N, a slide) or torque (N m, a hinge) in the
    direction its reading grows, and return the reading."""
    _qadr, dadr, _q0, scale, _mid = world._mech.joints[joint]
    for _ in range(round(seconds / 0.1)):
        world.data.qfrc_applied[:] = 0
        world.data.qfrc_applied[dadr] = amount * (1 if scale > 0 else -1)
        world.step(0.1, {})
    world.data.qfrc_applied[:] = 0
    return world.field_state().joints[joint]


@pytest.mark.slow
@pytest.mark.library
def test_m06_sled_slides_the_ant_to_the_nest(bioglow):
    w = bioglow
    w.reset(0)
    assert w.field_state().joints["m06.ant"] == 0.0
    assert _missions(w)["M06"] == 0
    # The ant and its figure ride the sled; the leaf fragments stay in the nest.
    reading = _push(w, "m06.ant", 0.5)
    st = w.field_state()
    assert 46 < reading < 50  # stopped at the end of its 48 mm travel
    for name in ("m06.ant", "m06.ant-figure"):
        b = st.bodies[name]
        assert math.dist(b.position, b.start_position) == pytest.approx(reading, abs=2)
    for i in range(1, 5):
        b = st.bodies[f"m06.fragment-{i}"]
        assert math.dist(b.position, b.start_position) < 2
    assert _missions(w)["M06"] == 40
    w.reset(0)
    assert _missions(w)["M06"] == 0
