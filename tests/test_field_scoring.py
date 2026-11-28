"""The field world meets scoring and the test runner: BIOGLOW scored from the simulated
field, the Program tab's score panel, and random changes reaching the field world."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
FIELD = DATA / "environments" / "test-field"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"

# The expectations below come from tests/test_environment_bioglow.py, which counts them by
# hand from the rulebook: the field as set up scores M10 (20) and nothing else, M10 loses
# 10 when one habitat leaves its start position, and M12 scores 20 with the cane raised
# past 85 degrees and touching the tree.
UNTOUCHED = {f"M{i:02d}": 0 for i in range(1, 16)} | {"M10": 20}


def test_bioglow_placements():
    from robotbench.physics.field_env import load_field_environment

    fe = load_field_environment(BIOGLOW)
    names = [p.name for p in fe.models]
    assert names == [
        "m01",
        "m01-stand",
        "m02",
        "m03",
        "m04",
        "m05",
        "m06",
        "tree",
        "m10-spider",
        "m10-snail",
        "m11",
        "m12",
        "m13",
        "m14",
        "m15",
    ]
    assert fe.placement_of("m07") is fe.placement_of("m06")  # one model, two entries
    assert fe.placement_of("m12").joints == ["tree/angle_connector_1_1"]
    # M13 to M15 take their dock's pose: mine, city and farm by default.
    assert fe.placement_of("m13").at == (1888.5, 1036.2, 45)
    assert fe.placement_of("m15").at == (1000.2, 628.2, 90)
    assert fe.walls_mm == pytest.approx((-181, 0, 2181, 1143))
    assert {"home-left", "launch-left", "m01-survey-area"} <= set(fe.areas)
    assert "m12-post-space" not in fe.areas  # a box fixed to a model, left to the scoring


@pytest.fixture(scope="module")
def bioglow(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(COMPACT, BIOGLOW, start=(250, 200, 45))


def _missions(world) -> dict:
    from robotbench.environment.scoring import score_run

    out = score_run(BIOGLOW, world)
    assert "static_field" not in out
    return out["missions"]


@pytest.mark.slow
@pytest.mark.library
def test_bioglow_untouched_field_scores_the_start(bioglow):
    w = bioglow
    w.reset(0)
    assert _missions(w) == UNTOUCHED
    st = w.field_state()
    assert st.home == "home-left"
    assert st.joints == {
        "m01-stand.lidar-map": 0.0,
        "m03.flag": 0.0,
        "m03.platform": 0.0,
        "m05.root": 0.0,
        "m06.ant": 0.0,
        "m06.leaf-1": 0.0,
        "m06.leaf-2": 0.0,
        "m06.leaf-3": 0.0,
        "m06.leaf-4": 0.0,
        "m06.cams": 0.0,
        "m06.gear": 0.0,
        "m07.lever": 0.0,
        "m07.lever.tilt": 0.0,
        "m07.mycelium": 0.0,
        "m11.root-cover": 0.0,
        "m12.cane": 0.0,
        "m13.insert": 0.0,
        "m13.young-trees": 0.0,
        "m15.canopy": 0.0,
        "m15.hatch": 0.0,
        "m15.skylight": 0.0,
        "tree.camera-trap": 0.0,
        "tree.platform": 0.0,
        "tree.vine-arm": 0.0,
    }
    # The models held by Dual Lock stay put. The M12 cane swings a little on its hinge
    # under gravity, nowhere near raised.
    w.step(0.5, {})
    assert _missions(w) == UNTOUCHED
    assert abs(w.field_state().joints["m12.cane"]) < 30
    for name in ("m10-spider.habitat", "m10-snail.habitat", "m12.tree", "m12.post"):
        b = w.field_state().bodies[name]
        assert math.dist(b.position, b.start_position) < 0.5, name
    assert w.data.warning.number.sum() == 0


@pytest.mark.slow
@pytest.mark.library
def test_bioglow_cane_and_habitat_set_by_hand(bioglow):
    import mujoco

    w = bioglow
    w.reset(0)
    # Raise the M12 cane to a reading of 110 degrees, whichever way its hinge turns.
    adr, scale = next((a, s) for n, a, s in w._adapter.joints if n == "m12.cane")
    w.data.qpos[adr] = 110 / scale
    mujoco.mj_forward(w.model, w.data)
    st = w.field_state()
    assert st.joints["m12.cane"] == pytest.approx(110)
    assert st.touching("m12.cane", "m12.tree")
    got = _missions(w)
    assert got == UNTOUCHED | {"M12": 20}
    # Move the snail habitat 40 mm off its start position: M10 loses its 10 points.
    x, y, h = w.pose_of("m10-snail")
    w.move_body("m10-snail", (x, y + 40, h), start=False)
    assert _missions(w) == UNTOUCHED | {"M12": 20, "M10": 10}
    w.reset(0)
    assert _missions(w) == UNTOUCHED


@pytest.mark.slow
@pytest.mark.library
def test_program_tab_scores_the_simulated_field(bioglow, tmp_path):
    """ProgramTab._score scores a run whose world is a FieldWorld from its field state."""
    import mujoco

    from robotbench.studio.live import RunWorld
    from robotbench.studio.program_tab import ProgramTab

    w = bioglow
    w.reset(0)
    adr, scale = next((a, s) for n, a, s in w._adapter.joints if n == "m12.cane")
    w.data.qpos[adr] = 110 / scale
    mujoco.mj_forward(w.model, w.data)
    run_world = object.__new__(RunWorld)  # the live run's wrapper around its hub world
    run_world.hub_world = w
    run = SimpleNamespace(world=run_world, hub=None, score=None, environment=None)
    proj = SimpleNamespace(root=tmp_path, settings={"environment": str(BIOGLOW)})
    ProgramTab(SimpleNamespace(project=proj, owner=None))._score(run)
    assert run.score["total"] == 40 and run.score["missions"]["M12"] == 20
    assert run.score["in_home"] is True and "static_field" not in run.score
    assert run.environment == "BIOGLOW 2026-27, version 1"
    w.reset(0)


# --- the test runner on an environment field ----------------------------------------------

DRIVE = """from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    motor_pair.move(motor_pair.PAIR_1, 0, velocity=300)
    await runloop.sleep_ms(1000)
runloop.run(main())
"""


def _field_test(tmp_path: Path) -> Path:
    (tmp_path / "drive.py").write_text(DRIVE, encoding="utf-8")
    f = tmp_path / "drive.test.yaml"
    f.write_text(
        "test: 0.2\nkind: run\n"
        f"model: {COMPACT.as_posix()}\nprogram: drive.py\nfield: {FIELD.as_posix()}\n"
        "start: {x: 600, y: 300, heading: 0}\nseconds: 1.2\n"
        "checks:\n  - {no_tip: true}\n  - {total: 0}\n"
        "runs: 2\nseed: 3\nrandom_changes:\n  preset: practice-table\n"
        "  start_position: a-lot\n  one_wheel_slips: a-lot\n  table_not_level: a-lot\n"
        "  low_battery: a-lot\n  worn_tires: a-lot\n  mission_models: a-lot\n",
        encoding="utf-8",
    )
    return f


@pytest.mark.library
def test_random_changes_reach_the_field_world(ldraw, tmp_path):
    pytest.importorskip("mujoco")
    from robotbench.testing import world as adapter
    from robotbench.testing.changes import draw
    from robotbench.testing.run import run_one, run_seed
    from robotbench.testing.testfile import load

    spec = load(_field_test(tmp_path))
    assert adapter.mission_models(spec) == ["barrier", "side-barrier", "crate"]
    seed = run_seed(spec, 1)
    drawn = draw(spec.settings, seed, adapter.mission_models(spec))
    built = adapter.build(spec, drawn)
    w = built.world
    assert set(built.applied) == set(adapter.FIELD_SUPPORTED) & set(drawn)
    assert set(built.waiting) == {"dusty_mat", "bumpy_mat"}
    v = w.drawn_values()
    slip = drawn["one_wheel_slips"]
    grip = drawn["dusty_wheels"]["grip"]
    weak = adapter.side_tires(w, slip["side"])
    assert len(weak) == 1
    for iid, mu in v["tire_mu"].items():
        want = 0.85 * grip * ((1 - slip["less"]) if iid in weak else 1.0)
        assert mu == pytest.approx(want)
    assert v["tilt_deg"] == drawn["table_not_level"]["tilt_deg"]
    assert v["tilt_toward_deg"] == drawn["table_not_level"]["direction_deg"]
    assert v["motor_torque_scale"] == pytest.approx(drawn["low_battery"]["level"])
    assert v["wheel_radius_scale"] == pytest.approx(1 - drawn["worn_tires"]["smaller"])
    assert v["backlash_mm"] == [drawn["wobbly_gears"]["backlash_mm"]] * len(w.mech.meshes)
    off = drawn["mission_models"]["models"]["crate"]
    x, y, h = w.pose_of("crate")
    assert (x, y, h) == pytest.approx((800 + off["x_mm"], 500 + off["y_mm"], off["heading_deg"]))

    # A run, and the same run again from its seed, end in the same place.
    a = run_one(spec, spec.settings, seed, 1)
    b = run_one(spec, spec.settings, seed, 1)
    assert a["error"] is None, a.get("traceback")
    assert a["drawn"] == b["drawn"] == drawn
    assert a["end"] == b["end"]
    assert a["end"]["x_mm"] - a["start"]["x_mm"] > 50  # it drove
    assert a["score"] == 0 and a["passed"]
    assert set(a["waiting_for_physics"]) == {"dusty_mat", "bumpy_mat"}
    assert adapter.supported(spec) == adapter.FIELD_SUPPORTED


@pytest.mark.slow
@pytest.mark.library
def test_docks_and_variant_change_at_reset(bioglow):
    """reset takes docks and a variant (SIM-35). Swapping M14 and M15 moves both to the
    other dock without a rebuild. The taped-tree variant mounts the tree another way, so
    that reset builds the MuJoCo model again from the files already read."""
    import time

    w = bioglow
    model = w.model
    t = time.perf_counter()
    w.reset(0, docks={"city": "m15", "farm": "m14"})
    assert time.perf_counter() - t < 5.0
    assert w.model is model
    assert w.pose_of("m15")[:2] == pytest.approx((1280.1, 90.8), abs=0.01)
    assert w.pose_of("m14")[:2] == pytest.approx((1000.2, 628.2), abs=0.01)
    assert w.field_state().docks == {"mine": "m13", "city": "m15", "farm": "m14"}
    w.step(0.1, {})
    w.reset(0, docks={})
    assert w.pose_of("m15")[:2] == pytest.approx((1000.2, 628.2), abs=0.01)

    loaded = dict(w._loaded)
    w.reset(0, variant="tree-taped")
    assert w.field.setup.variant == "tree-taped" and w._loaded == loaded
    assert next(o for o in w.field_models() if o.name == "tree").mount == "taped"
    w.step(0.1, {})
    w.reset(0, variant="tree-not-taped")
    assert w.field.setup.variant == "tree-not-taped"


@pytest.mark.slow
@pytest.mark.library
def test_m03_platform_flips_under_a_steady_push(bioglow):
    """M03's four-bar turns the platform over when its lever is pushed. Its base used to get
    one convex hull, which filled the open frame the links swing in and stopped the lever at
    26 degrees. A model with moving parts now gets one hull per part. 0.3 N m held for
    2 s flips it without tearing M03 off its Dual Lock."""
    w = bioglow
    w.reset(0)
    qadr, dadr, q0, scale, _mid = w._mech.joints["m03.platform"]
    for _ in range(20):
        w.data.qfrc_applied[:] = 0
        w.data.qfrc_applied[dadr] = 0.3
        w.step(0.1, {})
    w.data.qfrc_applied[:] = 0
    assert w.field_state().joints["m03.platform"] > 90
    assert not [e for e in w.events() if e["kind"] == "release"]
    w.reset(0)
