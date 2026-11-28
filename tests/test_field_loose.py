"""Loose bodies split from held models, the M01 linkage, and the field build cache.

The perch on tests/data/environments/test-field-2 is a Dual Lock model with a gripped cap,
for the fast checks. The BIOGLOW checks read the loose bodies' part ids from
examples/fll/bioglow/field/pending-bodies.json, which the Bioglow session moves into
environment.yaml's bodies, and put them into a loaded copy of the environment.
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
FIELD_2 = DATA / "environments" / "test-field-2"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
PENDING = EXAMPLES / "fll" / "bioglow" / "field" / "pending-bodies.json"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"
UNTOUCHED = {f"M{i:02d}": 0 for i in range(1, 16)} | {"M10": 20}


def _bioglow_with_pending(setup=None):
    """The BIOGLOW field with the loose bodies' part ids from pending-bodies.json."""
    from robotbench.physics.field_env import load_field_environment

    fe = load_field_environment(BIOGLOW, setup)
    for mid, bodies in json.loads(PENDING.read_text(encoding="utf-8")).items():
        entry = fe.env.model(mid)
        for name, parts in bodies.items():
            entry.bodies[name] = list(parts)
    return fe


def _rest(world, seconds: float) -> None:
    for _ in range(int(round(seconds / 0.01))):
        world.step(0.01, {})


def _gripped(world, name: str) -> bool:
    return world.state()["owners"][name]["gripped"]


# --- settings -------------------------------------------------------------------------------


def test_loose_settings_read_names_and_grips(tmp_path):
    from robotbench.physics.field_env import load_field_environment

    fe = load_field_environment(BIOGLOW)
    settings = fe.loose_settings()
    assert list(settings) == [
        "m02.seed-1",
        "m02.seed-2",
        "m02.seed-3",
        "m04.leaf-1",
        "m04.leaf-2",
        "m04.katydid",
        "m01.crew",
        "m11.door-tools",
        "m13.leaves-1",
        "m13.leaves-2",
        "m13.leaves-3",
        "m13.leaves-4",
        "m03.rock-top",
        "tree.seed",
        "tree.platform-gear",
        "tree.vine",
        "m12.support-tie",
        "m11.seed",
        "m06.ant-figure",
    ]
    # A seed's ring comes off its bar only along the bar, toward the free end.
    assert settings["m02.seed-1"]["grip"] == {"force_n": 1.0, "out": [0, -0.509, -0.861]}
    assert settings["m04.katydid"]["grip"] is None
    # The scan marker, the red sled at M01's west end, slides on M01's axles, so it
    # stays part of M01. Only the crew on the chair is loose.
    assert list(fe.loose_parts(fe.placement_of("m01"))) == ["m01.crew"]
    assert sorted(fe.loose_parts(fe.placement_of("m02"))) == [
        "m02.seed-1",
        "m02.seed-2",
        "m02.seed-3",
    ]
    fe.physics = {"loose_bodies": ["m02"]}
    with pytest.raises(ValueError, match="<model>.<body>"):
        fe.loose_settings()
    fe.physics = {"loose_bodies": [{"body": "tree.vine", "pivot": "beam_5_5.hole[1]"}]}
    assert fe.loose_settings()["tree.vine"] == {"grip": {}, "pivot": "beam_5_5.hole[1]"}
    hinge = {"at": "beam_5_5.hole[1]", "axis": "hole"}
    fe.physics = {"loose_bodies": [{"body": "tree.vine", "pivot": hinge}]}
    assert fe.loose_settings()["tree.vine"] == {"grip": {}, "pivot": hinge}
    fe.physics = {"loose_bodies": [{"body": "tree.vine", "pivot": "beam_5_5"}]}
    with pytest.raises(ValueError, match="<part>.<connector>"):
        fe.loose_settings()


def test_clip_apart_cuts_a_piece_to_touch():
    """A cube sunk 2 mm into a slab is cut back to the slab's top face, keeping the overlap
    it is asked for, and a pin inside a hole is dropped."""
    from robotbench.physics.collision import clip_apart

    def box(lo, hi):
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        corners = [(x, y, z) for x in (0, 1) for y in (0, 1) for z in (0, 1)]
        return np.array([[(lo, hi)[c][k] for k, c in enumerate(cs)] for cs in corners])

    slab = box([-0.05, -0.05, -0.01], [0.05, 0.05, 0.0])
    cube = box([-0.01, -0.01, -0.002], [0.01, 0.01, 0.018])
    cut, depth = clip_apart(cube, slab, keep=0.0)
    assert depth == pytest.approx(0.002)
    assert cut[:, 2].min() == pytest.approx(0.0, abs=1e-9)
    assert cut[:, 2].max() == pytest.approx(0.018)
    same, depth = clip_apart(cube + [0, 0, 0.003], slab)
    assert depth == 0.0 and np.array_equal(same, cube + [0, 0, 0.003])
    pin = box([-0.002, -0.002, -0.008], [0.002, 0.002, -0.001])
    assert clip_apart(pin, slab)[0] is None


# --- the perch on test field 2 --------------------------------------------------------------


@pytest.fixture(scope="module")
def perch(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(COMPACT, FIELD_2, start=(300, 165, 0))


@pytest.mark.library
def test_perch_cap_rests_on_its_model(perch):
    """The cap is a free body of its own, gripped where it sits, touching the perch's
    base and nothing else, and it stays put at rest."""
    w = perch
    w.reset(0)
    assert w.loose_bodies() == ["perch.cap"]
    assert "perch.cap" in w.owner_names()
    st = w.field_state()
    assert st.bodies["perch.cap"].kind == "piece"
    assert st.touching_any("perch.cap") == {"perch.base"}
    start = np.array(w.pose_of("perch.cap"))
    _rest(w, 0.5)
    assert np.allclose(w.pose_of("perch.cap"), start, atol=0.05)
    assert _gripped(w, "perch.cap")
    assert w.field_state().touching_any("perch.cap") == {"perch.base"}
    # The perch's own Dual Lock hold doesn't hold the cap.
    hold = next(h for h in w._mech.holds if h.name == "perch")
    cap = w._loose["perch.cap"]
    assert not set(hold.geoms) & set(cap.geoms)


@pytest.mark.library
def test_a_push_knocks_the_cap_off_and_the_perch_stays(perch):
    """A sideways push that rises to 3 N lets go of the grip at about 1 N, a small push
    after that slides the cap off, the cap falls to the mat, and the perch's Dual Lock
    holds. No release event is logged for the grip."""
    w = perch
    w.reset(0)
    cap = w._loose["perch.cap"]
    for k in range(30):
        w.data.xfrc_applied[cap.body, 0] = 3.0 * min(1.0, (k + 1) / 10)
        w.step(0.01, {})
        if not _gripped(w, "perch.cap"):
            break
    assert not _gripped(w, "perch.cap")
    assert k < 9  # let go before the push passed 3 N
    w.data.xfrc_applied[cap.body, 0] = 0.02
    _rest(w, 0.3)
    w.data.xfrc_applied[cap.body] = 0.0
    _rest(w, 1.0)
    st = w.field_state()
    assert "mat" in st.touching_any("perch.cap")
    assert "perch.base" not in st.touching_any("perch.cap")
    assert w.state()["owners"]["perch.cap"]["moved_mm"] > 10
    assert next(h for h in w._mech.holds if h.name == "perch").active
    assert not [e for e in w.events() if e["kind"] == "release"]
    w.reset(0)
    assert _gripped(w, "perch.cap")
    assert w.field_state().touching_any("perch.cap") == {"perch.base"}


@pytest.mark.library
def test_a_one_way_grip_lets_go_only_when_pulled_out(ldraw, tmp_path):
    """A grip with ``out`` lets go only when the pull along that direction passes its
    force, as a seed's ring slid onto a bar comes off only toward the bar's free end.
    With ``out`` pointing up, 3 N sideways or down holds the cap, and a pull up lets go
    at about 1 N."""
    import shutil

    from robotbench.physics.field import FieldWorld

    env = tmp_path / "field"
    shutil.copytree(FIELD_2, env)
    text = (env / "physics.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "  - perch.cap\n", "  - {body: perch.cap, grip: {force_n: 1.0, out: [0, -1, 0]}}\n"
    )
    (env / "physics.yaml").write_text(text, encoding="utf-8")
    w = FieldWorld(COMPACT, env, start=(300, 165, 0))
    cap = w._loose["perch.cap"]
    for push in ([3.0, 0, 0], [0, 3.0, 0], [0, 0, -3.0]):
        w.reset(0)
        for k in range(30):
            w.data.xfrc_applied[cap.body, :3] = np.array(push) * min(1.0, (k + 1) / 10)
            w.step(0.01, {})
        w.data.xfrc_applied[cap.body] = 0.0
        assert _gripped(w, "perch.cap"), push
    w.reset(0)
    for k in range(30):
        w.data.xfrc_applied[cap.body, 2] = 3.0 * min(1.0, (k + 1) / 10)
        w.step(0.01, {})
        if not _gripped(w, "perch.cap"):
            break
    w.data.xfrc_applied[cap.body] = 0.0
    assert not _gripped(w, "perch.cap")
    assert k < 9  # let go before the pull passed 3 N


@pytest.mark.library
def test_move_remove_and_carry_the_cap(perch):
    """move_body and remove_body take the cap by name, a move of the perch carries the
    cap, and export_state keeps a removed cap."""
    w = perch
    w.reset(0)
    x, y, h = w.pose_of("perch.cap")
    z = w.data.xpos[w._loose["perch.cap"].body][2]
    w.move_body("perch.cap", (x + 5, y - 4, h + 90))
    assert w.pose_of("perch.cap") == pytest.approx((x + 5, y - 4, h + 90), abs=1e-6)
    assert w.data.xpos[w._loose["perch.cap"].body][2] == pytest.approx(z, abs=1e-9)
    assert w.state()["owners"]["perch.cap"]["moved_mm"] == pytest.approx(0, abs=1e-6)
    _rest(w, 0.3)
    assert w.pose_of("perch.cap") == pytest.approx((x + 5, y - 4, h + 90), abs=0.1)

    w.reset(0)
    px, py, ph = w.pose_of("perch")
    w.move_body("perch", (px + 100, py, ph))
    assert w.pose_of("perch.cap")[:2] == pytest.approx((x + 100, y), abs=1e-6)
    _rest(w, 0.3)
    assert w.field_state().touching_any("perch.cap") == {"perch.base"}

    w.reset(0)
    w.remove_body("perch.cap")
    assert w.removed_bodies() == ["perch.cap"]
    assert "perch.cap" not in w.field_state().bodies
    saved = w.export_state()
    w.reset(0)
    assert "perch.cap" in w.field_state().bodies
    w.import_state(saved)
    assert w.removed_bodies() == ["perch.cap"]
    _rest(w, 0.1)
    assert w.data.xpos[w._loose["perch.cap"].body][2] < -0.5
    w.reset(0)
    assert w.removed_bodies() == []


@pytest.mark.library
def test_a_spinning_cap_dropped_on_the_mat_doesnt_bounce_up(perch):
    """A loose body's frame sits at its center of mass, so its free joint turns it about
    that point. Dropped 200 mm onto the mat spinning at 17 rad/s, the cap bounces under
    20 mm. With its frame at the perch's origin, a spin like this threw a 1.4 g seed back
    up off the mat."""
    w = perch
    w.reset(0)
    cap = w._loose["perch.cap"]
    d = w.data
    assert np.allclose(d.xpos[cap.body], d.xipos[cap.body], atol=1e-9)
    assert np.allclose(w.model.body_ipos[cap.body], 0.0)
    grip = next(h for h in w._mech.holds if h.name == "perch.cap")
    d.eq_active[grip.eq] = 0
    grip.active = False
    x, y, h = w.pose_of("perch.cap")
    w.move_body("perch.cap", (x, y - 120, h))
    d = w.data
    d.qpos[cap.qadr + 2] += 0.2
    d.qvel[cap.dadr : cap.dadr + 6] = [0.5, -0.3, -1.9, 10.0, 12.0, 5.0]
    low = high = None
    for _ in range(150):
        w.step(0.01, {})
        z = float(w.data.xipos[cap.body][2])
        if low is None or z < low:
            low, high = z, z
        high = max(high, z)
    assert high - low < 0.02
    assert "mat" in w.field_state().touching_any("perch.cap")


def _perch_with(tmp_path, entry: str):
    """Test field 2 with the perch cap's loose_bodies entry replaced by ``entry``."""
    import shutil

    from robotbench.physics.field import FieldWorld

    folder = tmp_path / "field"
    shutil.copytree(FIELD_2, folder)
    phys = folder / "physics.yaml"
    text = phys.read_text(encoding="utf-8")
    old = "  - perch.cap\n"
    assert old in text
    phys.write_text(text.replace(old, f"  - {entry}\n"), encoding="utf-8")
    return FieldWorld(COMPACT, folder, start=(300, 165, 0))


def _pivot_gap(w, lb) -> float:
    """How far apart (m) the pivot's points on the loose body and on its model are."""
    m, d = w.model, w.data
    gap = 0.0
    for e in lb.pivot:
        b1, b2 = m.eq_obj1id[e], m.eq_obj2id[e]
        p1 = d.xpos[b1] + d.xmat[b1].reshape(3, 3) @ m.eq_data[e, 0:3]
        p2 = d.xpos[b2] + d.xmat[b2].reshape(3, 3) @ m.eq_data[e, 3:6]
        gap = max(gap, float(np.linalg.norm(p1 - p2)))
    return gap


def _turned(q0, q1) -> float:
    return float(2 * np.degrees(np.arccos(min(1.0, abs(float(q0 @ q1))))))


@pytest.mark.library
def test_a_pivoted_cap_swings_on_its_pin_after_the_grip_lets_go(ldraw, tmp_path):
    """With ``pivot: b3.hole[4]`` the cap hangs from the perch's top beam on a ball joint
    at the hole's center. After a push breaks its grip, a twist turns it on the pin, and
    its pivot point stays within 1 mm of the hole while it doesn't touch the mat.
    remove_body takes the pivot off, and reset puts it back."""
    pytest.importorskip("mujoco")
    w = _perch_with(tmp_path, "{body: perch.cap, pivot: b3.hole[4]}")
    w.reset(0)
    cap = w._loose["perch.cap"]
    assert len(cap.pivot) == 1 and w.data.eq_active[cap.pivot[0]]
    assert _pivot_gap(w, cap) < 1e-6
    for k in range(30):
        w.data.xfrc_applied[cap.body, 0] = 3.0 * min(1.0, (k + 1) / 10)
        w.step(0.01, {})
        if not _gripped(w, "perch.cap"):
            break
    assert not _gripped(w, "perch.cap")
    q0 = w.data.xquat[cap.body].copy()
    w.data.xfrc_applied[cap.body] = 0.0
    w.data.xfrc_applied[cap.body, 5] = 0.002  # a twist about the pin
    gaps = []
    for _ in range(50):
        w.step(0.01, {})
        gaps.append(_pivot_gap(w, cap))
    w.data.xfrc_applied[cap.body] = 0.0
    _rest(w, 1.0)
    gaps.append(_pivot_gap(w, cap))
    assert max(gaps) < 0.001
    assert _turned(q0, w.data.xquat[cap.body]) > 5
    assert "mat" not in w.field_state().touching_any("perch.cap")
    w.remove_body("perch.cap")
    assert not w.data.eq_active[cap.pivot[0]]
    _rest(w, 0.1)
    assert w.data.xpos[cap.body][2] < -0.5
    w.reset(0)
    assert w.data.eq_active[cap.pivot[0]] and _gripped(w, "perch.cap")


@pytest.mark.library
def test_a_hinge_pivot_turns_the_cap_only_about_its_pin(ldraw, tmp_path):
    """With ``pivot: {at: b3.hole[4], axis: hole}`` the cap hangs on a hinge about the
    hole's upright axis, two connects 10 LDU either side of its center. After its grip
    lets go, a twist about the pin turns it, and the same twist about a level axis
    doesn't."""
    pytest.importorskip("mujoco")
    w = _perch_with(tmp_path, "{body: perch.cap, pivot: {at: b3.hole[4], axis: hole}}")
    cap = w._loose["perch.cap"]
    assert len(cap.pivot) == 2
    turned = {}
    for k_axis in (5, 3):  # torque about z, the pin, then about x
        w.reset(0)
        for k in range(30):
            w.data.xfrc_applied[cap.body, 0] = 3.0 * min(1.0, (k + 1) / 10)
            w.step(0.01, {})
            if not _gripped(w, "perch.cap"):
                break
        assert not _gripped(w, "perch.cap")
        q0 = w.data.xquat[cap.body].copy()
        w.data.xfrc_applied[cap.body] = 0.0
        w.data.xfrc_applied[cap.body, k_axis] = 0.002
        gaps = []
        for _ in range(50):
            w.step(0.01, {})
            gaps.append(_pivot_gap(w, cap))
        w.data.xfrc_applied[cap.body] = 0.0
        turned[k_axis] = _turned(q0, w.data.xquat[cap.body])
        assert max(gaps) < 0.001
    assert turned[5] > 5
    assert turned[3] < 1


@pytest.mark.library
def test_a_grip_holds_on_to_the_part_its_on_names(ldraw, tmp_path):
    """A grip's ``on`` names the part whose body it holds the loose body to. A part of the
    loose body itself, or one that isn't in the model, is refused."""
    pytest.importorskip("mujoco")
    w = _perch_with(tmp_path, "{body: perch.cap, grip: {on: b2}}")
    o = next(o for o in w._owners if o.name == "perch")
    grip = next(h for h in w._mech.holds if h.name == "perch.cap")
    assert grip.on == o.bodies[o.mech.group_of[("b2", "main")]]
    with pytest.raises(ValueError, match="holds on to 'cap'"):
        _perch_with(tmp_path / "b", "{body: perch.cap, grip: {on: cap}}")
    with pytest.raises(ValueError, match="holds on to 'b9'"):
        _perch_with(tmp_path / "c", "{body: perch.cap, grip: {on: b9}}")


@pytest.mark.library
def test_a_pivot_on_the_loose_body_itself_is_refused(ldraw, tmp_path):
    pytest.importorskip("mujoco")
    with pytest.raises(ValueError, match="is part of the loose body"):
        _perch_with(tmp_path, "{body: perch.cap, pivot: cap.hole[5]}")
    with pytest.raises(ValueError, match="names part 'b9'"):
        _perch_with(tmp_path / "b", "{body: perch.cap, pivot: b9.hole[1]}")


# --- BIOGLOW ----------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def bioglow(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(COMPACT, _bioglow_with_pending(), start=(250, 200, 45))


@pytest.mark.slow
@pytest.mark.library
def test_bioglow_loose_bodies_touch_their_model_at_reset(bioglow):
    """Every loose body touches its own model and nothing else, stays put at rest, and
    the untouched field still scores only the start."""
    from robotbench.environment.scoring import score, summary

    w = bioglow
    w.reset(0)
    names = w.loose_bodies()
    assert names == [
        "m01.crew",
        "m02.seed-1",
        "m02.seed-2",
        "m02.seed-3",
        "m03.rock-top",
        "m04.leaf-1",
        "m04.leaf-2",
        "m04.katydid",
        "m06.ant-figure",
        "tree.seed",
        "tree.platform-gear",
        "tree.vine",
        "m11.door-tools",
        "m11.seed",
        "m12.support-tie",
        "m13.leaves-1",
        "m13.leaves-2",
        "m13.leaves-3",
        "m13.leaves-4",
    ]
    st = w.field_state()
    for name in names:
        model = name.split(".", 1)[0]
        touching = st.touching_any(name)
        assert touching, name
        assert all(t.split(".", 1)[0] == model for t in touching), (name, touching)
        assert st.bodies[name].kind == "piece"
    assert st.touching_any("m02.seed-1") == {"m02.stalk"}
    start = {n: np.array(w.pose_of(n)) for n in names}
    _rest(w, 1.0)
    for n in names:
        assert np.allclose(w.pose_of(n), start[n], atol=0.1), n
    out = summary(score(w.field.env, w.field_state(), w.field_events()))
    assert out["missions"] == UNTOUCHED


@pytest.mark.slow
@pytest.mark.library
def test_bioglow_move_and_remove_the_katydid(bioglow):
    """The referee setup moves m04.katydid by name, and a match hands it to the referee
    with remove_body."""
    w = bioglow
    w.reset(0)
    x, y, h = w.pose_of("m04.katydid")
    w.move_body("m04.katydid", (x + 3, y - 2, h + 180))
    nx, ny, nh = w.pose_of("m04.katydid")
    assert (nx, ny) == pytest.approx((x + 3, y - 2), abs=1e-6)
    assert (nh - h) % 360 == pytest.approx(180, abs=1e-6)
    assert w.state()["owners"]["m04.katydid"]["moved_mm"] == pytest.approx(0, abs=1e-6)
    w.remove_body("m04.katydid")
    st = w.field_state()
    assert "m04.katydid" not in st.bodies
    assert "m04.leaf-1" in st.bodies
    w.reset(0)
    assert "m04.katydid" in w.field_state().bodies


DRIVE = """from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.{right})
    motor_pair.move(motor_pair.PAIR_1, 0, velocity={speed})
    await runloop.sleep_ms({ms})
    motor_pair.stop(motor_pair.PAIR_1)
runloop.run(main())
"""


def _drive(world, right: str, speed: int, ms: int) -> None:
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    hub = VirtualHub(world.asm, world, world.env)
    run_program(DRIVE.format(right=right, speed=speed, ms=ms), hub, seconds=ms / 1000, settle=0)


@pytest.mark.slow
@pytest.mark.library
def test_bioglow_robot_knocks_an_m02_seed_off_the_stalk(bioglow):
    """The compact robot drives east along the stalk's south side. Its wheel knocks seed 1
    off its grip, the seed drops to the mat clear of the stalk, M02 scores 10, and the M02
    model stays on its Dual Lock."""
    from robotbench.environment.scoring import score, summary

    w = bioglow
    w.reset(0, start=(480, 452, 90))
    _drive(w, "B", 200, 2500)
    _rest(w, 1.0)
    st = w.field_state()
    assert not _gripped(w, "m02.seed-1")
    assert st.touching_any("m02.seed-1") == {"mat"}
    assert _gripped(w, "m02.seed-2") and _gripped(w, "m02.seed-3")
    assert next(h for h in w._mech.holds if h.name == "m02").active
    hits = [e for e in w.events(flush=True) if e["kind"] == "contact"]
    assert any(e["bodies"][1] == "m02.seed-1" for e in hits)
    assert summary(score(w.field.env, st, w.field_events()))["missions"]["M02"] == 10


@pytest.mark.slow
@pytest.mark.library
def test_m01_push_bar_folds_the_linkage_and_scores(ldraw, tmp_path, monkeypatch):
    """The studio's "M01 push bar" start position on the BIOGLOW starting project: the
    Advanced Driving Base with the push bar drives east at 300 deg/s. The bar pushes the
    red sled, the axles fold and the drone rises, and M01 stays on its Dual Lock. Before
    physics.yaml gave M01 its hinges, the bar pulled the whole model loose at 1.1 s."""
    pytest.importorskip("mujoco")
    from robotbench.parts.catalog import default_catalog
    from robotbench.physics.field import FieldWorld
    from robotbench.studio import field, live, project

    monkeypatch.setattr(project, "_recent_file", lambda: tmp_path / "recent.json")
    proj = project.new_project(tmp_path, "BIOGLOW 2026-27", "bioglow")
    root = proj.root
    env = proj.environment()
    docks = field.project_docks(proj.settings, env)
    pos = next(r for r in project.read_positions(root) if r["name"] == "M01 push bar")
    att = live.attachment_key(pos.get("attachments"))
    rob = live.load_robot(proj.robot, default_catalog(), None, att, root)
    fe = field.physics_environment(field.physics_folder(env), docks)
    w = FieldWorld(rob.mech, fe)
    ref = field.reference(rob.asm, rob.mech)
    start = field.start_from_mat(pos["x"], pos["y"], pos["heading"], ref)
    w.reset(1, start=w.origin_pose(start.x, start.y, start.heading))
    before = w.part_poses()
    _drive(w, "E", 300, 3000)
    after = w.part_poses()
    events = w.events(flush=True)
    assert not [e for e in events if e["kind"] == "release" and e["model"] == "m01"]
    assert next(h for h in w._mech.holds if h.name == "m01").active
    assert any(e["kind"] == "contact" and e["model"] == "m01" for e in events)
    # Part poses are in LDU and LDraw axes: x runs along the mat and -y is up.
    sled = (after["m01/p3032_1"] - before["m01/p3032_1"])[:3, 3] * 0.4
    drone = (after["m01/p3020_1"] - before["m01/p3020_1"])[:3, 3] * 0.4
    plate = (after["m01/p11213_1"] - before["m01/p11213_1"])[:3, 3] * 0.4
    assert sled[0] > 100
    assert -drone[1] > 20
    assert np.linalg.norm(plate) < 1.0
    # The drone is off the mat, so M01 scores once the robot backs off the marker, as the
    # handout route does: M01 doesn't score while equipment touches it.
    _drive(w, "E", -300, 400)
    from robotbench.environment.load import load
    from robotbench.environment.scoring import score, summary

    loaded = load(field.physics_folder(env))
    result = summary(score(loaded.env, w.field_state(), w.field_events()))
    assert result["missions"]["M01"] == 20


@pytest.mark.library
def test_field_model_cache_gives_the_same_pieces(ldraw, tmp_path, monkeypatch):
    """A second lookup reads the entry, gives the same MJCF pieces, outlines and footprint,
    and puts the root pose in. ROBOTBENCH_NO_CACHE builds without an entry."""
    from robotbench.physics import field, fieldcache, world
    from robotbench.physics.world import BuildOptions, Realism
    from robotbench.tdl.cache import load_analyzed

    monkeypatch.setattr(fieldcache, "_folder", lambda: tmp_path)
    path = FIELD_2 / "models" / "perch.tdl.yaml"
    asm, mech = load_analyzed(path)
    key = fieldcache.model_key(asm)
    assert key is not None and key == fieldcache.model_key(asm, path)
    opts = BuildOptions(prefix="m0_", free=True, root_pos="0.1 0.2 0", hulls=True, named=True)
    first = fieldcache.mechanism_xml(asm, mech, Realism(), opts, key)
    low = fieldcache.footprint(asm, mech, key)
    assert np.allclose(low, field._footprint(asm, mech))
    assert len(list(tmp_path.glob("*.pkl"))) == 2
    built = []
    real_build = world.mechanism_xml

    def counted(*a, **k):
        built.append(1)
        return real_build(*a, **k)

    monkeypatch.setattr(world, "mechanism_xml", counted)
    again = fieldcache.mechanism_xml(asm, mech, Realism(), opts, key)
    assert not built
    assert again.body == first.body and again.assets == first.assets
    assert again is not first and again.names["hull_geoms"] == first.names["hull_geoms"]
    assert set(again.names["outline"]) == set(first.names["outline"])
    assert any('pos="0.1 0.2 0"' in line for line in again.body)
    moved = fieldcache.mechanism_xml(
        asm, mech, Realism(), BuildOptions(**{**opts.__dict__, "root_pos": "0.5 0 0"}), key
    )
    assert not built and any('pos="0.5 0 0"' in line for line in moved.body)
    monkeypatch.setenv("ROBOTBENCH_NO_CACHE", "1")
    assert fieldcache.model_key(asm) is None
    fieldcache.mechanism_xml(asm, mech, Realism(), opts, None)
    assert built and len(list(tmp_path.glob("*.pkl"))) == 2
