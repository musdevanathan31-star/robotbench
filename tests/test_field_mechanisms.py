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
    # The ant and its figure ride the sled; the leaf fragments stay in the nest. The sled
    # turns the cams that lift the leaves (book 06, step 69.7), so it takes a steady push.
    reading = _push(w, "m06.ant", 1.0, seconds=3.0)
    st = w.field_state()
    assert 46 < reading < 50  # stopped at the end of its 48 mm travel
    for name in ("m06.ant", "m06.ant-figure"):
        b = st.bodies[name]
        assert math.dist(b.position, b.start_position) == pytest.approx(reading, abs=2)
    for i in range(1, 5):
        b = st.bodies[f"m06.fragment-{i}"]
        assert math.dist(b.position[:2], b.start_position[:2]) < 2
    assert _missions(w)["M06"] == 40
    w.reset(0)
    assert _missions(w)["M06"] == 0


@pytest.mark.slow
@pytest.mark.library
def test_m06_rack_turns_the_cam_shaft(bioglow):
    """The 1 x 4 brick rack under the sled turns the 20-tooth gear, and the 28-tooth gear on
    that axle turns the cam shaft's 12-tooth gear (book 06, steps 26 to 38). A 20-tooth gear
    has a 10 mm pitch radius, so it turns 180 / (pi * 10) = 5.73 degrees per mm of rack, and
    the cam shaft 28 / 12 times that, 13.4 degrees per mm. The leaf fragments ride the cams
    on their slides and don't change the ratio."""
    import numpy as np

    w = bioglow
    w.reset(0)
    o = next(o for o in w._owners if o.name == "m06")
    cam = o.bodies[o.mech.group_of[("axle_6_1", "main")]]
    last = w.data.xmat[cam].reshape(3, 3).copy()
    turned = 0.0
    _qadr, dadr, _q0, scale, _mid = w._mech.joints["m06.ant"]
    for _ in range(20):
        w.data.qfrc_applied[:] = 0
        w.data.qfrc_applied[dadr] = 1.0 * (1 if scale > 0 else -1)
        w.step(0.1, {})
        r = w.data.xmat[cam].reshape(3, 3).copy()
        cos = (np.trace(last.T @ r) - 1) / 2
        turned += math.degrees(math.acos(max(-1.0, min(1.0, cos))))
        last = r
    w.data.qfrc_applied[:] = 0
    travel = w.field_state().joints["m06.ant"]
    assert travel > 20
    assert turned / travel == pytest.approx(13.4, rel=0.05)
    w.reset(0)


@pytest.mark.slow
@pytest.mark.library
def test_m05_root_extends_and_its_links_stay_put(bioglow):
    """The trunk extension (p32271_2) rests on a 3L axle connector and the claw lever
    (p32316_3) rests on a pin in the root (book 05, steps 8 and 26). FieldWorld welds each
    to the part it rides on, so neither droops and the root swings out on its own."""
    import numpy as np

    w = bioglow
    w.reset(0)
    o = next(o for o in w._owners if o.name == "m05")

    def at(part):
        return w.data.xpos[o.bodies[o.mech.group_of[(part, "main")]]].copy()

    trunk0, claw0, root0 = at("p32271_2"), at("p32316_3"), at("p32524_1")
    w.step(1.0, {})
    assert _missions(w)["M05"] == 0
    assert np.linalg.norm(at("p32271_2") - trunk0) < 1e-3
    assert np.linalg.norm(at("p32316_3") - claw0) < 1e-3
    reading = _push(w, "m05.root", 0.03)
    assert reading > 85
    assert _missions(w)["M05"] == 20
    assert np.linalg.norm(at("p32271_2") - trunk0) < 1e-3  # the trunk extension stays
    # The claw lever turns with the root: its distance from the root's body stays the same.
    claw_root = np.linalg.norm(claw0 - root0)
    assert np.linalg.norm(at("p32316_3") - at("p32524_1")) == pytest.approx(claw_root, abs=1e-3)


@pytest.mark.slow
@pytest.mark.library
def test_tree_camera_trap_deploys_onto_its_stop(bioglow):
    """The camera trap turns on a free tan pin (book 07, step 5). It stays set untouched,
    and a small push tips it over onto the curved brick 56 degrees on, which scores."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert abs(w.field_state().joints["tree.camera-trap"]) < 1
    assert _missions(w)["M09"] == 0
    reading = _push(w, "tree.camera-trap", 0.05)
    assert 50 < reading < 62  # held by the stop, not spun round
    w.step(1.0, {})
    assert 50 < w.field_state().joints["tree.camera-trap"] < 62
    assert _missions(w)["M09"] == 10


@pytest.mark.slow
@pytest.mark.library
def test_tree_platform_slides_up_the_trunk(bioglow):
    """The research platform's collar slides up the trunk (book 07, steps 74 and 75). A
    2 N lift takes it to the top of its 60 mm travel, where it stays after the lift
    stops, and M09 scores the raised platform."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert abs(w.field_state().joints["tree.platform"]) < 2
    assert _missions(w)["M09"] == 0
    assert _push(w, "tree.platform", 2.0) > 57
    w.step(1.0, {})
    assert w.field_state().joints["tree.platform"] > 57
    # The collar's arm passes the camera trap on its way up and can tip it too.
    assert _missions(w)["M09"] >= 10


@pytest.mark.slow
@pytest.mark.library
def test_tree_vine_drops_to_the_mat_when_lifted(bioglow):
    """The vine hangs on a free pin in the far hole of a lime 5L liftarm, which turns on
    its own free pin at the root (book 07, steps 76.2 and 91), and its ball end hooks
    over a branch (step 92). It stays hooked untouched, and a 2.5 N lift lets go of the
    grip, so it swings down about its pin to the mat."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert _missions(w)["M08"] == 0
    o = next(o for o in w._owners if "tree.vine" in o.names.get("detached", {}))
    body = w.model.body(o.names["detached"]["tree.vine"]["body"]).id
    hold = next(k for k, h in enumerate(w._mech.holds) if h.name == "tree.vine")
    # The vine turns only about its pin, so it can't twist onto the flower or the root
    # slab, and its capsule shapes let it slide past the platform's east edge.
    for _ in range(50):
        if not w._mech._state["active"][hold]:
            break
        w.data.xfrc_applied[:] = 0
        w.data.xfrc_applied[body, 2] = 2.5
        w.step(0.01, {})
    w.data.xfrc_applied[:] = 0
    assert not w._mech._state["active"][hold]
    w.step(2.0, {})
    assert w.field_state().touching("tree.vine", "mat")
    assert _missions(w)["M08"] == 30
    # The 5L lies flat on the mat to the south of its root pin (steps 91 and 92), not
    # swung over the top onto the root slab.
    assert w.field_state().joints["tree.vine-arm"] < -45


@pytest.mark.slow
@pytest.mark.library
def test_m15_hatch_opens_onto_the_mat(bioglow):
    """The compost hatch swings down until it rests on the mat, 81 degrees from closed,
    and that scores "completely opened, touching the mat". M15 starts on the farm dock,
    whose environmental bonus is the hatch, so the bonus scores with it."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert _missions(w)["M15"] == 0
    reading = _push(w, "m15.hatch", 0.05, seconds=1.5)
    assert 75 < reading < 90
    assert w.field_state().touching("m15.hatch", "mat")
    assert w.field_state().docks["farm"] == "m15"
    assert _missions(w)["M15"] == 20


@pytest.mark.slow
@pytest.mark.library
def test_m15_hatch_crossbar_pins_stay_in_the_hatch(bioglow):
    """The pins and round joiners on the hatch's bottom crossbar sit in holes of the hatch
    at both ends (book 13, steps 24 to 27), so they ride with it as it opens. M15's model
    has no joint to the part the dock holds, and these pins used to hinge on the hatch and
    swing 27 to 35 degrees, one coming to rest on the building 24.6 mm from its place."""
    import numpy as np

    w = bioglow
    w.reset(0)
    o = next(o for o in w._owners if o.name == "m15")

    def body(part):
        return o.bodies[o.mech.group_of[(part, "main")]]

    hatch, pin = body("m15/p32249_1"), body("m15/p32002_2")

    def local():
        r = w.data.xmat[hatch].reshape(3, 3)
        return r.T @ (w.data.xpos[pin] - w.data.xpos[hatch])

    w.step(0.5, {})
    before = local()
    assert _push(w, "m15.hatch", 0.05, seconds=1.5) > 75
    assert np.linalg.norm(local() - before) * 1000 < 1.0


@pytest.mark.slow
@pytest.mark.library
def test_m11_root_cover_rests_closed_and_opens_onto_the_mat(bioglow):
    """The root cover rests closed against the base (book 09, step 39.1) and swings down
    onto the mat when pushed, which scores M11."""
    w = bioglow
    w.reset(0)
    w.step(2.0, {})
    assert abs(w.field_state().joints["m11.root-cover"]) < 2
    assert _missions(w)["M11"] == 0
    _push(w, "m11.root-cover", 0.01, seconds=1.5)
    w.step(1.0, {})
    assert w.field_state().joints["m11.root-cover"] > 80
    assert w.field_state().touching("m11.root-cover", "mat")
    # The shovel and its clip on the door's inside face swing open with it.
    assert w.field_state().touching_any("m11.door-tools") == {"m11.root-cover"}
    assert _missions(w)["M11"] == 20


@pytest.mark.slow
@pytest.mark.library
def test_m12_support_tie_hangs_on_the_tree_until_pulled(bioglow):
    """The support tie is a ring on a chain hung on the tree (book 10, step 22). It
    stays there untouched, and a pull that passes its grip frees it."""
    import math

    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    st = w.field_state()
    tie = st.bodies["m12.support-tie"]
    assert math.dist(tie.position, tie.start_position) < 1
    assert "m12.tree" in st.touching_any("m12.support-tie")
    o = next(o for o in w._owners if "m12.support-tie" in o.names.get("detached", {}))
    body = w.model.body(o.names["detached"]["m12.support-tie"]["body"]).id
    hold = next(k for k, h in enumerate(w._mech.holds) if h.name == "m12.support-tie")
    for _ in range(50):
        if not w._mech._state["active"][hold]:
            break
        w.data.xfrc_applied[:] = 0
        w.data.xfrc_applied[body, 2] = 2.0
        w.step(0.01, {})
    w.data.xfrc_applied[:] = 0
    assert not w._mech._state["active"][hold]
    # Let go, it rests where it was hung; the robot has to carry it to the post.
    w.step(1.0, {})
    assert not w._mech._state["active"][hold]
    assert _missions(w)["M12"] == 0


@pytest.mark.slow
@pytest.mark.library
def test_m15_canopy_raises_to_its_stop(bioglow):
    """The nesting canopy rests closed on the building and, lifted, stays raised just past
    upright (book 13, step 71) instead of flipping over."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert abs(w.field_state().joints["m15.canopy"]) < 2
    assert _push(w, "m15.canopy", 0.05) < 100
    w.step(1.0, {})
    assert 85 < w.field_state().joints["m15.canopy"] < 100
    assert _missions(w)["M15"] >= 10


@pytest.mark.slow
@pytest.mark.library
def test_m03_rock_body_follows_the_platform(bioglow):
    """m03.rock is the rotating platform and what it carries (book 03, steps 8 to 15),
    without the four-bar links or the base. Stood upright it is far from its start, and
    let go it falls back to within the 10 mm the bonus allows."""
    import math

    w = bioglow
    w.reset(0)

    def rock_moved():
        b = w.field_state().bodies["m03.rock"]
        return math.dist(b.position, b.start_position)

    # Stood upright by the lever (_push reads the joint before the rock can fall back).
    assert _push(w, "m03.platform", 0.3, seconds=2.0) > 80
    assert rock_moved() > 30
    w.data.qfrc_applied[:] = 0
    w.step(1.0, {})
    assert rock_moved() < 10


@pytest.mark.slow
@pytest.mark.library
def test_m12_cane_raises_from_the_mat_to_the_tree(bioglow):
    """The cane starts lying on the mat and scores only raised all the way onto the
    trunk (rulebook: "The cane is completely raised, touching the tree")."""
    w = bioglow
    w.reset(0)
    w.step(2.0, {})
    assert abs(w.field_state().joints["m12.cane"]) < 3
    assert _missions(w)["M12"] == 0
    _push(w, "m12.cane", 0.03, seconds=1.5)
    w.step(1.0, {})
    assert w.field_state().joints["m12.cane"] > 105
    assert _missions(w)["M12"] == 20


@pytest.mark.slow
@pytest.mark.library
def test_m15_skylight_slides_in(bioglow):
    """The garden skylight starts pulled out the back and slides in on its rails (book
    13, steps 41 to 52). A push takes it all the way in, where it stays, and scores."""
    w = bioglow
    w.reset(0)
    w.step(1.0, {})
    assert abs(w.field_state().joints["m15.skylight"]) < 1
    assert _missions(w)["M15"] == 0
    assert _push(w, "m15.skylight", 0.5) > 28
    w.step(1.0, {})
    assert w.field_state().joints["m15.skylight"] > 28
    assert _missions(w)["M15"] >= 10


@pytest.mark.slow
@pytest.mark.library
def test_m13_insert_slides_down_and_raises_the_trees(bioglow):
    """Pushing a handle lowers the insert between its guides (book 11, steps 34 to 36),
    and the young trees, leaning on the rectangle's end frames, stand up. A full push
    raises beam_7_5 past 25 degrees, and half a push doesn't. The left pair is built
    mirrored, so its pins turn the other way, and the angles are compared by size."""
    import math

    w = bioglow
    o = next(o for o in w._owners if o.name == "m13")
    m = w.model
    trees = ["beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8"]
    adr = {t: int(m.jnt_qposadr[m.joint(o.names["joints"][o.mech.group_of[(t, "main")]]).id])
           for t in trees}

    def angles():
        return {t: math.degrees(w.data.qpos[a] - m.qpos0[a]) for t, a in adr.items()}

    def push_to(mm):
        _qadr, dadr, _q0, scale, _mid = w._mech.joints["m13.insert"]
        for _ in range(300):
            if w.field_state().joints["m13.insert"] >= mm:
                break
            w.data.qfrc_applied[:] = 0
            w.data.qfrc_applied[dadr] = 1.5 * (1 if scale > 0 else -1)
            w.step(0.01, {})
        w.data.qfrc_applied[:] = 0
        w.step(2.0, {})

    w.reset(0)
    w.step(3.0, {})
    assert all(abs(a) < 4 for a in angles().values())
    push_to(8)
    assert 6 < w.field_state().joints["m13.insert"] < 10
    assert w.field_state().joints["m13.young-trees"] < 25
    w.reset(0)
    push_to(16)
    assert w.field_state().joints["m13.insert"] > 15
    assert all(abs(a) > 20 for a in angles().values())
    assert w.field_state().joints["m13.young-trees"] > 25


@pytest.mark.slow
@pytest.mark.library
def test_m07_trap_rests_on_its_base_and_a_pull_flips_it_north(bioglow):
    """The web trap's 15L slides under the web base (book 06, steps 87 to 90), and the
    trap starts rotated up toward the handles as far as it goes, resting on the base
    (step 91). The 15L rests on beam_5_1 and leans handle-down, as in the step 91
    picture. Untouched, nothing moves. Pulling the handles 3 N drags the trap's pivot
    along until its feet catch on the base's L-shaped liftarms, which turn the trap up;
    let go, it falls north onto the far side and the mycelium is completely extended."""
    import numpy as np

    w = bioglow
    m = w.model
    w.reset(0)
    w.step(2.0, {})
    st = w.field_state()
    assert abs(st.joints["m07.lever"]) < 2
    assert st.joints["m07.lever.tilt"] > 0
    assert -10 < st.joints["m07.mycelium"] < 2
    assert _missions(w)["M07"] == 0
    o = next(o for o in w._owners if ("beam_15_1", "main") in o.mech.group_of)
    lever = o.bodies[o.mech.group_of[("beam_15_1", "main")]]
    _qadr, dadr, _q0, scale, _mid = w._mech.joints["m07.lever"]
    jid = next(j for j in range(m.njnt) if m.jnt_dofadr[j] == dadr)
    for _ in range(300):
        d = w.data
        pull = d.xmat[lever].reshape(3, 3) @ (m.jnt_axis[jid] * (1 if scale > 0 else -1))
        d.xfrc_applied[:] = 0
        d.xfrc_applied[lever, :3] = 3.0 * pull / np.linalg.norm(pull)
        w.step(0.005, {})
    assert w.field_state().joints["m07.mycelium"] > 30
    w.data.xfrc_applied[:] = 0
    w.step(2.0, {})
    assert w.field_state().joints["m07.mycelium"] > 120
    assert _missions(w)["M07"] == 20


@pytest.mark.slow
@pytest.mark.library
def test_tree_platform_raised_tips_the_seed_off(bioglow):
    """The platform's collar reaching the top of its travel lifts the red lever, which
    tips the branch holding the seed (book 07, steps 24 and 25), so the seed drops off the
    tree. Untouched, the seed stays on the tree."""
    w = bioglow
    w.reset(0)
    w.step(2.0, {})
    st = w.field_state()
    assert "tree.trunk" in st.touching_any("tree.seed")
    assert "tree.trunk" in st.touching_any("tree.platform-gear")
    gear_z = st.bodies["tree.platform-gear"].position[2]
    assert _missions(w)["M09"] == 0
    _push(w, "tree.platform", 3.0, seconds=3.0)
    st = w.field_state()
    assert st.joints["tree.platform"] > 57
    assert not st.touching("tree.seed", "tree.trunk")
    assert _missions(w)["M09"] >= 20
    # The researchers' gear rides up with the platform.
    assert "tree.trunk" in st.touching_any("tree.platform-gear")
    assert st.bodies["tree.platform-gear"].position[2] - gear_z > 55


@pytest.mark.slow
@pytest.mark.library
def test_m03_flipping_the_rock_over_and_back_scores_30(bioglow):
    """The research flag is its own L-shaped liftarm on a free pin (book 03, step 5), apart
    from the four-bar that turns the rock, and it starts raised. As in the book (step 47),
    the red levers stand the rock upright, a push on its top tips it over, and the
    platform knocks the flag flat. Stood up again and pushed back, the rock returns to its
    start with the flag still flat, so the flag and the bonus score 30 together (rulebook:
    flip the rock and place it back the way you found it)."""
    import math

    import numpy as np

    w = bioglow
    m = w.model
    qadr, dadr, q0, scale, _mid = w._mech.joints["m03.platform"]
    sign = 1 if scale > 0 else -1
    rock = m.body(next(o for o in w._owners if o.name == "m03").names["bodies"][11]).id

    def stand_up():
        # Turn the lever to 97 degrees with a soft hold, then let go.
        for _ in range(300):
            q = (w.data.qpos[qadr] - q0) * scale
            qd = w.data.qvel[dadr] * scale
            tau = 0.15 * math.radians(97 - q) - 0.003 * math.radians(qd)
            w.data.qfrc_applied[:] = 0
            w.data.qfrc_applied[dadr] = tau * sign
            w.step(0.005, {})
        w.data.qfrc_applied[:] = 0

    def push_top(dx, dy):
        # 0.3 N on the highest point of the rock, level, for 2 s.
        geoms = [i for i in range(m.ngeom) if m.geom_bodyid[i] == rock]
        top = max(geoms, key=lambda i: w.data.geom_xpos[i][2])
        f = np.array([dx, dy, 0.0]) * 0.3
        for _ in range(400):
            d = w.data
            d.xfrc_applied[:] = 0
            d.xfrc_applied[rock, :3] = f
            d.xfrc_applied[rock, 3:] = np.cross(d.geom_xpos[top] - d.xipos[rock], f)
            w.step(0.005, {})
        w.data.xfrc_applied[:] = 0
        w.step(1.0, {})

    w.reset(0)
    w.step(1.0, {})
    assert abs(w.field_state().joints["m03.flag"]) < 10
    assert _missions(w)["M03"] == 0
    stand_up()
    assert 90 < w.field_state().joints["m03.platform"] < 105
    push_top(0.7, -0.7)
    st = w.field_state()
    assert st.joints["m03.platform"] < 30
    assert st.joints["m03.flag"] > 80
    # The frog, dish, plants and flower on top of the rock turn over with it.
    assert "m03.rock" in st.touching_any("m03.rock-top")
    assert _missions(w)["M03"] == 20
    stand_up()
    push_top(0.0, 1.0)
    st = w.field_state()
    assert abs(st.joints["m03.platform"]) < 5
    assert st.joints["m03.flag"] > 80
    assert st.touching_any("m03.rock-top") == {"m03.rock"}
    assert _missions(w)["M03"] == 30


@pytest.mark.slow
@pytest.mark.library
def test_m01_drone_lifts_and_the_linkage_turns_on_the_chair(bioglow):
    """The sled, drone and four axles hinge on free pins (book 01, steps 4.2, 15.2 and
    28.2), and the chair's top spins freely on its base (step 33.3). A push east on the
    sled lifts the drone off the mat, and a push north then swings the linkage round the
    chair, which the scan marker needs to reach the survey area. The crew on the chair
    stays on it."""
    import numpy as np

    w = bioglow
    o = next(o for o in w._owners if o.name == "m01")
    sled = o.bodies[o.mech.group_of[("p3032_1", "main")]]

    def push(force, seconds):
        for _ in range(round(seconds / 0.005)):
            w.data.xfrc_applied[:] = 0
            w.data.xfrc_applied[sled, :3] = force
            w.step(0.005, {})
        w.data.xfrc_applied[:] = 0

    w.reset(0)
    w.step(1.0, {})
    st = w.field_state()
    assert _missions(w)["M01"] == 0
    crew_z = st.bodies["m01.crew"].position[2]
    push(np.array([1.3, 0.0, 0.0]), 2.0)
    st = w.field_state()
    assert st.bodies["m01.drone"].position[2] > 100
    assert _missions(w)["M01"] >= 20
    y0 = st.bodies["m01.scan-marker"].position[1]
    # The linkage falls asleep at rest after the first push, and MuJoCo only wakes it
    # 1.4 s into the second.
    push(np.array([0.0, 1.0, 0.0]), 2.0)
    st = w.field_state()
    assert st.bodies["m01.scan-marker"].position[1] - y0 > 100
    assert next(h for h in w._mech.holds if h.name == "m01").active
    assert abs(st.bodies["m01.crew"].position[2] - crew_z) < 5


@pytest.mark.slow
@pytest.mark.library
def test_m14_station_holds_a_seed_on_its_bars_over_an_open_floor(bioglow):
    """Eight bars hang on free pins inside the replantation station (book 12, steps 18 to
    20), and a seed dropped in is contained in the station. The station stands on an
    11x15 frame whose opening is clear down to the mat, so a seed that gets past the bars
    can touch the mat for the bonus: no collision shape of the frame covers the middle of
    the station."""
    import numpy as np

    w = bioglow
    w.reset(0)
    w.step(0.5, {})
    station = w.field_state().bodies["m14.station"].position
    name = "m11.seed"
    x, y, h = w.pose_of(name)
    b = w.field_state().bodies[name]
    off = (b.position[0] - x, b.position[1] - y)
    w._mech.release(next(k for k in w._mech.holds if k.name == name), "test")
    w.move_body(name, (station[0] - off[0], station[1] - off[1], h), start=False)
    w.step(1.5, {})
    assert "m14.station" in w.field_state().touching_any(name)
    assert _missions(w)["M14"] >= 5
    m, d = w.model, w.data
    o = next(o for o in w._owners if o.name == "m14")
    frame = o.mech.group_of[("frame_11x15_1", "main")]
    shapes = [gn for g, gn in o.names["hull_geoms"] if g == frame]
    assert shapes
    point = np.array([station[0], station[1], 4.0]) / 1000
    for g, gn in o.names["hull_geoms"]:
        if g != frame:
            continue
        gid = m.geom(gn).id
        mid = m.geom_dataid[gid]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a : a + n] @ d.geom_xmat[gid].reshape(3, 3).T + d.geom_xpos[gid]
        lo, hi = v.min(0), v.max(0)
        assert not (np.all(point >= lo) and np.all(point <= hi)), gn


@pytest.mark.slow
@pytest.mark.library
def test_m10_spider_web_hangs_on_its_pin(bioglow):
    """The spider's web is six 9L liftarms pinned to each other, hung from the habitat's
    frame on a free tan pin (book 08, steps 9.1 to 9.8). M10 reads the web, so a bump
    that moves it counts against the habitat. Untouched it stays put and scores."""
    w = bioglow
    m = w.model
    o = next(o for o in w._owners if o.name == "m10-spider")
    web = o.bodies[o.mech.group_of[("beam_9_1", "main")]]
    assert web != o.root
    assert m.body_jntnum[web] == 1
    w.reset(0)
    w.step(2.0, {})
    st = w.field_state()
    assert st.bodies["m10-spider.habitat"].kind != "piece"
    assert _missions(w)["M10"] == 20


@pytest.mark.slow
@pytest.mark.library
def test_m13_four_young_trees_rest_alike_and_rise_together(bioglow):
    """The M13 model is built 180-degree symmetric (book 11, steps 22 and 28 to 31): the
    four young trees turn on free pins and rest on the end frames at the same angle, and
    pushing the insert down raises all four. The leaf plates on each tree's cloud plate
    turn with it."""
    import numpy as np

    w = bioglow
    o = next(o for o in w._owners if o.name == "m13")
    m = w.model
    for n in range(1, 5):
        rests = m.body(o.names["detached"][f"m13.leaves-{n}"]["rests_on_body"]).id
        parts = [p for g, b in o.bodies.items() if b == rests for p, _ in o.mech.bodies[g]]
        assert any(p.startswith("p35470") for p in parts)
    trees = ("beam_7_5", "beam_7_6", "beam_7_7", "beam_7_8")

    def elevation():
        poses = w.part_poses()
        out = []
        for t in trees:
            z = poses[f"m13/{t}"][:3, 2]
            out.append(np.degrees(np.arcsin(abs(z[1]) / np.linalg.norm(z))))
        return np.array(out)

    w.reset(0)
    w.step(2.0, {})
    rest = elevation()
    assert np.ptp(rest) < 2
    assert 15 < rest.mean() < 30
    _push(w, "m13.insert", 1.0, seconds=1.0)
    raised = elevation()
    assert (raised > rest + 25).all()
    assert w.field_state().joints["m13.young-trees"] > 25


@pytest.mark.slow
@pytest.mark.library
def test_m04_referee_setup_trades_recesses_and_keeps_pieces_in_the_nest(bioglow):
    """Update 01 puts the katydid and the two leaves in the nest's three recesses in a
    random order. The referee setup trades their recesses, turning each piece to its new
    recess, so every piece still sits in the nest and M04 scores nothing before the
    match. Before, each piece moved up to 40 mm around the whole model's pose and fell
    off the nest."""
    from types import SimpleNamespace

    from robotbench.environment.load import load
    from robotbench.studio.matchrun import MatchRun

    w = bioglow
    mr = SimpleNamespace(env=load(BIOGLOW).env, notes=[], body_label=lambda n: n)
    mr._seats = MatchRun._seats.__get__(mr)
    traded = 0
    for seed in range(6):
        w.reset(0)
        mr.seed, mr.notes = seed, []
        MatchRun._referee_setup(mr, w)
        traded += sum("went to" in n for n in mr.notes)
        w.step(2.0, {})
        st = w.field_state()
        for b in ("m04.leaf-1", "m04.leaf-2", "m04.katydid"):
            assert st.touching_any(b) == {"m04.nest"}, (seed, b)
        assert _missions(w)["M04"] == 0
    assert traded > 0
    w.reset(0)


@pytest.mark.slow
@pytest.mark.library
def test_m02_seed_comes_off_only_along_its_bar(bioglow):
    """M02's seed 1 hangs by its ring on a 6L bar (book 02, step 27), so it comes off only
    by sliding up the bar toward the free end. A 1.5 N pull down doesn't free it; a
    1.5 N push along the bar's free end does."""
    import numpy as np

    w = bioglow
    o = next(o for o in w._owners if "m02.seed-1" in o.names.get("detached", {}))
    seed = w.model.body(o.names["detached"]["m02.seed-1"]["body"]).id
    bar = w.part_poses()["m02/p63965a_1"]
    # The grip's out [0, -0.509, -0.861] is in M02's LDraw frame; on the field, LDraw x is
    # east, z north and -y up, turned by the model's heading.
    m02 = next(o for o in w._owners if o.name == "m02")
    d = bar[:3, :3] @ np.linalg.inv(m02.asm.instances["p63965a_1"].matrix[:3, :3]) @ np.array(
        [0, -0.509, -0.861]
    )
    out = np.array([d[0], d[2], -d[1]])

    def pull(f):
        for _ in range(60):
            w.data.xfrc_applied[:] = 0
            w.data.xfrc_applied[seed, :3] = f
            w.step(0.005, {})
        w.data.xfrc_applied[:] = 0
        w.step(1.0, {})

    w.reset(0)
    w.step(1.0, {})
    pull(np.array([0.0, 0.0, -1.5]))
    assert "m02.stalk" in w.field_state().touching_any("m02.seed-1")
    w.reset(0)
    w.step(1.0, {})
    pull(1.5 * out)
    assert "m02.stalk" not in w.field_state().touching_any("m02.seed-1")
