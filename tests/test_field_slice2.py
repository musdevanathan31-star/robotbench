"""Simulator slice 2 on tests/data/environments/test-field-2: contact and robot events, Dual
Lock, mission model joints, detents, rubber bands and docks (step 9 of
docs/enhancements-plan.md, SIM-7 to SIM-10 and SIM-44 to SIM-47)."""

import math

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
FIELD_2 = DATA / "environments" / "test-field-2"
ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"
ADB_BASKET = DATA / "robots" / "adb-basket.tdl.yaml"

DRIVE = """
from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.E)
    motor_pair.move(motor_pair.PAIR_1, {steer}, velocity={speed})
    await runloop.sleep_ms({ms})
runloop.run(main())
"""


def _run(world, program: str, seconds: float, on_tick=None):
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    hub = VirtualHub(world.asm, world, world.env)
    if on_tick is not None:
        tick = hub.tick

        def traced():
            tick()
            on_tick()

        hub.tick = traced
    run_program(program, hub, seconds=seconds, settle=0)


def _drive(world, speed: int, ms: int, steer: int = 0, on_tick=None):
    _run(world, DRIVE.format(speed=speed, ms=ms, steer=steer), ms / 1000, on_tick)


def _kinds(events) -> list[str]:
    return [e["kind"] for e in events]


def _reading(world, name: str) -> float:
    qadr, _dadr, q0, scale, _mid = world._mech.joints[name]
    return float(world.data.qpos[qadr] - q0) * scale


def _ramp(world, name: str, torque: float, seconds: float = 0.6) -> None:
    """Push on a joint with a torque that rises from 0 over ``seconds``, then holds."""
    dadr = world._mech.joints[name][1]
    steps = int(seconds / 0.01)
    applied = 0.0
    for k in range(steps + 50):
        now = torque * min(1.0, (k + 1) / steps)
        world.data.qfrc_applied[dadr] += now - applied
        applied = now
        world.step(0.01, {})
    world.data.qfrc_applied[dadr] -= applied


@pytest.fixture(scope="module")
def adb(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(ADB, FIELD_2)


# --- events ---------------------------------------------------------------------------------


@pytest.mark.slow
@pytest.mark.library
def test_stuck_against_a_wall(adb):
    """Stuck check: a robot driving into a wall for 3 s is reported as stuck within 1.5 s
    of hitting it, and its tires slip instead of the robot moving. The event names the
    wall."""
    w = adb
    w.reset(0, start=(2400 - 108 - 40, 600, 0))
    _drive(w, 400, 3000)
    events = w.events(flush=True)
    hits = [e for e in events if e["kind"] == "contact" and e["model"] == "wall"]
    assert hits, _kinds(events)
    hit = min(e["time_s"] for e in hits)
    stuck = [e for e in events if e["kind"] == "stuck"]
    assert len(stuck) == 1
    assert stuck[0]["detected_s"] - hit < 1.5
    assert stuck[0]["model"] == "wall"
    assert w.state()["stuck"]
    assert w.pose_of()[0] < 2400 - 95  # against the wall, not through it
    w.reset(0)


@pytest.mark.slow
@pytest.mark.library
def test_spin_turn_is_not_stuck(adb):
    """A spin turn in place turns the drive motors with the hub still, but the heading
    changes, so it isn't reported as stuck."""
    w = adb
    w.reset(0, start=(1200, 450, 0))
    _drive(w, 300, 2500, steer=100)
    assert "stuck" not in _kinds(w.events(flush=True))
    assert abs(w.pose_of()[2]) > 30


@pytest.mark.slow
@pytest.mark.library
def test_contact_event_names_the_model_and_the_part(adb):
    """Driving into the Dual Lock block logs a contact with its start, end, the robot part
    and the peak force (SIM-47), and FieldEvent items carry the same."""
    from robotbench.physics.fieldstate import field_events

    w = adb
    w.reset(0, start=(700 - 108 - 60, 900, 0))
    _drive(w, 200, 1500)
    _drive(w, -200, 800)
    events = w.events(flush=True)
    hits = [e for e in events if e["kind"] == "contact" and e["model"] == "block"]
    assert hits, _kinds(events)
    e = hits[0]
    assert e["bodies"][1] == "block.base" and e["bodies"][0].startswith("robot.")
    assert e["end_s"] > e["time_s"] > 0.1
    assert e["peak_force_n"] > 0.1
    fe = field_events([e])[0]
    assert fe.kind == "contact" and fe.key == "block" and fe.peak_force_n == e["peak_force_n"]
    assert fe.bodies == tuple(e["bodies"])
    w.reset(0)


@pytest.mark.slow
@pytest.mark.library
def test_climb_lifts_a_wheel_and_a_tip_is_reported(adb):
    """Climb and tip check: driven onto the low step at an angle, the robot lifts a wheel
    off the mat. Set on its side, the hub tilts past 45 degrees and a tip is reported."""
    import mujoco

    w = adb
    w.reset(0, start=(1000 - 200, 950 - 100, 25))
    _drive(w, 300, 2000)
    events = w.events(flush=True)
    lifts = [e for e in events if e["kind"] == "wheel-lift"]
    assert lifts, _kinds(events)
    assert lifts[0]["tire"] in set(w._tires.values())
    assert "tip" not in _kinds(events)
    w.reset(0, start=(1200, 450, 0))
    q = w._root_q
    w.data.qpos[q + 3 : q + 7] = [math.cos(math.radians(35)), math.sin(math.radians(35)), 0, 0]
    w.data.qpos[q + 2] += 0.06
    mujoco.mj_forward(w.model, w.data)
    w.step(0.05, {})
    assert w.state()["tipped"]
    tips = [e for e in w.events() if e["kind"] == "tip"]
    assert len(tips) == 1 and tips[0]["tilt_deg"] > 45
    w.reset(0)


# --- Dual Lock --------------------------------------------------------------------------------


@pytest.mark.library
def test_dual_lock_holds_a_5_n_push_and_lets_go_above_its_limit(adb):
    """Dual Lock check: the block stays put under a 5 N push and comes loose above its set
    force, 10 N in environment.yaml."""
    w = adb
    block = next(o for o in w.field_models() if o.name == "block")
    hold = next(h for h in w._mech.holds if h.owner is block)
    assert hold.force_n == 10
    for push, loose in ((5.0, False), (12.0, True)):
        w.reset(0, start=(300, 165, 0))
        w.step(0.2, {})
        w.data.xfrc_applied[block.root] = [push, 0, 0, 0, 0, 0]
        for _ in range(30):  # push for 0.3 s, or until it comes loose
            w.step(0.01, {})
            if not hold.active:
                break
        w.data.xfrc_applied[block.root] = 0
        events = [e for e in w.events() if e["kind"] == "release"]
        if loose:
            assert [e["model"] for e in events] == ["block"]
            assert events[0]["why"] == "force" and events[0]["force_n"] > 10
            assert not hold.active
        else:
            assert events == [] and hold.active
            assert hold.force == pytest.approx(push, abs=0.2)
            x, y, _ = w.pose_of("block")
            assert math.hypot(x - 700, y - 900) < 0.1
    w.step(0.5, {})
    assert w.field_state().touching("block.base", "mat")  # it lies on the mat again
    w.reset(0)
    assert hold.active


@pytest.mark.slow
@pytest.mark.library
def test_wrong_model_at_top_speed(adb):
    """Wrong model check: the Advanced Driving Base at top speed into the side of the Dual
    Lock block stops or turns without passing through it, with no overlap over 1 mm, and
    the block comes loose because the force passes its set limit."""
    w = adb
    w.reset(0, start=(700 - 108 - 200, 900, 0))
    block = next(o for o in w.field_models() if o.name == "block")
    hold = next(h for h in w._mech.holds if h.owner is block)
    peak = []
    _drive(w, 1050, 1500, on_tick=lambda: peak.append(hold.force))
    events = w.events(flush=True)
    assert w.peak_overlap < 0.001
    assert w.data.warning.number.sum() == 0
    released = [e for e in events if e["kind"] == "release"]
    assert [e["model"] for e in released] == ["block"]
    assert released[0]["force_n"] > hold.force_n
    assert max(peak) > hold.force_n
    hit = next(e for e in events if e["kind"] == "contact" and e["model"] == "block")
    assert hit["peak_force_n"] > 0
    w.reset(0)


# --- joints, detents, springs and docks ----------------------------------------------------


@pytest.mark.slow
@pytest.mark.library
def test_hinged_model_turns_when_pushed(adb):
    """Hinged model check: the robot drives past the lever and turns its arm past 30
    degrees, which the joint's range in physics.yaml stops at 100. Once the robot has
    gone by, the rubber band pulls the arm back."""
    w = adb
    w.reset(0, start=(2160, 130, 90))
    turned = []
    _drive(w, 300, 2500, on_tick=lambda: turned.append(_reading(w, "lever.arm")))
    assert max(turned) > 30
    assert max(turned) < 100.5
    assert abs(w.field_state().joints["lever.arm"]) < 10
    assert any(e["model"] == "lever" for e in w.events(flush=True) if e["kind"] == "contact")
    w.reset(0)
    assert w.field_state().joints["lever.arm"] == pytest.approx(0, abs=0.01)


@pytest.mark.library
def test_latch_holds_below_its_torque_and_opens_above(adb):
    """A latch with a 0.05 N m detent stays shut under 0.8 times that torque and opens
    under 1.2 times it, with a latch event."""
    w = adb
    w.reset(0, start=(300, 165, 0))
    _ramp(w, "gate.gate", 0.8 * 0.05)
    assert abs(_reading(w, "gate.gate")) < 5
    assert "latch" not in _kinds(w.events())
    w.reset(0, start=(300, 165, 0))
    _ramp(w, "gate.gate", 1.2 * 0.05)
    assert _reading(w, "gate.gate") > 30
    latch = [e for e in w.events() if e["kind"] == "latch"]
    assert [e["joint"] for e in latch] == ["gate.gate"]
    w.reset(0)


@pytest.mark.library
def test_rubber_band_pulls_only_when_stretched(adb):
    """The lever's rubber band pulls it back from the side that stretches the band and
    leaves it on the other side."""
    import mujoco

    w = adb
    qadr = w._mech.joints["lever.arm"][0]
    ends = {}
    for start in (60.0, -60.0):
        w.reset(0, start=(300, 165, 0))
        w.data.qpos[qadr] = math.radians(start)
        mujoco.mj_forward(w.model, w.data)
        w.step(1.0, {})
        ends[start] = _reading(w, "lever.arm")
    assert ends[60.0] < 20  # pulled back past where the band goes slack
    assert ends[-60.0] == pytest.approx(-60, abs=1)
    w.reset(0)


@pytest.mark.library
def test_dock_lever_lets_the_model_go(adb):
    """The model on the dock is held like Dual Lock. Turning the dock's release lever past
    20 degrees lets it go; turning it the other way doesn't."""
    w = adb
    hold = next(h for h in w._mech.holds if h.owner.name == "docked")
    assert hold.dock == "pad" and hold.force_n == 25
    w.reset(0, start=(300, 165, 0))
    _ramp(w, "dock.lever", -0.02, 0.2)
    assert hold.active and "release" not in _kinds(w.events())
    w.reset(0, start=(300, 165, 0))
    _ramp(w, "dock.lever", 0.02, 0.2)
    released = [e for e in w.events() if e["kind"] == "release"]
    assert [(e["model"], e["why"], e["dock"]) for e in released] == [("docked", "lever", "pad")]
    w.reset(0)


# --- snags ------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def basket(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(ADB_BASKET, FIELD_2)


@pytest.mark.slow
@pytest.mark.library
def test_snag_names_the_model(basket):
    """Snag check: the basket lowered onto the Dual Lock block stalls at the front motor's
    torque limit, and the snag event names the block and the motor."""
    w = basket
    w.reset(0, start=(700 - 120, 900, 0))
    act = w._act["front/motor"]
    stall, _ = w._motor_limits("front/motor")
    for _ in range(100):
        a, _v = w.motor_angle("front/motor")
        w.step(0.01, {"front/motor": (a - 3.0, -300.0)})
    assert abs(w.data.ctrl[act]) == pytest.approx(stall)
    snags = [e for e in w.events(flush=True) if e["kind"] == "snag"]
    assert len(snags) == 1
    assert snags[0]["model"] == "block" and snags[0]["motor"] == "front/motor"
    w.reset(0)


# --- equipment, team pieces, and the field between runs -------------------------------------

CRATE = DATA / "environments" / "test-field" / "models" / "crate.tdl.yaml"
CUBE = FIELD_2 / "models" / "cube.tdl.yaml"


@pytest.fixture(scope="module")
def kit(ldraw):
    """The compact base on test-field-2 with a crate as equipment, 2 mm short of the Dual
    Lock block's side, and the cube as a team piece."""
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    compact = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
    return FieldWorld(
        compact,
        FIELD_2,
        start=(200, 165, 0),
        equipment={"pusher": (CRATE, (700 - 3.6 - 28 - 2, 900, 0))},
        team_pieces={"keystone": (CUBE, (1200, 1000, 0))},
    )


@pytest.mark.library
def test_equipment_left_at_a_model_is_equipment_contact(kit):
    """Equipment left behind check: a released attachment part touching a mission model at
    the end is reported as equipment contact, which the No Equipment Constraint reads."""
    from robotbench.environment.load import load
    from robotbench.environment.scoring import Scorer

    w = kit
    w.reset(0)
    pusher = next(o for o in w.field_models() if o.name == "pusher")
    w.data.xfrc_applied[pusher.root] = [0.3, 0, 0, 0, 0, 0]
    w.step(0.5, {})
    w.data.xfrc_applied[pusher.root] = 0
    w.step(0.2, {})
    st = w.field_state()
    assert st.bodies["pusher"].kind == "equipment"
    assert st.bodies["piece:keystone"].kind == "team-piece"
    assert {"pusher", "piece:keystone"} <= st.equipment()
    assert st.touching("pusher", "block.base")
    scorer = Scorer(load(FIELD_2).env)
    assert scorer._touching(st, "block", "equipment") == (True, "pusher")
    assert w.drawn_values()["model_offsets"].keys() == {
        o.name for o in w.field_models() if o.kind in ("model", "piece")
    }
    w.reset(0)


@pytest.mark.library
def test_field_state_carries_over_between_runs(kit, adb):
    """SIM-37: a model pulled loose and a piece moved in run 1 are where run 1 left them in
    run 2, in the same world after a reset and in another world built from the same
    environment."""
    w = kit
    w.reset(0)
    block = next(o for o in w.field_models() if o.name == "block")
    w.data.xfrc_applied[block.root] = [12, 0, 0, 0, 0, 0]
    for _ in range(30):
        w.step(0.01, {})
        if "release" in _kinds(w.events()):
            break
    w.data.xfrc_applied[block.root] = 0
    w.step(0.5, {})
    w.move_body("cube", (2000, 1000, 30), start=False)
    w.step(0.2, {})
    state = w.export_state()
    import json

    state = json.loads(json.dumps(state))  # plain data
    block_at, cube_at = w.pose_of("block"), w.pose_of("cube")
    assert math.dist(block_at[:2], (700, 900)) > 5
    for other in (w, adb):
        other.reset(0, start=(300, 165, 0))
        assert other.pose_of("block")[:2] == pytest.approx((700, 900), abs=0.01)
        other.import_state(state)
        assert other.pose_of("block") == pytest.approx(block_at, abs=0.01)
        assert other.pose_of("cube") == pytest.approx(cube_at, abs=0.01)
        assert not next(h for h in other._mech.holds if h.owner.name == "block").active
        other.step(0.3, {})
        assert other.pose_of("block") == pytest.approx(block_at, abs=0.5)
        st = other.field_state()
        b = st.bodies["block.base"]
        assert math.dist(b.start_position[:2], (700, 900)) < 30  # still the match start
        other.reset(0)


@pytest.mark.library
def test_move_and_remove_bodies(kit):
    """A referee setup moves single models and pieces, and the referee takes pieces off
    the field. A body that is part of a bigger rigid model can't be moved alone."""
    w = kit
    w.reset(0)
    w.move_body("cube", (2100, 900, 45))
    assert w.pose_of("cube") == pytest.approx((2100, 900, 45), abs=0.01)
    w.step(0.3, {})
    st = w.field_state()
    assert st.bodies["cube.base"].start_position[:2] == pytest.approx((2100, 900), abs=1)
    w.move_body("block", (650, 950, 90))  # held by Dual Lock where it now stands
    w.step(0.3, {})
    assert w.pose_of("block") == pytest.approx((650, 950, 90), abs=0.05)
    assert next(h for h in w._mech.holds if h.owner.name == "block").active
    with pytest.raises(ValueError, match="moves as one piece"):
        w.move_body("lever.arm", (2000, 300, 0))
    w.remove_body("cube")
    w.step(0.3, {})
    assert "cube.base" not in w.field_state().bodies
    assert w.removed_bodies() == ["cube"]
    w.reset(0)
    assert w.removed_bodies() == [] and "cube.base" in w.field_state().bodies
    assert w.pose_of("cube")[:2] == pytest.approx((2200, 1050), abs=0.5)


@pytest.mark.library
def test_robot_boxes_and_home_are_quick(kit):
    """SIM-33: robot_home names the home section holding the robot, and robot_boxes and
    robot_areas read only the robot and what it touches."""
    import time

    w = kit
    w.reset(0, start=(200, 165, 0))
    w.step(0.1, {})
    t = time.perf_counter()
    boxes = w.robot_boxes()
    areas = w.robot_areas()
    home = w.robot_home()
    assert time.perf_counter() - t < 0.05
    assert boxes[0].name == "robot" and len(boxes) == 1
    assert areas == {"home": "completely", "target": "outside"} and home == "home"
    w.place_robot((420, 165, 0))
    assert w.robot_areas(["home"]) == {"home": "partly"} and w.robot_home() is None
    w.reset(0)


@pytest.mark.library
def test_place_robot_swap_renews_the_state_tables(kit):
    """After place_robot puts another robot on the field, field_state and robot_boxes
    read the new robot."""
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    w = kit
    w.reset(0, start=(200, 165, 0))
    before = w.field_state().bodies["robot"].half
    original = w.mech
    w.place_robot((250, 180, 0), attachments=analyze(load(ADB)))
    assert w._state_adapter().robot is w._owners[0]
    after = w.field_state().bodies["robot"].half
    assert max(after) > max(before) + 20  # the ADB is bigger than the compact base
    assert w.robot_boxes()[0].half == pytest.approx(after)
    w.place_robot((200, 165, 0), attachments=original)
    w.reset(0)


# --- watched conditions and home ------------------------------------------------------------


@pytest.mark.slow
@pytest.mark.library
def test_watched_condition_and_home_events(adb):
    """SIM-32 and SIM-33: turning the lever past 30 degrees logs the watched condition, so
    mission L1 scores although the lever has swung back by the end, and leaving home logs
    a home event."""
    from robotbench.environment.load import load
    from robotbench.environment.scoring import score
    from robotbench.physics.fieldstate import field_events

    w = adb
    w.reset(0, start=(200, 165, 0))
    _drive(w, 300, 1500)
    home = [(e["key"], e["value"]) for e in w.events() if e["kind"] == "home"]
    assert home == [("home", True), ("home", False)]
    w.reset(0, start=(2160, 130, 90))
    _drive(w, 300, 2500)
    events = w.events(flush=True)
    cond = [(e["key"], e["value"]) for e in events if e["kind"] == "condition"]
    assert cond[0] == ("L1.score.0", True)
    st = w.field_state()
    assert st.joints["lever.arm"] < 30
    got = score(load(FIELD_2).env, st, field_events(events))
    assert got.missions[0].points == 10
    w.reset(0)


# --- backlash jerk ----------------------------------------------------------------------------


def _arm_run(w, lash: float, mode: str, load_kg: float = 0.0):
    """Turn the basket arm with backlash ``lash`` (mm per mesh): "stop" runs the front motor
    60 degrees at 500 deg/s and holds it, "reverse" runs it at 1000 deg/s and reverses after
    0.15 s. Returns the arm joint's angles (deg) per tick and state()["jerk"]."""
    from robotbench.physics.world import Realism

    g = w.mech.group_of[("basket/floor", "main")]
    arm = w._owners[0].bodies[g]
    qa = w.model.jnt_qposadr[w.model.joint(w._owners[0].names["joints"][g]).id]
    w.base = Realism(backlash_mm=lash)
    w.reset(0, start=(1300, 450, 0))
    mass0, inertia0 = float(w.model.body_mass[arm]), w.model.body_inertia[arm].copy()
    w.model.body_mass[arm] = mass0 + load_kg
    w.model.body_inertia[arm] = inertia0 * (mass0 + load_kg) / mass0
    try:
        a0 = w.motor_angle("front/motor")[0]
        angles = []
        for i in range(80):
            a, _ = w.motor_angle("front/motor")
            if mode == "stop":
                ref = (a0 + 60, 0.0) if a + 5 >= a0 + 60 else (a + 5, 500)
            else:
                ref = (a + 10, 1000) if i < 15 else (a - 10, -1000)
            w.step(0.01, {"front/motor": ref})
            angles.append(math.degrees(w.data.qpos[qa]))
        jerk = w.state()["jerk"]
    finally:
        w.model.body_mass[arm], w.model.body_inertia[arm] = mass0, inertia0
        w.base = type(w.base)()
    return np.array(angles), jerk


@pytest.mark.slow
@pytest.mark.library
def test_arm_overshoots_across_the_backlash(basket):
    """Arm overshoot check: the arm with a 50 g load, stopped from 500 deg/s, overshoots its
    target by more than the ideal gear train does and settles within the backlash angle of
    the target. The arm lowers as the motor turns forward, so its angle falls."""
    w = basket
    ideal, _ = _arm_run(w, 0.0, "stop", 0.05)
    target = ideal[-1]
    lash = 0.3
    angles, _ = _arm_run(w, lash, "stop", 0.05)
    # The arm's free play: lash / 0.4 LDU on each mesh, divided by how far the driven gear's
    # pitch point moves per radian, and carried through the second mesh's ratio.
    meshes = w._owners[0].names["meshes"]
    (_, _, _, _, _, _ka1, kb1), (_, _, _, _, _, ka2, kb2) = meshes[0], meshes[1]
    play = math.degrees(lash / 0.4 / abs(kb1) * abs(ka2 / kb2) + lash / 0.4 / abs(kb2))
    assert target - angles.min() > (ideal[-1] - ideal.min()) + 0.5
    assert abs(angles[-1] - target) < play


@pytest.mark.slow
@pytest.mark.library
def test_reverse_jerk_grows_with_backlash(basket):
    """Reverse jerk and No backlash checks: reversing the arm at full speed jolts the hub
    when the gap closes, more with much more backlash, and with no backlash neither the
    hub jolt nor the gears' spike appears. The teeth rattle as they bounce, so between
    close gap sizes the jolt doesn't always grow: at 0.3 restitution it is 5.8 to 6.6 m/s²
    for gaps from 0.05 to 0.6 mm, against 4.0 with none."""
    w = basket
    peaks = {lash: _arm_run(w, lash, "reverse")[1] for lash in (0.0, 0.1, 0.6)}
    hub = {lash: p["hub_peak_mps2"] for lash, p in peaks.items()}
    gear = {lash: max(p["meshes"].values()) for lash, p in peaks.items()}
    assert hub[0.0] * 1.3 < hub[0.1] < hub[0.6]
    assert gear[0.0] * 3 < min(gear[0.1], gear[0.6])
    w.reset(0)


@pytest.mark.library
def test_dual_lock_resists_twist_and_tilt_but_lets_go_on_a_pull(adb):
    """A Dual Lock patch lets go by sliding or a pull straight up. Twisting it or peeling it
    up from one side takes several times more, so a push on a held model's far end doesn't
    lever it loose. 1 N m of twist and 1 N m of tilt, twice the old 0.5 N m limit, hold;
    a 12 N pull straight up, over the block's 10 N limit, lets go."""
    w = adb
    block = next(o for o in w.field_models() if o.name == "block")
    hold = next(h for h in w._mech.holds if h.owner is block)
    assert hold.torque_nm >= 2.0 and hold.tilt_nm >= 2.0
    for wrench, loose in (
        ([0, 0, 0, 0, 0, 1.0], False),
        ([0, 0, 0, 1.0, 0, 0], False),
        ([0, 0, 12.0, 0, 0, 0], True),
    ):
        w.reset(0, start=(300, 165, 0))
        w.step(0.2, {})
        w.data.xfrc_applied[block.root] = wrench
        for _ in range(30):
            w.step(0.01, {})
            if not hold.active:
                break
        w.data.xfrc_applied[block.root] = 0
        assert hold.active is not loose, wrench
        w.events()
