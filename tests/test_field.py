"""The FLL field world: environment folders, contact, random changes, reset and replay."""

import math
import time

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
FIELD = DATA / "environments" / "test-field"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
ADB = EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml"

# Drive both motors of a pair at one speed for a time. The compact base pairs A and B, the
# Advanced Driving Base pairs A and E.
DRIVE = """
from hub import port
import motor_pair, runloop
async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.{right})
    motor_pair.move(motor_pair.PAIR_1, 0, velocity={speed}, acceleration={accel})
    await runloop.sleep_ms({ms})
runloop.run(main())
"""


def _drive(world, speed: int, ms: int, right: str = "B", on_tick=None, accel: int = 1000):
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program

    hub = VirtualHub(world.asm, world, world.env)
    if on_tick is not None:
        tick = hub.tick

        def traced():
            tick()
            on_tick(hub)

        hub.tick = traced
    run_program(
        DRIVE.format(right=right, speed=speed, ms=ms, accel=accel), hub, seconds=ms / 1000, settle=0
    )
    return hub


# --- without MuJoCo ----------------------------------------------------------------------


def test_environment_folder_reads_table_mat_areas_and_models():
    from robotbench.physics.field_env import load_field_environment

    env = load_field_environment(FIELD)
    assert env.inside_mm == (2438, 1219)
    # bottom-center: the mat lies on the bottom wall, centered between the side walls
    assert env.mat_offset_mm == pytest.approx((38, 0))
    assert env.walls_mm == pytest.approx((-38, 0, 2400, 1219))
    assert env.mat_image is not None and env.mat_image.exists()
    assert [(m.name, m.mount) for m in env.models] == [
        ("barrier", "dual-lock"),
        ("side-barrier", "dual-lock"),
        ("crate", "loose"),
    ]
    assert env.models[1].at == (2000, 700, 90)
    assert set(env.areas) == {"home", "target"}


def test_area_relation():
    from robotbench.physics.field import area_relation

    area = np.array([[0, 0], [100, 0], [100, 100], [0, 100]], float)
    square = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    assert area_relation(square + 20, area) == "inside"
    assert area_relation(square + [95, 50], area) == "partly"
    assert area_relation(square + 200, area) == "outside"
    # A body bigger than the area, covering it, is partly inside.
    assert area_relation(square * 30 - 50, area) == "partly"


def test_friction_ranges_hold_their_defaults():
    from robotbench.physics.world import FRICTION, Realism

    for r in FRICTION.values():
        assert r.low <= r.default <= r.high
    assert set(Realism().friction) == set(FRICTION) - {"rubber-mat"}
    assert FRICTION["rubber-mat"].default == Realism().tire_mu


# --- the compact driving base on the test field -------------------------------------------


@pytest.fixture(scope="module")
def compact(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(COMPACT, FIELD, start=(600, 300, 0))


@pytest.mark.library
def test_field_world_has_walls_mounts_and_hulls(compact):
    import mujoco

    w = compact
    w.reset(0, start=(600, 300, 0))
    m = w.model
    for wall in w.WALLS:
        assert m.geom(wall).type == mujoco.mjtGeom.mjGEOM_BOX
    # Every robot body that isn't hidden in another one has a hull. Pins inside the frame
    # have none.
    assert 2 <= len(w._robot_hulls) < w.n
    barrier, crate = w._owners[1], w._owners[3]
    # Dual Lock: a free body held to the mat by a weld (physics.fieldmodels)
    assert m.jnt_type[m.body_jntadr[barrier.root]] == mujoco.mjtJoint.mjJNT_FREE
    assert w.data.eq_active[m.equality(f"{barrier.prefix}lock").id]
    assert m.jnt_type[m.body_jntadr[crate.root]] == mujoco.mjtJoint.mjJNT_FREE
    # Footprints land where the environment puts them.
    x, y, h = w.pose_of("side-barrier")
    assert (x, y, h) == pytest.approx((2000, 700, 90), abs=0.01)
    assert w.pose_of("robot")[:2] == pytest.approx((600, 300), abs=0.01)
    # The robot stands on its tires and caster, and the crate on the mat. The crate sleeps
    # by then, so its contacts come from contact_geoms.
    w.step(0.2, {})
    z = {m.geom(int(g)).name for g in w.contact_geoms().ravel()}
    assert any(n.startswith("tire") for n in z) and any(n.startswith("ball") for n in z)
    assert any(n.startswith("m2_hull") for n in z)


@pytest.mark.library
def test_mat_image_reaches_the_color_sensor_and_areas_report(compact):
    from robotbench.spike.hub import VirtualHub

    w = compact
    w.reset(0, start=(200, 165, 0))
    hub = VirtualHub(w.asm, w, w.env)
    assert hub.read("C", "color") == 6  # the green home area printed on the test mat
    s = w.state()
    assert s["areas"]["robot"] == {"home": "inside", "target": "outside"}
    assert s["areas"]["crate"]["home"] == "outside"
    assert not s["tipped"]
    assert s["contacts"] == [] and w.events() == []
    w.place_robot((400, 165, 0))
    assert w.state()["areas"]["robot"]["home"] == "partly"


@pytest.mark.library
def test_drawn_values_come_from_the_seed(compact):
    from robotbench.physics.field import RandomChanges

    w = compact
    ch = RandomChanges(start_xy_mm=3, start_heading_deg=1, model_xy_mm=2, one_tire_loss=0.1)
    a, b, c = w.reset(5, ch), w.reset(5, ch), w.reset(6, ch)
    assert a == b and a != c
    assert all(abs(v) <= 3 for v in a["start_offset"][:2])
    assert sorted(a["tire_mu"].values()) == pytest.approx([0.85 * 0.9, 0.85])
    # Turning on another change doesn't move the values already drawn.
    tilted = w.reset(5, RandomChanges(**{**ch.__dict__, "tilt_deg": 0.5}))
    assert tilted["start_offset"] == a["start_offset"]
    assert tilted["model_offsets"] == a["model_offsets"]
    x, y, _ = w.pose_of("crate")
    dx, dy, _ = tilted["model_offsets"]["crate"]
    assert (x, y) == pytest.approx((800 + dx, 500 + dy), abs=0.01)
    w.reset(0, RandomChanges())


@pytest.mark.library
def test_sensor_errors_come_from_their_own_generator(compact):
    """Sensor errors come from ``default_rng([seed, 30])``, so turning them on leaves the
    other drawn values alone. They land in drawn_values, the world's Realism and the
    hub's readings."""
    import dataclasses

    from robotbench.physics.field import SENSOR_KEYS, RandomChanges
    from robotbench.spike.hub import VirtualHub

    w = compact
    plain = RandomChanges(start_xy_mm=3, model_xy_mm=2, one_tire_loss=0.1)
    a = w.reset(5, plain)
    assert {k: a[k] for k in SENSOR_KEYS} == {
        "gyro_bias_dps": 0.0,
        "gyro_scale": 1.0,
        "gyro_noise_dps": 0.0,
        "reflection_noise": 0.0,
        "light_offset": 0.0,
        "distance_bias_mm": 0.0,
        "distance_noise_mm": 0.0,
    }
    noisy = dataclasses.replace(
        plain,
        gyro_bias_dps=0.04,
        gyro_scale_error=0.005,
        gyro_noise_dps=0.07,
        reflection_noise=1.0,
        room_light=3.0,
        distance_bias_mm=5.0,
        distance_noise_mm=3.0,
    )
    assert w.reset(6, noisy) != w.reset(5, noisy)
    b = w.reset(5, noisy)
    assert {k: v for k, v in b.items() if k not in SENSOR_KEYS} == {
        k: v for k, v in a.items() if k not in SENSOR_KEYS
    }
    assert abs(b["gyro_bias_dps"]) <= 0.04 and abs(b["gyro_scale"] - 1) <= 0.005
    assert abs(b["light_offset"]) <= 3 and abs(b["distance_bias_mm"]) <= 5
    assert (b["gyro_noise_dps"], b["reflection_noise"], b["distance_noise_mm"]) == (
        0.07,
        1.0,
        3.0,
    )
    assert w.realism.light_offset == b["light_offset"]
    assert w.reset(5, noisy, values={"light_offset": 10.0})["light_offset"] == 10.0
    hub = VirtualHub(w.asm, w, w.env)
    assert hub.sensor_model._seed() == 5
    assert w.realism.light_offset == 10.0
    w.reset(0, RandomChanges())


@pytest.mark.library
def test_reset_is_fast_and_replay_is_exact(compact):
    """Reset and Replay checks: a reset takes under 1 s, and the same seed and inputs give
    the same final poses to within 0.01 mm."""
    from robotbench.physics.field import RandomChanges

    w = compact
    ch = RandomChanges(
        start_xy_mm=3,
        start_heading_deg=1,
        model_xy_mm=2,
        model_heading_deg=1,
        tire_grip=0.9,
        one_tire_loss=0.1,
        tilt_deg=0.5,
        motor_scale=0.95,
        wheel_radius_scale=0.995,
        contact_friction=True,
    )
    ends = []
    for _ in range(2):
        t = time.perf_counter()
        w.reset(11, ch, start=(600, 500, 90))
        assert time.perf_counter() - t < 1.0
        _drive(w, 400, 1500)
        ends.append(np.array([w.data.xpos[o.root] for o in w._owners]))
    assert np.abs(ends[0] - ends[1]).max() * 1000 < 0.01
    w.reset(0, RandomChanges())


@pytest.mark.library
def test_one_wheel_slips_more(compact):
    """With the left tire at 75% of the right tire's grip, a hard start (10000 deg/s²)
    and a 1000 deg/s drive end to the left of the line. A tire only slips where the drive
    asks for more grip than it has, so at the default 1000 deg/s² the two tires don't
    differ. The compact base drives toward -y as built, so heading 90 drives it along +x
    with its left side toward +y."""
    from robotbench.physics.world import Realism

    w = compact
    ends = {}
    for left in (1.0, 0.75):
        w.base = Realism(tire_mu_each={"wheel_left": 0.85 * left})
        w.reset(0, start=(300, 600, 90))
        _drive(w, 1000, int(1000 / (math.pi * 56) * 360), accel=10000)
        ends[left] = w.pose_of()
    w.base = Realism()
    w.reset(0)
    assert ends[1.0][0] > 1150  # it drove about 1 m along +x
    assert abs(ends[1.0][1] - 600) < 5  # straight with equal grip
    assert ends[0.75][1] > 600 + 20  # left of the line


@pytest.mark.library
def test_table_not_level(compact):
    """With a 1.5 degree tilt the hub reads 15 decidegrees. A robot holding its motors
    stays put, a coasting robot rolls only downhill, and on a slippery mat it slides
    downhill."""
    from robotbench.physics.field import RandomChanges
    from robotbench.physics.world import Realism
    from robotbench.spike.hub import VirtualHub

    w = compact
    d = w.reset(3, RandomChanges(tilt_deg=1.5), start=(1500, 800, 0))
    hub = VirtualHub(w.asm, w, w.env)
    _, pitch, roll = hub.tilt_angles()
    assert math.hypot(pitch, roll) == pytest.approx(15, abs=1)
    assert w.state()["hub"]["tilt_deg"] == pytest.approx(1.5, abs=0.01)
    a = math.radians(d["tilt_toward_deg"])
    downhill = np.array([math.cos(a), math.sin(a)])

    def moved():
        start = np.array(w.pose_of()[:2])
        hold = {m: (w.motor_angle(m)[0], 0.0) for m in w._act}
        return hold, start

    hold, start = moved()
    for _ in range(200):
        w.step(0.01, hold)
    assert np.linalg.norm(np.array(w.pose_of()[:2]) - start) < 1.0

    w.reset(3, RandomChanges(tilt_deg=1.5), start=(1500, 800, 0))
    _, start = moved()
    for _ in range(200):
        w.step(0.01, {})
    rolled = np.array(w.pose_of()[:2]) - start
    assert rolled @ downhill > 0.5  # rolls downhill along its wheels

    slippery = {k: 0.01 for k in Realism().friction}
    w.base = Realism(tire_mu=0.01, caster_mu=0.01, friction=slippery)
    w.reset(3, RandomChanges(tilt_deg=1.5), start=(1500, 800, 0))
    hold, start = moved()
    for _ in range(200):
        w.step(0.01, hold)
    slid = np.array(w.pose_of()[:2]) - start
    w.base = Realism()
    w.reset(0, RandomChanges())
    assert np.linalg.norm(slid) > 5
    assert slid @ downhill > 0.9 * np.linalg.norm(slid)


def _wall_contacts(world) -> dict[int, float]:
    """Friction of each contact between a wall and another geom, by that geom's id."""
    walls = {world.model.geom(n).id for n in world.WALLS}
    out = {}
    for i in range(world.data.ncon):
        c = world.data.contact[i]
        if c.geom1 in walls or c.geom2 in walls:
            other = c.geom2 if c.geom1 in walls else c.geom1
            out[int(other)] = round(float(c.friction[0]), 3)
    return out


@pytest.mark.library
def test_walls_are_wood(compact):
    """A tire on a border wall uses rubber-on-wood friction and the frame uses
    plastic-on-wood. The compact base's right tire sticks out past its frame, so driving
    it at 5 degrees into the bottom wall brings both against the wall."""
    from robotbench.physics.world import FRICTION

    w = compact
    w.reset(0, start=(600, 90, 85))
    seen: dict[int, float] = {}
    _drive(w, 300, 4000, on_tick=lambda hub: seen.update(_wall_contacts(w)))
    tires = {g for g in seen if g in w._tires}
    hulls = {g for g in seen if g in w._robot_hulls}
    assert tires and hulls
    assert {seen[g] for g in tires} == {FRICTION["rubber-wood"].default}
    assert {seen[g] for g in hulls} == {FRICTION["plastic-wood"].default}


@pytest.mark.library
def test_robot_pushes_a_loose_piece(compact):
    w = compact
    w.reset(0, start=(560, 500, 90))  # facing +x, 240 mm short of the crate's middle
    x0 = w.pose_of("crate")[0]
    _drive(w, 400, 2000)
    assert w.pose_of("crate")[0] - x0 > 30
    assert w.peak_overlap < 0.001
    w.reset(0)


@pytest.mark.library
def test_field_state_for_scoring(compact):
    """FieldWorld's FieldState uses environment.yaml's names: the crate's body is
    crate.base, the robot is robot, and the mat is mat."""
    from robotbench.environment.state import FieldEvent, FieldState
    from robotbench.physics.fieldstate import field_events

    w = compact
    w.reset(0, start=(200, 165, 0))
    w.step(0.2, {})
    st = w.field_state()
    assert isinstance(st, FieldState)
    assert set(st.bodies) == {"crate.base", "robot"}
    crate = st.bodies["crate.base"]
    assert crate.kind == "piece" and crate.position[:2] == pytest.approx((800, 500), abs=1)
    assert crate.start_position[:2] == pytest.approx((800, 500), abs=1)
    assert st.touching("crate.base", "mat") and st.touching("robot", "mat")
    assert st.areas[("robot", "home")] == "completely"
    assert st.areas[("crate.base", "target")] == "outside"
    assert st.home == "home" and not st.tipped
    assert w.field_events() == []
    ev = field_events([{"time": 1.5, "kind": "tipped", "bodies": ["robot"]}])
    assert ev == [FieldEvent(1.5, "tipped", bodies=("robot",))]
    w.reset(0)


@pytest.mark.library
def test_reset_takes_drawn_values(compact):
    """Values passed to reset replace the drawn ones and come back from drawn_values."""
    w = compact
    tires = sorted(set(w._tires.values()))
    values = {
        "tire_mu": {tires[0]: 0.5},
        "tilt_deg": 1.0,
        "tilt_toward_deg": 90.0,
        "model_offsets": {"crate": [5.0, -5.0, 2.0]},
    }
    d = w.reset(4, values=values)
    assert d["tire_mu"][tires[0]] == 0.5 and d["tire_mu"][tires[1]] == pytest.approx(0.85)
    assert w.realism.tire(tires[0]) == 0.5
    assert w.model.opt.gravity[1] > 0.1  # tilted toward +y
    x, y, h = w.pose_of("crate")
    assert (x, y, h) == pytest.approx((805, 495, 2), abs=0.01)
    with pytest.raises(KeyError):
        w.reset(4, values={"sticky": 1})
    w.reset(0)


REPLAY = dict(
    start_xy_mm=3,
    start_heading_deg=1,
    model_xy_mm=2,
    model_heading_deg=1,
    tire_grip=0.9,
    one_tire_loss=0.1,
    tilt_deg=0.5,
    motor_scale=0.95,
    wheel_radius_scale=0.995,
)


def _replay_run(w) -> np.ndarray:
    from robotbench.physics.field import RandomChanges

    w.reset(11, RandomChanges(**REPLAY), start=(560, 500, 90))
    _drive(w, 400, 2000)  # into the crate, which has fallen asleep by then
    return np.array([w.data.xpos[o.root] for o in w._owners])


@pytest.mark.library
def test_replay_with_sleep_matches_after_a_rebuild(compact):
    """With sleep on, a run, the same run again, and the same run in a second world built
    from the same files end within 0.01 mm of each other (SIM-36)."""
    from robotbench.physics.field import FieldWorld, RandomChanges

    assert compact.sleep and compact.drawn_values()["sleep"] is True
    a = _replay_run(compact)
    b = _replay_run(compact)
    c = _replay_run(FieldWorld(compact.mech, FIELD))
    assert np.abs(a - b).max() * 1000 < 0.01
    assert np.abs(a - c).max() * 1000 < 0.01
    compact.reset(0, RandomChanges())


@pytest.mark.library
def test_a_sleeping_crate_moves_when_pushed(compact):
    """The crate sleeps after 2 s at rest, and the robot driving into it wakes it and
    pushes it."""
    import mujoco

    w = compact
    w.reset(0, start=(560, 500, 90))
    crate = w._owners[3]
    w.step(2.0, {})
    assert w.data.body_awake[crate.root] == mujoco.mjtSleepState.mjS_ASLEEP
    x0 = w.pose_of("crate")[0]
    _drive(w, 400, 2000)
    assert w.pose_of("crate")[0] - x0 > 30
    w.reset(0)


@pytest.mark.library
def test_origin_pose_puts_the_robot_file_origin_there(compact):
    w = compact
    for heading in (0, 90, 200):
        w.reset(0, start=w.origin_pose(700, 400, heading))
        root = w._owners[0].root
        assert w.data.xpos[root][:2] * 1000 == pytest.approx((700, 400), abs=0.01)
        assert w.pose_of()[2] == pytest.approx(heading if heading < 180 else heading - 360)
    assert w.robot_center()[:2] == pytest.approx(w._owners[0].center[:2])
    w.reset(0)


@pytest.mark.library
def test_field_body_poses_match_part_poses(compact):
    """field_body_poses gives one transform per field_bodies entry, and a part's pose is
    the transform of its group times its matrix, as part_poses has it."""
    w = compact
    w.reset(0)
    _drive(w, 400, 500)
    bodies = w.field_bodies()
    poses = w.field_body_poses()
    assert len(bodies) == len(poses) == sum(len(o.bodies) for o in w.field_models())
    parts = w.part_poses()
    index = {(name, g): k for k, (name, g, _b) in enumerate(bodies)}
    checked = 0
    for o in w.field_models():
        for iid, inst in o.asm.instances.items():
            g = o.mech.group_of.get((iid, "main"))
            if inst.matrix is None or g is None:
                continue
            want = parts[f"{o.name}/{iid}"]
            assert poses[index[(o.name, g)]] @ inst.matrix == pytest.approx(want, abs=1e-9)
            checked += 1
    assert checked > 10
    w.reset(0)


@pytest.mark.library
def test_mat_argument_and_set_mat(compact):
    from robotbench.physics.field import FieldWorld

    w = FieldWorld(compact.mech, FIELD, mat=FIELD / "mat.png", sleep=False)
    assert w.env.mat is not None and w.env.mat.origin_mm == (0.0, 1143.0)
    assert w.drawn_values()["sleep"] is False
    w.set_mat(None)
    assert w.env.mat is None


@pytest.mark.library
def test_place_robot_swaps_the_robot_and_keeps_the_field(compact):
    """place_robot with attachments puts another robot on the field without reading the
    model files again, and the crate stays where the last run left it (SIM-37)."""
    import mujoco

    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    w = compact
    w.reset(0, start=(560, 500, 90))
    _drive(w, 400, 2000)
    mujoco.mj_forward(w.model, w.data)  # xpos after a step is from before it
    crate = w.pose_of("crate")
    loaded = dict(w._loaded)
    original = w.mech
    adb = analyze(load(ADB))
    # No wall-clock limit here: under load, or after a code change empties the shape cache,
    # the swap can take longer, and that made this test fail now and then. Reading no model
    # file again is the property that matters, and the next assert checks it.
    w.place_robot((400, 300, 0), attachments=adb)
    assert w.mech is adb and w.n == len(adb.bodies)
    assert w._loaded == loaded
    assert w.pose_of("crate") == pytest.approx(crate, abs=1e-6)
    assert w.pose_of()[:2] == pytest.approx((400, 300), abs=0.01)
    assert len(w.drawn_values()["tire_mu"]) == len(set(w._tires.values()))
    _drive(w, 300, 1000, right="E")  # the ADB pairs A and E
    assert w.pose_of()[0] > 450
    w.place_robot((600, 300, 0), attachments=original)
    assert w.mech is original
    w.reset(0)


@pytest.mark.library
def test_worlds_share_no_state(compact):
    from robotbench.physics.field import FieldWorld, RandomChanges

    w2 = FieldWorld(compact.mech, FIELD, RandomChanges(tilt_deg=1.5), seed=1)
    compact.reset(0, RandomChanges())
    assert compact.model is not w2.model and compact.data is not w2.data
    assert compact.model.opt.gravity[:2] == pytest.approx([0, 0])
    assert np.linalg.norm(w2.model.opt.gravity[:2]) > 0.2


# --- the Advanced Driving Base ------------------------------------------------------------


@pytest.fixture(scope="module")
def adb(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.physics.field import FieldWorld

    return FieldWorld(ADB, FIELD)


@pytest.mark.slow
@pytest.mark.library
def test_wall_push_squares_the_robot(adb):
    """The Advanced Driving Base driven into a wall at 200 deg/s for 2 s ends square to
    the wall within 2 degrees. It drives toward +x as built, and its front is 108 mm
    ahead of its middle, so it starts at least 60 mm short of the right wall at x = 2400."""
    for heading in (6, -6):
        adb.reset(0, start=(2400 - 108 - 60, 600, heading))
        _drive(adb, 200, 2000, right="E")
        x, _, h = adb.pose_of()
        assert abs(h) < 2
        assert 2400 - 108 < x < 2400 - 95  # against the wall, not in it


@pytest.mark.slow
@pytest.mark.library
def test_hard_hits_stay_stable(adb):
    """SIM-43: at top speed into a wall, a corner and a Dual Lock model, the robot doesn't
    pass through, doesn't launch, and overlaps by less than 1 mm. The Dual Lock model comes
    loose and the robot pushes it, or pushes it aside and drives on."""
    cases = [
        ((2400 - 108 - 200, 600, 0), "wall_right"),
        ((2400 - 108 - 200, 1219 - 150, 30), "corner"),
        ((1200 - 108 - 200, 900, 0), "barrier"),
        ((1200 - 108 - 200, 900, 10), "barrier"),
    ]
    q, v = adb._root_q, adb._root_v
    for start, target in cases:
        adb.reset(0, start=start)
        z0 = float(adb.data.qpos[q + 2])
        rec = []

        def sample(hub, rec=rec, z0=z0):
            speed = float(np.linalg.norm(adb.data.qvel[v : v + 3]))
            rec.append((speed, float(adb.data.qpos[q + 2]) - z0, adb.peak_overlap))

        _drive(adb, 1050, 1500, right="E", on_tick=sample)
        rec = np.array(rec)
        hit = int(np.argmax(rec[:, 2] > 0))
        assert rec[hit, 2] > 0, f"{target}: no contact"
        assert adb.peak_overlap < 0.001, target
        assert rec[:, 1].max() < 0.01, target  # no launch: the robot rises less than 10 mm
        assert adb.data.warning.number.sum() == 0
        x, _, _ = adb.pose_of()
        if target != "barrier":
            # Driving flat out, the robot reaches about 0.55 m/s by the time it hits. A
            # hit that threw it would make it faster than that.
            assert rec[hit:, 0].max() < 0.6, target
            # The robot's hull reaches 100 mm ahead of its middle, so it can't get closer
            # to the wall at x = 2400 than about that.
            assert x < 2400 - 95, target
            continue
        # The hit pulls the Dual Lock barrier loose (SIM-44), and the robot pushes it on
        # ahead of itself at no more than its top speed, 1050 deg/s on 88 mm wheels.
        assert "release" in [e["kind"] for e in adb.events()], target
        assert rec[hit:, 0].max() < 1050 / 360 * math.pi * 0.088, target
        bx, by, _ = adb.pose_of("barrier")
        assert math.hypot(bx - 1200, by - 900) > 20, target  # pushed, or pushed aside


@pytest.mark.slow
@pytest.mark.library
def test_robot_slides_along_a_wall(adb):
    """A robot that drives into a wall at a small angle turns parallel to it and slides
    along it at its normal speed. Teams use this to line up on a wall. The Advanced
    Driving Base starts 3 degrees off the top wall, with its side 8 mm from it."""
    top = 1219
    adb.reset(0, start=(500, top - 100, 3))
    _drive(adb, 300, 5000, right="E")
    x, y, h = adb.pose_of()
    # Without the wall, 3 degrees over 1100 mm would carry it 58 mm further toward +y.
    assert abs(h) < 2  # parallel to the wall
    assert top - 95 < y < top - 90  # against the wall, side within a few mm of it
    # 300 deg/s on 88 mm wheels is 230 mm/s, so 5 s covers about 1150 mm with the
    # start. Rubbing on the wall costs little.
    assert x - 500 > 1000


@pytest.mark.library
def test_robot_part_boxes_lie_inside_the_robot_box(compact):
    """One box per robot part, named by part id, each inside the box around the whole
    robot. The launch rule uses them so an L-shaped attachment isn't judged by its box."""
    w = compact
    w.reset(0, start=(600, 300, 30))
    whole = w.robot_boxes()[0]
    parts = [b for b in w.robot_part_boxes() if b.name in w.asm.instances]
    assert len(parts) > 10
    rot = np.asarray(whole.rotation)
    for b in parts:
        local = (b.corners() - np.asarray(whole.center)) @ rot
        assert np.all(np.abs(local) <= np.asarray(whole.half) + 1.0), b.name


@pytest.mark.library
def test_physics_yaml_slide_joint(ldraw, tmp_path):
    """physics.yaml's ``slides`` gives a prismatic joint between two groups that no TDL
    connector joins: the slider moves along the axis when pushed that way, and stays put
    when pushed across it."""
    import shutil

    from robotbench.physics.field import FieldWorld

    env = tmp_path / "field"
    shutil.copytree(FIELD, env)
    (env / "models" / "rail.tdl.yaml").write_text(
        "tdl: 0.1\nname: Rail\nparts:\n  rail: {part: beam-15}\n  slider: {part: beam-5}\n"
        "anchor: rail\nconnect:\n"
        "  - {place: slider, pose: {pos: [0, -2, 0], rot: [0, 0, 0]}}\n",
        encoding="utf-8",
    )
    text = (env / "environment.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "models:\n",
        "models:\n  - {id: rail, name: Rail, file: models/rail.tdl.yaml, at: [600, 900, 0],\n"
        "     mount: dual-lock}\n",
        1,
    )
    (env / "environment.yaml").write_text(text, encoding="utf-8")
    (env / "physics.yaml").write_text(
        "models:\n  rail:\n    slides:\n      run: {part: slider, on: rail, axis: [1, 0, 0]}\n",
        encoding="utf-8",
    )
    w = FieldWorld(COMPACT, env, start=(300, 300, 0))
    o = next(o for o in w.field_models() if o.name == "rail")
    assert any(j.kind == "prismatic" for j in o.mech.joints)
    moved = {}
    for force in ([0.5, 0, 0, 0, 0, 0], [0, 0.5, 0, 0, 0, 0]):
        w.reset(0, start=(300, 300, 0))
        w.step(0.05, {})
        b = o.bodies[o.mech.group_of[("slider", "main")]]
        x0 = w.data.xpos[b].copy()
        for _ in range(30):
            w.data.xfrc_applied[b] = force
            w.step(0.01, {})
        w.data.xfrc_applied[b] = 0
        moved[force[0] > 0] = (w.data.xpos[b] - x0) * 1000
    along, across = moved[True], moved[False]
    assert along[0] > 5 and abs(along[1]) < 0.5
    assert np.linalg.norm(across) < 0.5


@pytest.mark.library
def test_a_slide_that_tilts_rests_on_its_rail_and_tips_off_its_end(ldraw, tmp_path):
    """A slide with a ``tilt`` turns about a fixed line, here the top edge of the rail's
    end, and slides along its own turned axis. ``touch`` lets it rest on the rail, which
    MuJoCo otherwise doesn't collide with: a beam with its middle over the rail stays flat,
    and pushed until its middle passes the rail's end it tips down over the edge."""
    import shutil

    from robotbench.physics.field import FieldWorld

    env = tmp_path / "field"
    shutil.copytree(FIELD, env)
    # A 15L rail along z, and a 5L beam lying on its top from z = 51 to 149 LDU, flush with
    # the rail's end at z = 149. A place pose is in studs of 20 LDU.
    (env / "models" / "rail.tdl.yaml").write_text(
        "tdl: 0.1\nname: Rail\nparts:\n  rail: {part: beam-15}\n  slider: {part: beam-5}\n"
        "anchor: rail\nconnect:\n"
        "  - {place: slider, pose: {pos: [0, -1, 5], rot: [0, 0, 0]}}\n",
        encoding="utf-8",
    )
    text = (env / "environment.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "models:\n",
        "models:\n  - {id: rail, name: Rail, file: models/rail.tdl.yaml, at: [600, 900, 0],\n"
        "     mount: dual-lock, joints: {run: slider}}\n",
        1,
    )
    (env / "environment.yaml").write_text(text, encoding="utf-8")
    (env / "physics.yaml").write_text(
        "models:\n  rail:\n    slides:\n      run: {part: slider, on: rail, axis: [0, 0, 1],\n"
        "            tilt: {at: [0, -10, 149], axis: [1, 0, 0], range: [-40, 40],\n"
        "                   touch: [rail]}}\n",
        encoding="utf-8",
    )
    w = FieldWorld(COMPACT, env, start=(300, 300, 0))
    o = next(o for o in w.field_models() if o.name == "rail")
    b = o.bodies[o.mech.group_of[("slider", "main")]]
    w.reset(0, start=(300, 300, 0))
    w.step(0.5, {})
    js = w.field_state().joints
    assert abs(js["rail.run.tilt"]) < 1.0
    assert abs(js["rail.run"]) < 0.5
    # Push it gently along the rail until its middle, 19.6 mm from the end, passes the end,
    # then let go. The push acts 4 mm above the rail's top, so near the end it tips the beam
    # a little early, as a push on a real beam would. 8 mm along it still lies flat.
    ax = w.data.xmat[b].reshape(3, 3) @ np.array([0.0, 1.0, 0.0])  # LDraw z is MuJoCo y
    flat = 0.0
    for _ in range(500):
        w.data.xfrc_applied[b, :3] = 0.015 * ax
        w.step(0.01, {})
        js = w.field_state().joints
        if js["rail.run"] < 8:
            flat = max(flat, abs(js["rail.run.tilt"]))
        if js["rail.run"] > 25:
            break
    w.data.xfrc_applied[b] = 0
    w.step(0.5, {})
    js = w.field_state().joints
    assert flat < 1.0
    assert js["rail.run"] > 20
    # The far end goes down, which is a negative turn about +x.
    assert js["rail.run.tilt"] < -10


@pytest.mark.library
@pytest.mark.parametrize("touch", [True, False])
def test_a_joint_touch_list_lets_a_part_rest_on_its_parent(ldraw, tmp_path, touch):
    """A joint's ``touch`` makes its moving part collide with the parts it names, the part
    it hangs from too, which MuJoCo skips otherwise. A beam on a vertical slide through the
    rail it lies on rests on the rail with ``touch: [rail]`` and drops through it
    without."""
    import shutil

    from robotbench.physics.field import FieldWorld

    env = tmp_path / "field"
    shutil.copytree(FIELD, env)
    (env / "models" / "rail.tdl.yaml").write_text(
        "tdl: 0.1\nname: Rail\nparts:\n  rail: {part: beam-15}\n  slider: {part: beam-5}\n"
        "anchor: rail\nconnect:\n"
        "  - {place: slider, pose: {pos: [0, -1, 5], rot: [0, 0, 0]}}\n",
        encoding="utf-8",
    )
    text = (env / "environment.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "models:\n",
        "models:\n  - {id: rail, name: Rail, file: models/rail.tdl.yaml, at: [600, 900, 0],\n"
        "     mount: dual-lock, joints: {run: slider}}\n",
        1,
    )
    (env / "environment.yaml").write_text(text, encoding="utf-8")
    joints = "    joints:\n      run: {touch: [rail]}\n" if touch else ""
    (env / "physics.yaml").write_text(
        "models:\n  rail:\n    slides:\n      run: {part: slider, on: rail, axis: [0, 1, 0]}\n"
        + joints,
        encoding="utf-8",
    )
    w = FieldWorld(COMPACT, env, start=(300, 300, 0))
    w.reset(0, start=(300, 300, 0))
    w.step(1.0, {})
    dropped = w.field_state().joints["rail.run"]
    if touch:
        assert abs(dropped) < 0.5
    else:
        assert dropped > 5


@pytest.mark.library
def test_slide_friction_holds_a_load_below_it(ldraw, tmp_path):
    """A slide with 0.5 N of friction holds a 0.3 N push still instead of creeping, as a
    jammed collar does, and moves under a 1 N push."""
    import shutil

    from robotbench.physics.field import FieldWorld

    env = tmp_path / "field"
    shutil.copytree(FIELD, env)
    (env / "models" / "rail.tdl.yaml").write_text(
        "tdl: 0.1\nname: Rail\nparts:\n  rail: {part: beam-15}\n  slider: {part: beam-5}\n"
        "anchor: rail\nconnect:\n"
        "  - {place: slider, pose: {pos: [0, -2, 0], rot: [0, 0, 0]}}\n",
        encoding="utf-8",
    )
    text = (env / "environment.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "models:\n",
        "models:\n  - {id: rail, name: Rail, file: models/rail.tdl.yaml, at: [600, 900, 0],\n"
        "     mount: dual-lock, joints: {run: slider}}\n",
        1,
    )
    (env / "environment.yaml").write_text(text, encoding="utf-8")
    (env / "physics.yaml").write_text(
        "models:\n  rail:\n    slides:\n      run: {part: slider, on: rail, axis: [1, 0, 0]}\n"
        "    joints:\n      run: {friction: 0.5}\n",
        encoding="utf-8",
    )
    w = FieldWorld(COMPACT, env, start=(300, 300, 0))
    o = next(o for o in w.field_models() if o.name == "rail")
    b = o.bodies[o.mech.group_of[("slider", "main")]]
    moved = {}
    for push in (0.3, 1.0):
        w.reset(0, start=(300, 300, 0))
        w.step(0.05, {})
        x0 = float(w.data.xpos[b][0])
        for _ in range(100):
            w.data.xfrc_applied[b] = [push, 0, 0, 0, 0, 0]
            w.step(0.01, {})
        w.data.xfrc_applied[b] = 0
        moved[push] = (float(w.data.xpos[b][0]) - x0) * 1000
    assert abs(moved[0.3]) < 1.0
    assert moved[1.0] > 10
