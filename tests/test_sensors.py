"""Gyro error and sensor noise in the virtual hub (``spike.hub.SensorModel``)."""

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
pytestmark = pytest.mark.library
mujoco = pytest.importorskip("mujoco")


def _hub(realism, mat_color=None, seed=None):
    from robotbench.physics.world import Environment, Mat, MujocoWorld
    from robotbench.spike.hub import VirtualHub
    from robotbench.tdl.cache import load_analyzed

    asm, mech = load_analyzed(COMPACT)
    env = None
    if mat_color is not None:
        env = Environment(Mat(np.full((4, 4, 3), float(mat_color)), (20000.0, 20000.0)))
    w = MujocoWorld(mech, free=True, environment=env, realism=realism)
    return VirtualHub(asm, w, env, seed=seed)


@pytest.mark.parametrize("bias, want", [(0.0, 0.0), (0.04, 2.4)])
def test_standing_still_drifts_by_the_bias(ldraw, bias, want):
    """60 s standing still reads 2.4 ± 0.2 degrees of yaw at 0.04 deg/s, and exactly 0 with
    the defaults."""
    from robotbench.physics.world import Realism

    hub = _hub(Realism(gyro_bias_dps=bias))
    for _ in range(6000):
        hub.tick()
    yaw = hub.tilt_angles()[0] / 10
    if bias == 0:
        assert yaw == 0.0 and hub.sensor_model.yaw_error == 0.0
    else:
        assert yaw == pytest.approx(want, abs=0.2)


def test_spin_with_a_scale_error_reads_too_far(ldraw):
    """A spin worked out for 360 degrees with a 1.01 gyro scale reads 3.6 ± 0.3 degrees more
    than the robot turned (1% of the 340 degrees it turns)."""
    from robotbench.physics.calibrate import simulate
    from robotbench.physics.world import Realism

    r = simulate("spin", Realism(gyro_scale=1.01), COMPACT)
    assert abs(r["spin_hub_deg"]) - r["spin_deg"] == pytest.approx(3.6, abs=0.3)
    exact = simulate("spin", Realism(), COMPACT)
    assert abs(exact["spin_hub_deg"]) - exact["spin_deg"] == pytest.approx(0.0, abs=0.1)


def test_angular_velocity_reads_the_hub_body(ldraw):
    """The yaw rate follows the yaw change, and the bias adds to it."""
    from robotbench.physics.world import Realism

    hub = _hub(Realism())
    assert hub.angular_velocity() == (0, 0, 0)
    a, b = hub.motors["A"], hub.motors["B"]
    a.run(300)
    b.run(300)  # both clockwise: the robot spins in place
    rates, turns = [], []
    for _ in range(150):
        y0 = hub.true_yaw()
        hub.tick()
        turns.append(((hub.true_yaw() - y0 + 180) % 360 - 180) / 0.01)
        rates.append(hub.angular_velocity()[2] / 10)
    assert abs(np.mean(turns[50:])) > 50
    assert np.mean(rates[50:]) == pytest.approx(np.mean(turns[50:]), rel=0.05)
    biased = _hub(Realism(gyro_bias_dps=0.5))
    assert biased.angular_velocity()[2] == 5


def test_reflection_reads_whole_numbers_around_the_offset(ldraw):
    from robotbench.physics.world import Realism

    for color, offset, lo, hi, mean in ((1, -3, 90, 100, 97), (0, 4, 0, 10, 4)):
        hub = _hub(Realism(reflection_noise=1.0, light_offset=offset), mat_color=color)
        reads = []
        for _ in range(200):
            hub.tick()
            reads.append(hub.read("C", "reflection"))
        assert all(isinstance(v, int) and lo <= v <= hi for v in reads)
        assert np.mean(reads) == pytest.approx(mean, abs=0.4)
        assert 0.6 < np.std(reads) < 1.4
    clamped = _hub(Realism(light_offset=10), mat_color=1)
    assert clamped.read("C", "reflection") == 100
    assert _hub(Realism(light_offset=-10), mat_color=0).read("C", "reflection") == 0
    assert _hub(Realism(), mat_color=1).read("C", "reflection") == 100


def test_same_seed_gives_the_same_reads(ldraw):
    """Two reads in one tick agree, the same seed gives the same sequence, and another seed
    gives another."""
    from robotbench.physics.world import Realism

    real = Realism(reflection_noise=2.0, gyro_noise_dps=0.5)

    def reads(seed):
        hub = _hub(real, mat_color=0.5, seed=seed)
        out = []
        for _ in range(50):
            hub.tick()
            first = hub.read("C", "reflection")
            assert hub.read("C", "reflection") == first
            out.append((first, hub.tilt_angles()[0], hub.angular_velocity()[2]))
        return out

    assert reads(7) == reads(7)
    assert reads(7) != reads(8)


def test_distance_noise_and_range(ldraw):
    """Distance reads add the bias and noise to the true distance and read -1 outside 50
    to 2000 mm."""
    from robotbench.physics.world import Environment, Realism
    from robotbench.spike.hub import Sensor, SensorModel

    class Wall(Environment):
        def __init__(self, mm):
            super().__init__(None)
            self.mm = mm

        def read(self, hub, sensor, what):
            if what == "distance_mm":
                return self.mm
            return -1 if self.mm is None else int(round(self.mm))

    class Hub:
        ticks = 3
        world = type("W", (), {"realism": Realism(distance_bias_mm=20, distance_noise_mm=3)})()

    hub = Hub()
    s = Sensor("D", "d", "distance")
    for mm, ok in ((500.0, True), (20.0, False), (1990.0, False), (None, False)):
        hub.env = Wall(mm)
        v = SensorModel(hub, seed=1).read(s, "distance")
        if ok:
            assert isinstance(v, int) and abs(v - 520) < 12
        else:
            assert v == -1
    hub.world.realism = Realism()
    hub.env = Wall(500.0)
    assert SensorModel(hub).read(s, "distance") == 500


@pytest.mark.library
def test_yaw_wraps_after_a_reset_near_180():
    """The hub reports yaw in -180..180 on every read. A robot that resets its yaw at -170
    degrees and turns to 170 reads -20, not 340, with the gyro error model off."""
    import math

    from robotbench.physics.world import Realism

    hub = _hub(Realism())

    def turned(deg):
        a = math.radians(deg)
        # yaw = atan2(r[0, 2], r[2, 2]): a turn about LDraw +Y.
        return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])

    hub._hub_rotation = lambda: turned(170.0)
    hub.yaw_offset = -170.0
    assert hub.tilt_angles()[0] == -200
    hub.yaw_offset = 170.0
    assert hub.tilt_angles()[0] == 0
