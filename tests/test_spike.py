import math

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"


def _hub_only():
    from robotbench.spike.hub import VirtualHub

    hub = VirtualHub()
    hub.add_motor("A", "m", 1050)
    hub.add_motor("B", "n", 1110)
    return hub


def _run(src, hub, seconds=20):
    from robotbench.spike.runner import run_program

    return run_program(src, hub, seconds=seconds, settle=0.2)


def test_run_for_degrees_lands_exactly():
    hub = _run(
        "from hub import port\nimport motor, runloop\n"
        "async def main():\n    await motor.run_for_degrees(port.A, 270, 300)\n"
        "    await motor.run_for_degrees(port.A, -90, 500)\n"
        "runloop.run(main())\n",
        _hub_only(),
    )
    assert hub.motors["A"].position == pytest.approx(180)


def test_acceleration_limits_speed_up():
    from robotbench.spike.hub import TICK

    hub = _hub_only()
    m = hub.motors["A"]
    m.run(1000)
    for _ in range(10):
        hub.tick()
    assert m.velocity == pytest.approx(1000 * 10 * TICK)  # 1000 deg/s^2 for 0.1 s


def test_run_for_time_and_concurrent_tasks():
    hub = _run(
        "from hub import port\nimport motor, runloop\n"
        "async def a():\n    await motor.run_for_time(port.A, 1000, 500)\n"
        "async def b():\n    await runloop.sleep_ms(500)\n"
        "    await motor.run_for_degrees(port.B, 90, 200)\n"
        "runloop.run(a(), b())\n",
        _hub_only(),
    )
    assert hub.motors["B"].position == pytest.approx(90)
    # 1 s at 500 deg/s, minus the ramps at 1000 deg/s^2 up and down.
    assert 400 < hub.motors["A"].position < 520


def test_absolute_position_and_reset():
    hub = _hub_only()
    hub.activate()
    from robotbench.spike.runner import STUB_MODULES  # noqa: F401

    m = hub.motors["A"]
    m.position = 200.0
    assert m.absolute == -160
    _run(
        "from hub import port\nimport motor\nmotor.reset_relative_position(port.A, 0)\n",
        hub,
    )
    assert m.position == 0 and m.absolute == -160


def test_motor_pair_steering_split():
    from robotbench.spike.stubs.motor_pair import _split

    assert _split(0, 400) == (400, 400)
    assert _split(50, 400) == (400, 0)
    assert _split(-100, 400) == (-400, 400)


def test_awaiting_something_else_fails():
    with pytest.raises(TypeError):
        _run(
            "import runloop\nclass X:\n    def __await__(self):\n        yield 5\n"
            "async def main():\n    await X()\nrunloop.run(main())\n",
            _hub_only(),
        )


def test_time_limit_stops_a_forever_loop():
    hub = _run(
        "import runloop\nasync def main():\n    while True:\n"
        "        await runloop.sleep_ms(10)\nrunloop.run(main())\n",
        _hub_only(),
        seconds=0.5,
    )
    assert math.isclose(hub.time, 0.7, abs_tol=0.02)
    assert any("time limit" in e for _, e in hub.trace.events)


@pytest.mark.library
def test_m8_exit_criterion(ldraw):
    """motor.run_for_degrees(port.A, 360, 500) turns the 15:1 output 24 degrees."""
    from robotbench.spike.runner import make_hub

    hub = make_hub(EXAMPLES / "reduction.tdl.yaml")
    src = (EXAMPLES / "programs" / "turn-360.py").read_text(encoding="utf-8")
    _run(src, hub)
    w = hub.world
    names = {w.mech.group_name(g): g for g in range(len(w.mech.bodies))}

    def turned(name):
        r = w.poses[names[name]][:3, :3]
        return math.degrees(math.acos(np.clip((np.trace(r) - 1) / 2, -1, 1)))

    assert hub.motors["A"].position == pytest.approx(360)
    assert turned("out_axle") == pytest.approx(24, abs=0.05)
    assert turned("mid_axle") == pytest.approx(120, abs=0.05)


def _spin_then_drive(synced: bool) -> tuple[float, float, float]:
    """Spin a mirrored drive pair left at 300 deg/s, then start a 720 degree straight move
    at 400 deg/s in the same tick, as "stop moving" then "move" does. Returns the largest
    gap between the two wheels' forward travel during the move and where each ended."""
    from robotbench.spike.hub import sync

    hub = _hub_only()
    left, right = hub.motors["A"], hub.motors["B"]
    left.run(300)
    right.run(300)
    for _ in range(50):
        hub.tick()
    l0, r0 = left.position, right.position
    waits = [left.run_for_degrees(-720, 400), right.run_for_degrees(720, 400)]
    if synced:
        sync(left, right)
    gap = 0.0
    for _ in range(500):
        hub.tick()
        gap = max(gap, abs((l0 - left.position) - (right.position - r0)))
        if all(w.done() for w in waits):
            break
    return gap, l0 - left.position, right.position - r0


def test_a_pair_move_after_a_spin_keeps_both_wheels_together():
    """The left wheel is still turning back from the spin when the move starts. On its own
    the right wheel runs 237 degrees ahead while the left one reverses, and the robot keeps
    turning. In a synchronized pair the right wheel slows to wait for it. The gap is then
    only what the two wheels turn while they stop from 300 deg/s at 1000 deg/s^2,
    300^2 / 2000 = 45 degrees each."""
    loose, _, _ = _spin_then_drive(synced=False)
    gap, left, right = _spin_then_drive(synced=True)
    assert loose > 200
    assert gap < 2 * 45 + 5
    assert left == pytest.approx(720, abs=0.5)
    assert right == pytest.approx(720, abs=0.5)


@pytest.mark.library
def test_pair_move_turns_both_wheels_on_a_kinematic_hub():
    """A motor_pair move on a hub with no physics turns both drive motors the full amount,
    in opposite directions on the compact base, whose motors face out on its two sides."""
    from robotbench.solve.kinematics import KinematicWorld
    from robotbench.solve.mechanism import analyze
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program
    from robotbench.tdl.assemble import load

    asm = load(EXAMPLES / "spike" / "driving-base-simple.tdl.yaml")
    hub = VirtualHub(asm, KinematicWorld(analyze(asm)))
    src = (
        "from hub import port\n"
        "import motor_pair, runloop\n"
        "async def main():\n"
        "    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)\n"
        "    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 720, 0, velocity=360)\n"
        "runloop.run(main())\n"
    )
    run_program(src, hub, seconds=4, settle=0)
    assert hub.motors["A"].encoder == pytest.approx(-720, abs=1)
    assert hub.motors["B"].encoder == pytest.approx(720, abs=1)
