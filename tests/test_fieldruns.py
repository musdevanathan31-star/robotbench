"""Live runs on an FLL field with FieldWorld: mission models block the robot and move with
it, the run is scored from the field as it ends, and the field is reset between runs.

The BIOGLOW models are held to the mat by Dual Lock, which FieldWorld treats as a weld
until SIM-8. So the push test makes the M10 spider habitat a loose model, the way a
variant can change a model's mount, and drives the robot into it.
"""

from __future__ import annotations

import dataclasses
import math
import time

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
TEAM_DOCKS = {"mine": "m13", "farm": "m14", "city": "m15"}

DRIVE = """from hub import port
import motor_pair
import runloop


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    await motor_pair.move_for_time(motor_pair.PAIR_1, 2500, 0, velocity=500)


runloop.run(main())
"""

# The spider habitat stands in the open middle of the field at (1110, 787).
SPIDER = "m10-spider"
START_MAT = (850.0, 787.0, 0.0)  # x, y mm on the mat and heading, facing east


@pytest.fixture(scope="module")
def sim(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live

    rob = live.load_robot(COMPACT, default_catalog(), None)
    fe = field.physics_environment(BIOGLOW, TEAM_DOCKS)
    fe.models = [
        dataclasses.replace(p, mount="loose") if p.name == SPIDER else p for p in fe.models
    ]
    return live.FieldSim(rob, fe)


def _run(sim, seed=3, random_changes=False, seconds=4.0):
    from robotbench.studio import field, live

    ref = field.reference(sim.robot.asm, sim.robot.mech)
    start = field.start_from_mat(*START_MAT, ref)
    settings = live.Settings.from_dict(
        {
            "physics": True,
            "seconds": seconds,
            "mat": "field",
            "speed": 0,
            "seed": seed,
            "random_changes": random_changes,
        }
    )
    run = live.LiveRun(sim.robot, live.Program("drive.py", "python", DRIVE), settings, start)
    run.field_sim = sim
    run.begin()
    t0 = time.perf_counter()
    while run.state != "done" and time.perf_counter() - t0 < 300:
        time.sleep(0.1)
    assert run.state == "done"
    assert run.result.reason in ("finished", "time-limit"), run.result.message
    return run


def _spider_index(sim) -> str:
    return str(next(k for k, o in enumerate(sim.owners) if o["model"] == SPIDER))


@pytest.mark.slow
@pytest.mark.library
def test_robot_pushes_a_mission_model_and_the_page_sees_it(sim):
    w = sim.world
    run = _run(sim)
    start = run.frames[0]
    at0 = w.start_xpos  # every body where the reset put it
    x, y, _ = w.pose_of(SPIDER)
    # The habitat started at (1110, 787) and the robot pushed it. Caught by a corner, it
    # turns away and can end up south of its spot, so the test checks how far it went.
    assert math.dist((x, y), (1110.1, 787.0)) > 20, (x, y)
    assert run.world.drawn["seed"] == 3
    # The first frame has the habitat where it's drawn, and the last one has it moved.
    k = _spider_index(sim)
    last = run.frames[-1]
    assert k in last["f"]
    moved = last["f"][k]
    assert moved[12] > (start["f"].get(k, [0] * 16)[12] if k in start["f"] else 0) + 0.02
    # The robot is in the page's message for the run, with every field model.
    msg = run.started_message()
    assert [m["model"] for m in msg["field"]["models"]] == [o.name for o in w._owners[1:]]
    assert msg["seed"] == 3 and msg["drawn"]["seed"] == 3
    assert at0 is not None


@pytest.mark.slow
@pytest.mark.library
def test_run_is_scored_from_the_field(sim):
    from robotbench.environment.scoring import score_run

    run = _run(sim)
    score = score_run(BIOGLOW, run.world)
    assert "static_field" not in score
    # M10 scores 20 for both habitats in their start positions and loses 10 for each one
    # that moved (tests/test_field_scoring.py).
    assert score["missions"]["M10"] == 10
    assert score["environment"].startswith("BIOGLOW 2026-27")


@pytest.mark.slow
@pytest.mark.library
def test_field_resets_between_runs(sim):
    first = _run(sim, seed=5)
    moved = sim.world.pose_of(SPIDER)
    assert math.dist(moved[:2], (1110.1, 787.0)) > 20
    second = _run(sim, seed=5, seconds=0.5)
    # The second run starts with the habitat back at its spot and the robot at the start.
    assert second.frames[0]["t"] == 0
    k = _spider_index(sim)
    f0 = second.frames[0]["f"].get(k)
    assert f0 is None or abs(f0[12]) < 0.002
    x, y, _ = sim.world.pose_of(SPIDER)
    assert math.dist((x, y), (1110.1, 787.0)) < 15
    assert first.world.drawn == second.world.drawn  # same seed, same values


@pytest.mark.slow
@pytest.mark.library
def test_random_changes_are_drawn_and_recorded(sim, tmp_path):
    import json

    run = _run(sim, seed=11, random_changes=True, seconds=0.3)
    drawn = run.world.drawn
    assert drawn["seed"] == 11
    assert drawn["tilt_deg"] == pytest.approx(0.5)
    assert drawn["motor_torque_scale"] == pytest.approx(0.95)
    assert any(abs(v) > 0 for v in drawn["start_offset"])
    out = run.save(tmp_path / "run")
    result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    assert result["random_changes"]["seed"] == 11
    assert result["random_changes"]["drawn"]["tilt_deg"] == pytest.approx(0.5)


def test_event_lines():
    from types import SimpleNamespace

    from robotbench.environment.state import FieldEvent
    from robotbench.physics.fieldstate import field_events
    from robotbench.studio.live import FieldSim, model_label

    labels = {
        "m07": model_label(None, "M07 Humongous Fungus"),
        "m03": model_label(None, "M03 Flip the Rock"),
        "dock-mine": model_label(None, "Mine dock"),
    }
    fake = SimpleNamespace(labels=labels)

    def line(e, ports=None):
        return FieldSim.event_line(fake, e, ports)

    assert line({"kind": "contact", "time_s": 12.43, "bodies": ["robot", "m07.base"]}) == (
        "Hit M07 Humongous Fungus at 12.4 s"
    )
    assert line({"kind": "contact", "time": 3.0, "model": "wall_top"}) == "Hit the wall at 3.0 s"
    assert line({"kind": "contact", "time_s": 1.0, "model": "dock-mine"}) == (
        "Hit the mine dock at 1.0 s"
    )
    assert line({"kind": "stuck", "time_s": 18.0, "bodies": ["wall_left"]}) == (
        "Stuck against the wall from 18.0 s"
    )
    assert line({"kind": "tip", "time_s": 9.12, "tilt_deg": 50, "bodies": []}) == (
        "Tipped over at 9.1 s"
    )
    assert line({"kind": "wheel-lift", "time_s": 4.0, "tire": "tire_1"}) == (
        "A wheel came off the mat at 4.0 s"
    )
    snag = {"kind": "snag", "time_s": 5.2, "motor": "motor_c", "model": "m07"}
    assert line(snag, {"motor_c": "C"}) == "Motor C caught on M07 Humongous Fungus at 5.2 s"
    assert line({"kind": "release", "time_s": 6.2, "model": "m03", "why": "force"}) == (
        "M03 Flip the Rock came loose at 6.2 s"
    )
    assert line({"kind": "latch", "time_s": 7.0, "model": "m03", "joint": "m03.flag"}) == (
        "M03 Flip the Rock latch opened at 7.0 s"
    )
    # In a match the field's clock runs on, and a launch's lines count from its start.
    hit = {"kind": "contact", "time_s": 9.8, "model": "m03"}
    assert FieldSim.event_line(fake, hit, None, 8.2) == "Hit M03 Flip the Rock at 1.6 s"
    assert line({"kind": "condition", "key": "M04.0"}) is None
    assert line({"kind": "home", "key": "home-left", "value": True}) is None

    # FieldEvent takes every kind FieldWorld logs, and the lines read the same from it.
    raw = [
        {"kind": "wheel-lift", "time_s": 1.0, "tire": "tire_1"},
        {"kind": "snag", "time_s": 2.0, "motor": "motor_c", "model": "m07"},
        {"kind": "release", "time_s": 3.0, "model": "m03"},
        {"kind": "latch", "time_s": 4.0, "joint": "m03.flag"},
        {"kind": "tip", "time_s": 5.0},
    ]
    evs = field_events(raw)
    assert [e.kind for e in evs] == ["wheel-lift", "snag", "release", "latch", "tipped"]
    assert all(isinstance(e, FieldEvent) for e in evs)
    assert line(evs[2]) == "M03 Flip the Rock came loose at 3.0 s"
    assert line(evs[3]) == "M03 Flip the Rock latch opened at 4.0 s"
    assert line(evs[4]) == "Tipped over at 5.0 s"


def test_attachments_join_the_robot_file(tmp_path):
    from robotbench.studio.live import fit_text

    robot = tmp_path / "robot.tdl.yaml"
    (tmp_path / "lib").mkdir()
    robot.write_text(
        "tdl: 0.1\nimports:\n  front: lib/front.tdl.yaml\n\nparts:\n  hub: {part: spike-hub}\n"
        "connect:\n  - {use: front, as: front}\n  - {insert: a.b, into: c.hole[6]}\n\n"
        "electronics:\n  ports: {A: hub}\n",
        encoding="utf-8",
    )
    text = fit_text(
        robot, (("attachments/arm.tdl.yaml", ("{insert: ATT.hook, into: c.hole[7]}",)),), tmp_path
    )
    assert f"  front: {(tmp_path / 'lib' / 'front.tdl.yaml').as_posix()}" in text
    assert f"  att1: {(tmp_path / 'attachments' / 'arm.tdl.yaml').as_posix()}" in text
    lines = text.splitlines()
    i = lines.index("  - {insert: a.b, into: c.hole[6]}")
    assert lines[i + 1 : i + 3] == [
        "  - {use: att1, as: att1}",
        "  - {insert: att1.hook, into: c.hole[7]}",
    ]
    assert lines.index("electronics:") > i + 2


def test_lift_arm_mount_pushes_the_red_pins_in(tmp_path):
    """A mount on the red pins' back ends (the lift arm) inserts them by end a, as Lift Arm
    step 22 does. A mount on end a (the M09 ramps) keeps them sticking out."""
    from robotbench.studio.live import fit_text, pushed_through

    robot = tmp_path / "robot.tdl.yaml"
    robot.write_text(
        "tdl: 0.1\nparts:\n  hub: {part: spike-hub}\nconnect:\n"
        '  - {insert: front_frame_pin_1.b, into: front_frame.hole[13], side: "-", step: true}\n'
        '  - {insert: front_frame_pin_2.b, into: front_frame.hole[21], side: "-"}\n'
        "  - {insert: right/frame_bush_pin.b, into: rear/top_frame.hole[4]}\n",
        encoding="utf-8",
    )
    arm = ("{mount: ATT.hang_r, on: front_frame_pin_1.b}",
           "{mount: ATT.hang_l, on: front_frame_pin_2.b}")
    text = fit_text(robot, (("arm.tdl.yaml", arm),), tmp_path)
    assert "  - {insert: front_frame_pin_1.a, into: front_frame.hole[13], step: true}" in text
    assert "  - {insert: front_frame_pin_2.a, into: front_frame.hole[21]}" in text
    assert "  - {insert: right/frame_bush_pin.b, into: rear/top_frame.hole[4]}" in text
    ramps = ("{mount: ATT.hang_l, on: front_frame_pin_2.a}",)
    text = fit_text(robot, (("ramps.tdl.yaml", ramps),), tmp_path)
    assert 'front_frame_pin_2.b, into: front_frame.hole[21], side: "-"}' in text
    # The attachment's own ends never change the robot.
    src = robot.read_text(encoding="utf-8")
    assert pushed_through(src, ("{mount: att1.b, on: c.hole[1]}",)) == src
    # A pin inserted from the + side flips to the - side.
    plus = "  - {insert: p.b, into: f.hole[1]}\n"
    assert pushed_through(plus, ("{mount: ATT.x, on: p.b}",)) == (
        '  - {insert: p.a, into: f.hole[1], side: "-"}\n'
    )
