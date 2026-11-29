"""The headless BIOGLOW mission runner and the video maker (docs/build/missions.md)."""

from __future__ import annotations

import json

import pytest

from .conftest import DATA, needs_attachments

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
SHORT = "M03 push frame"  # 42 cm out, a 1 s wait and 42 cm back: about 5 simulated seconds


def test_full_points_follow_the_scoring():
    from robotbench.studio.missionrun import full_points

    bodies = ["m02.seed-1", "m02.seed-2", "m02.seed-3", "tree.seed", "m11.seed", "m06.fragment-1"]
    full = full_points(BIOGLOW, bodies)
    assert full["M01"] == 30  # 20, and the 10 point bonus
    assert full["M02"] == 30  # three seeds at 10 each
    assert full["M05"] == 20  # the better of the two one_of branches
    assert full["M14"] == 50  # five seeds at 5, and 5 more each touching the mat
    assert full["M15"] == 40
    assert full["M06"] == 10  # the fragments the field has, here one


def test_names_slugs_and_the_summary_table(tmp_path):
    from robotbench.studio import missionrun as mr

    assert mr.mission_id("M14 loose seed axle (20 points)") == "M14"
    assert mr.slug("M14 loose seed axle (20 points)") == "m14-loose-seed-axle"
    (tmp_path / "positions.yaml").write_text(
        "positions:\n- name: M12 cane\n- name: M12 support tie\n- name: M13 short arm\n",
        encoding="utf-8",
    )
    assert mr.find_position(tmp_path, "m13")["name"] == "M13 short arm"
    assert mr.find_position(tmp_path, "M12  cane")["name"] == "M12 cane"
    with pytest.raises(KeyError, match="more than one"):
        mr.find_position(tmp_path, "M12")
    row = {
        "mission": {
            "position": "M03 push frame",
            "points": 20,
            "full_points": 30,
            "total": 40,
            "in_home": True,
            "events": [[1.6, "Hit M03 Flip the Rock at 1.6 s"]],
            "main_problem": "Not done: Rock back in its original starting position.",
        }
    }
    table = mr.summary_table([row])
    assert "| M03 push frame | 20 of 30 | 40 | Hit M03 Flip the Rock at 1.6 s | Yes |" in table


def test_event_lines_name_the_points_won_and_lost():
    from robotbench.studio.missionvideo import _event_lines

    timeline = [
        [0.0, 20, {"M10": 20}, ["M10 Spider habitat in its original starting position"]],
        [0.5, 40, {"M01": 20, "M10": 20}, ["M01 Drone no longer touching the mat"]],
        [1.0, 30, {"M01": 20, "M10": 10}, ["M01 Drone no longer touching the mat"]],
    ]
    lines = _event_lines([], timeline, {}, [[0.2, "Hit M01 Drone Survey at 0.2 s"]])
    assert lines == [
        (0.2, "Hit M01 Drone Survey at 0.2 s"),
        (0.5, "M01 drone no longer touching the mat at 0.5 s, +20 points"),
        (1.0, "M10 lost 10 points at 1.0 s"),
    ]


@pytest.fixture(scope="module")
def short_runs(tmp_path_factory, ldraw):
    """M03 push frame run twice with seed 7 on a new BIOGLOW project."""
    pytest.importorskip("mujoco")
    from robotbench.studio import missionrun as mr

    base = tmp_path_factory.mktemp("missions")
    root = mr.new_bioglow_project(base)
    return mr.run_repeated(root, SHORT, base / "runs", times=2, seed=7, seconds=12), base / "runs"


@pytest.mark.slow
@pytest.mark.library
def test_runner_scores_a_run_and_repeats_it_with_the_seed(short_runs):
    results, out = short_runs
    first, second = (r["mission"] for r in results)
    assert first["error"] is None and first["refused"] is None
    assert first["seed"] == 7 and results[0]["random_changes"]["seed"] == 7
    assert first["id"] == "M03" and first["full_points"] == 30
    assert first["points"] is not None and first["total"] is not None
    assert "M10" in first["missions"] or first["total"] >= 0
    assert first["events"], "a push into the model gives event lines"
    assert first["in_home"] in (True, False)
    assert first["score_timeline"] and first["score_timeline"][0][0] == 0.0
    assert first["main_problem"]
    saved = json.loads((out / "m03-push-frame" / "result.json").read_text(encoding="utf-8"))
    assert saved["mission"]["end_pose"] == first["end_pose"]
    assert (out / "m03-push-frame" / "trace.json").exists()
    # The same seed gives the same run.
    assert second["points"] == first["points"] and second["total"] == first["total"]
    for k in ("x_mm", "y_mm", "heading_deg"):
        assert abs(second["end_pose"][k] - first["end_pose"][k]) < 1.0


@pytest.mark.slow
@pytest.mark.library
@pytest.mark.gpu
def test_video_renders_one_second_of_a_run(short_runs, gpu, tmp_path):
    import imageio_ffmpeg
    from PIL import Image

    from robotbench.studio.missionvideo import SIZE, make_video, poster_path

    _, out = short_runs
    mp4 = make_video(out / "m03-push-frame", tmp_path / "m03.mp4", seconds=1.0, hold=0.5)
    assert mp4.exists() and 20_000 < mp4.stat().st_size < 10_000_000
    # The index is at the front, so a phone browser starts playing before it has it all.
    head = mp4.read_bytes()[:4096]
    assert head.find(b"moov") != -1 and (
        head.find(b"mdat") == -1 or head.find(b"moov") < head.find(b"mdat")
    )
    with Image.open(poster_path(mp4)) as poster:
        assert poster.size == SIZE
    gen = imageio_ffmpeg.read_frames(str(mp4))
    meta = next(gen)
    frames = sum(1 for _ in gen)
    assert tuple(meta["size"]) == SIZE and round(meta["fps"]) == 30
    assert 40 <= frames <= 50  # 31 frames of the run and 15 of the held end


@needs_attachments
def test_arm_start_comes_from_the_run_in_missions_yaml():
    from robotbench.studio import missionrun as mr

    assert mr.run_arm_start({"arm_start": 60, "route": []}) == 60.0
    assert mr.run_arm_start({"route": [{"drive": 10}, {"arm": -40}]}) == 90.0
    assert mr.run_arm_start({"route": [{"drive": 10}]}) is None
    # A start position saved before positions.yaml kept arm_start finds its run by name.
    assert mr.arm_start_of({"name": "M04 fork", "program": "m04.llsp3"}) == 0.0
    assert mr.arm_start_of({"name": "M04 fork", "program": "mine.llsp3"}) is None
    assert mr.arm_start_of({"name": "M04 fork", "arm_start": 45}) == 45.0
    assert mr.arm_start_of({"name": "M03 push frame", "program": "m03.llsp3"}) is None


def test_a_zeroed_arm_motor_holds_where_it_was_zeroed():
    from types import SimpleNamespace

    from robotbench.studio import missionrun as mr

    class World:
        dynamic = True
        _act = {"arm": 0}
        angle = 193.0  # SPIKE degrees of the arm motor's joint

        def step(self, dt, refs):
            self.refs = refs

        def motor_angle(self, motor):
            return self.angle, 0.0

    world = World()
    m = SimpleNamespace(
        part_id="arm", measured=193.0, measured_speed=0.0, position=193.0, offset=0.0,
        velocity=0.0, goal=193.0, mode="stop", command_done=True,
    )
    hub = SimpleNamespace(world=world)
    mr._zero_motor(hub, m)
    assert m.position == 0.0 and m.measured == 0.0 and m.offset == 193.0
    assert hub.world.motor_angle("arm") == (0.0, 0.0)
    hub.world.step(0.01, {"arm": (0.0, 0.0)})
    assert world.refs["arm"] == (193.0, 0.0)  # the reference holds the arm where it was
    assert hub.world.dynamic and hub.world._act == {"arm": 0}


def test_zeroed_motor_world_shifts_only_the_angle_of_each_ref():
    """The arm-start wrapper adds the motor's offset to the angle and passes on the rest of
    the ref, such as the flag a braking motor's ref carries, and reads angles back
    without the offset."""
    from robotbench.studio import missionrun as mr

    class Stub:
        def step(self, dt, refs):
            self.got = (dt, refs)

        def motor_angle(self, motor):
            return 50.0, 7.0

    stub = Stub()
    w = mr.ZeroedMotorWorld(stub, {"D": 30.0})
    w.step(0.01, {"D": (10.0, 2.0), "A": (5.0, -3.0, True), "E": (1.0, 0.0, True)})
    assert stub.got == (0.01, {"D": (40.0, 2.0), "A": (5.0, -3.0, True), "E": (1.0, 0.0, True)})
    assert w.motor_angle("D") == (20.0, 7.0)
    assert w.motor_angle("A") == (50.0, 7.0)


def test_spread_counts_and_worst_run():
    from robotbench.studio import missionrun as mr

    def res(points, home):
        return {
            "mission": {
                "points": points,
                "full_points": 30,
                "in_home": home,
                "end_pose": {"x_mm": 1.0, "y_mm": 2.0, "heading_deg": 3.0},
                "main_problem": "p",
            }
        }

    # The unshifted run scored 20, so 20 points and home pass; full points (30) is counted
    # on its own.
    rows = [
        mr._spread_row(1, (1.0, -2.0, 0.5), res(30, True), target=20),
        mr._spread_row(2, (-4.2, 3.1, -1.5), res(20, True), target=20),
        mr._spread_row(3, (0.3, 0.4, 1.9), res(10, False), target=20),
    ]
    s = mr._spread_block(rows, 3, 7, 5.0, 2.0, refused=2, target=20)
    assert (s["passed"], s["full_points"], s["in_home"], s["refused_draws"]) == (2, 1, 2, 2)
    assert s["target_points"] == 20
    assert s["worst"]["run"] == 3  # the fewest points
    cell = mr.spread_cell({"spread": s})
    assert cell.startswith(
        "2 of 3 scored 20 or more points and ended in home (1 with full points, 2 in home). "
        "Worst: run 3, 10 points, not in home"
    )
    assert "x +0.3 mm, y +0.4 mm, heading +1.9 degrees" in cell
    table = mr.summary_table([{"mission": {"position": "M03 push frame", "spread": s}}])
    assert "Hand placement" in table.splitlines()[0]


@pytest.mark.slow
@pytest.mark.library
def test_the_arm_starts_at_arm_start_when_the_program_starts(tmp_path, ldraw):
    """M04 fork's lift arm turns from its file pose to the start position's arm_start before
    the program starts, and motor D reads 0 there. 30 degrees up is inside the arm's travel
    on the field, which the stop pin ends about 44 degrees above the file pose."""
    pytest.importorskip("mujoco")
    from robotbench.studio import missionrun as mr
    from robotbench.studio import project

    root = mr.new_bioglow_project(tmp_path)
    assert "arm_start" in mr.find_position(root, "M04 fork")  # seeded from missions.yaml
    project.save_position(root, {"name": "M04 fork", "arm_start": 30}, keep=True)
    res = mr.run_one(root, "M04 fork", tmp_path / "runs", seed=1, seconds=0.2, samples_every=None)
    arm = res["meta"]["arm"]
    assert arm["port"] == "D" and abs(arm["at_file_pose"]) < 5.0
    assert abs(arm["arm_per_motor"] - 28 / 36 * 12 / 20) < 0.01
    assert arm["reached"] and abs(arm["at_start"] - 30.0) <= 3.0
    trace = json.loads((tmp_path / "runs" / "m04-fork" / "trace.json").read_text(encoding="utf-8"))
    first = trace["frames"][0]
    assert first["t"] == 0.0
    assert abs(first["ports"]["D"]["angle"]) < 2.0


@needs_attachments
def test_spread_runs_move_the_start_within_the_limits(short_runs, tmp_path):
    """Two hand placement runs after the run itself: each from the start moved by at most
    5 mm and 2 degrees, drawn from the seed, saved in their own folders."""
    import random

    from robotbench.studio import missionrun as mr

    _, out = short_runs
    root = next(p for p in out.parent.iterdir() if (p / "project.yaml").exists())
    r = mr.run_one(root, SHORT, tmp_path, seed=7, seconds=6, samples_every=None, spread=2)
    s = r["mission"]["spread"]
    assert s["runs"] == 2 and len(s["list"]) == 2 and s["not_run"] == 0
    for row in s["list"]:
        off = row["offset"]
        assert abs(off["x_mm"]) <= 5 and abs(off["y_mm"]) <= 5 and abs(off["heading_deg"]) <= 2
        assert row["end_pose"] != r["mission"]["end_pose"]
        assert (tmp_path / "m03-push-frame-spread" / f"{row['run']:02d}" / "trace.json").exists()
    if s["refused_draws"] == 0:
        rng = random.Random("spread 7 m03-push-frame")
        first = [round(rng.uniform(-5, 5), 2), round(rng.uniform(-5, 5), 2)]
        assert [s["list"][0]["offset"]["x_mm"], s["list"][0]["offset"]["y_mm"]] == first
    saved = json.loads((tmp_path / "m03-push-frame" / "result.json").read_text(encoding="utf-8"))
    assert saved["mission"]["spread"]["list"] == s["list"]
