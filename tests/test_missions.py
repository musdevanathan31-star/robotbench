"""The headless BIOGLOW mission runner and the video maker (docs/build/missions.md)."""

from __future__ import annotations

import json

import pytest

from .conftest import DATA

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
