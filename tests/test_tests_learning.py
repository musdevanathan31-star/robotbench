"""Tests that teach: the perfect run gates the random runs, Find what breaks it suggests a
fix for each change, programs compare side by side, and the driving examples run."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from robotbench.testing import run as runner

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
PROGRAMS = EXAMPLES / "programs"
LINE_TEST = EXAMPLES / "tests" / "line-follow.test.yaml"
GYRO_TEST = EXAMPLES / "tests" / "gyro-or-no-gyro.test.yaml"
DRIVING = [
    "drive-1-meter",
    "drive-straight-with-the-gyro",
    "square-against-the-wall",
    "stop-on-the-black-line",
    "start-and-stop-slowly",
]
PERFECT = (
    "even with a perfect robot and a perfect table. "
    "Fix the program first, then test random changes."
)


# --- the perfect-run gate ---------------------------------------------------------------------


def _check(kind, result="fail", **kw):
    return {"kind": kind, "label": kind, "result": result, **kw}


def test_gate_text_names_the_mission_and_check():
    miss = {"passed": False, "checks": [_check("score", points=0.0, mission="M03", at_least=20)]}
    assert runner.gate_text(miss) == f"Your program misses M03 {PERFECT}"
    some = {"passed": False, "checks": [_check("score", points=10.0, mission="M03", at_least=20)]}
    assert runner.gate_text(some) == f"Your program gets 10 points on M03, not 20, {PERFECT}"
    end = {
        "passed": False,
        "checks": [_check("no_tip", "pass"), _check("robot_end", distance_mm=63)],
    }
    assert runner.gate_text(end) == f"The robot ends 6 cm from the spot {PERFECT}"
    assert runner.gate_text({"passed": False, "error": "x", "checks": []}).startswith(
        "Your program stops with an error even with"
    )
    assert runner.gate_text({"passed": True, "checks": []}) is None
    assert runner.gate_text(None) is None


def _far_off(tmp_path: Path, runs: int) -> Path:
    """The line-follow example with its end spot moved 40 cm, so the perfect run fails."""
    base = LINE_TEST.parent.as_posix()
    lines = []
    for line in LINE_TEST.read_text(encoding="utf-8").splitlines():
        key = line.split(":")[0]
        if key in ("model", "program", "field"):
            line = f"{key}: {base}/{line.split(':', 1)[1].strip()}"
        if key == "runs":
            line = f"runs: {runs}"
        lines.append(line.replace("x: 628, y: 169", "x: 1028, y: 169"))
    f = tmp_path / "far.test.yaml"
    f.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return f


@pytest.mark.slow
def test_failed_perfect_run_skips_random_runs(ldraw, tmp_path):
    pytest.importorskip("mujoco")
    from typer.testing import CliRunner

    from robotbench.cli import app
    from robotbench.testing.testfile import load

    f = _far_off(tmp_path, 3)
    seen = []
    report = runner.run_test(load(f), workers=1, on_result=seen.append)
    assert not report["perfect"]["passed"]
    assert report["runs"] == [] and [r["label"] for r in seen] == ["perfect"]
    assert report["gate"].startswith("The robot ends 40 cm from the spot even with")
    assert report["summary"]["random"]["runs"] == 0 and "advice" not in report["summary"]

    found = runner.find_what_breaks(load(f), runs_each=1, workers=1)
    assert found["gate"] == report["gate"] and found["find_what_breaks"] == []

    out = tmp_path / "far.report.json"
    res = CliRunner().invoke(app, ["spike", "test", str(f), "--workers", "1", "--out", str(out)])
    assert res.exit_code == 3, res.output
    assert "The robot ends 40 cm from the spot even with a perfect robot" in res.output
    assert "Random changes" not in res.output
    saved = json.loads(out.read_text(encoding="utf-8"))
    assert saved["gate"] == report["gate"] and saved["runs"] == []


# --- Find what breaks it ----------------------------------------------------------------------


ASKED = {
    "dusty_wheels": "Try a slower speed, or speed up and slow down gently.",
    "one_wheel_slips": "Try a slower speed, or speed up and slow down gently.",
    "start_position": "Square the robot against the wall or a jig before each run.",
    "wobbly_gears": "Move the arm the last few degrees from the same side every time, "
    "or use fewer gears.",
    "worn_tires": "Stop on a line or against the wall, not after a set distance.",
    "table_not_level": "Use the gyro to drive straight.",
    "low_battery": "Drive slower, so the motors have power left over.",
    "room_light": "Check the light reading on this table before each match, "
    "or use a bigger gap between black and white.",
    "mission_models": "Line up on the model or a line near it, not on a distance from home.",
}


def test_every_change_that_runs_has_a_suggestion():
    from robotbench.testing import world as adapter
    from robotbench.testing.changes import CHANGES

    for key, text in ASKED.items():
        assert runner.SUGGESTIONS[key] == text
    field = adapter.supported(type("Spec", (), {"field_is_mat": False, "field": Path("x")})())
    for c in CHANGES:
        if c.available and c.key in field:
            assert runner.SUGGESTIONS.get(c.key), c.key


def _rec(label, index, passed, x, y=0.0):
    return {
        "label": label,
        "index": index,
        "passed": passed,
        "end": {"x_mm": x, "y_mm": y, "heading_deg": 0.0},
        "checks": [],
    }


def test_find_rows_give_distance_suggestion_and_a_run_to_watch(monkeypatch):
    """With the runs faked: two changes, one that fails runs and one that doesn't."""
    from robotbench.testing import world as adapter
    from robotbench.testing.changes import Settings

    monkeypatch.setattr(
        adapter, "supported", lambda spec=None: frozenset({"dusty_wheels", "worn_tires"})
    )

    def fake_pool(jobs, workers, on_result, should_stop):
        out = []
        for _spec, _s, _seed, i, label in jobs:
            if label == "perfect":
                out.append(
                    {**_rec(label, 0, True, 1000.0), "checks": [_check("robot_end", "pass")]}
                )
            elif label == "dusty_wheels":
                out.append(_rec(label, i, i == 1, 1000.0 + 15 * i, 20.0))
            else:
                out.append(_rec(label, i, True, 1003.0))
        return out, False

    monkeypatch.setattr(runner, "_pool", fake_pool)
    spec = type("Spec", (), {"seed": 1, "settings": Settings.preset_only("practice-table")})()
    found = runner.find_what_breaks(spec, runs_each=3)
    dusty, worn = found["find_what_breaks"]
    assert dusty["text"] == "Dusty wheels, 2 of 3 failed"
    assert dusty["far_text"] == "Ended up to 5 cm from where the perfect run ended"
    assert dusty["tip"] == ASKED["dusty_wheels"]
    assert dusty["watch"] == 3  # the failed run that ended farthest off
    assert [r["off_mm"] for r in dusty["records"]] == [25.0, 36.1, 49.2]
    assert worn["failed"] == 0 and worn["tip"] is None and worn["watch"] is None
    assert worn["far_text"] == "Ended less than 1 cm from where the perfect run ended"
    assert found["gate"] is None and found["perfect"]["passed"]


# --- programs side by side --------------------------------------------------------------------


def test_side_by_side_text():
    rep = {
        "program_name": "Without the gyro",
        "perfect": {"passed": True},
        "runs": [{"passed": i < 4} for i in range(10)],
        "compare": [
            {
                "name": "With the gyro",
                "perfect": {"passed": True},
                "runs": [{"passed": i < 9} for i in range(10)],
            },
            {"name": "Third", "perfect": {"passed": False}, "runs": []},
        ],
    }
    assert runner.side_by_side(rep) == (
        "Without the gyro: 4 of 10. With the gyro: 9 of 10. Third: fails the perfect run."
    )


def test_gyro_test_file_compares_two_programs():
    from robotbench.testing.testfile import load

    spec = load(GYRO_TEST)
    assert spec.program_name == "Without the gyro"
    assert spec.program == (PROGRAMS / "drive-1-meter.llsp3").resolve()
    assert spec.compare == [
        ("With the gyro", (PROGRAMS / "drive-straight-with-the-gyro.llsp3").resolve())
    ]
    assert spec.runs == 10 and spec.settings.preset == "practice-table"
    other = spec.with_program(spec.compare[0][1], "With the gyro")
    assert (
        other.program == spec.compare[0][1] and other.compare == [] and other.checks == spec.checks
    )
    assert spec.to_dict()["compare"][0]["name"] == "With the gyro"


def test_tests_tab_finds_compared_runs():
    from robotbench.studio import tests_tab as tt

    rep = {
        "perfect": {"label": "perfect", "index": 0},
        "runs": [{"label": "random", "index": 1}],
        "compare": [
            {
                "name": "With the gyro",
                "program": "x.llsp3",
                "perfect": {"label": "1:perfect", "index": 0},
                "runs": [{"label": "1:random", "index": 1}],
            }
        ],
    }
    assert tt.find_record(rep, None, "1:random", 1)["label"] == "1:random"
    assert tt.find_record(rep, None, "1:perfect", 0)["label"] == "1:perfect"
    assert tt.find_record(rep, None, "random", 1)["label"] == "random"
    assert tt.compare_of(rep, "1:random")["name"] == "With the gyro"
    assert tt.compare_of(rep, "random") is None and tt.compare_of(rep, "2:random") is None
    assert tt.replay_title("Gyro", {"label": "1:random", "index": 1}).startswith(
        "Gyro, program 2, run 1"
    )


# --- the example programs ---------------------------------------------------------------------


@pytest.mark.parametrize("stem", DRIVING)
def test_blocks_text_matches_the_llsp3(stem):
    from robotbench.spike.blocks.model import read_llsp3
    from robotbench.spike.blocks.text import render

    text = (PROGRAMS / f"{stem}.blocks").read_text(encoding="utf-8")
    assert render(read_llsp3(PROGRAMS / f"{stem}.llsp3")).strip() == text.strip()


def test_python_examples_compile():
    for stem in DRIVING[1:]:
        src = (PROGRAMS / f"{stem}-python.py").read_text(encoding="utf-8")
        compile(src, f"{stem}-python.py", "exec")


@pytest.mark.slow
def test_example_programs_run_on_the_advanced_driving_base(ldraw):
    """Each example drives the Advanced Driving Base on the line mat without an error.
    "Stop on the black line" stops before the time runs out."""
    pytest.importorskip("mujoco")
    from robotbench.testing.changes import Settings
    from robotbench.testing.testfile import parse

    spec = parse(
        {
            "test": "0.2",
            "model": "spike/advanced-driving-base/robot.tdl.yaml",
            "program": "programs/drive-1-meter.llsp3",
            "field": "mats/line-oval.png",
            "start": {"x": 600, "y": 450, "heading": 0, "point": "wheels"},
            "seconds": 8,
            "checks": [{"no_tip": True}],
        },
        EXAMPLES,
    )
    names = [f"{s}.llsp3" for s in DRIVING] + [f"{s}-python.py" for s in DRIVING[1:]]
    perfect = Settings.preset_only("perfect-conditions")
    jobs = [(spec.with_program(PROGRAMS / n), perfect, 1, k, n) for k, n in enumerate(names)]
    recs, _ = runner._pool(jobs, None, None, None)
    for r in recs:
        assert r["error"] is None, (r["label"], r.get("traceback"))
        moved = abs(r["end"]["x_mm"] - r["start"]["x_mm"]) + abs(
            r["end"]["y_mm"] - r["start"]["y_mm"]
        )
        assert moved > 20, r["label"]
        assert r["passed"], r["label"]
    for r in recs:
        if r["label"].startswith("stop-on-the-black-line"):
            assert r["sim_seconds"] < 7.9, r["label"]


def test_new_bioglow_projects_get_the_examples_and_the_gyro_test(tmp_path):
    from robotbench.studio import tests_tab as tt
    from robotbench.testing.testfile import load

    field = EXAMPLES / "environments" / "bioglow-2026"
    tt.seed_examples(tmp_path, field.resolve())
    names = {p.name for p in (tmp_path / "programs").iterdir()}
    assert {plain for _, plain in tt.DRIVING_EXAMPLES} <= names
    spec = load(tmp_path / "tests" / tt.GYRO_TEST)
    assert spec.name == "Gyro or no gyro"
    assert spec.program.name == "Drive 1 meter.llsp3" and spec.program.is_file()
    assert spec.compare[0][0] == "With the gyro" and spec.compare[0][1].is_file()
    form = tt.form_of(spec)
    assert form["program"] == "Drive 1 meter.llsp3" and form["mission"] is None
    assert form["compare"] == [
        {"name": "With the gyro", "program": "Drive straight with the gyro.llsp3"}
    ]
    assert tt.program_label("Drive straight with the gyro in Python.py") == (
        "Drive straight with the gyro in Python"
    )
    assert tt.program_label("m11_run2.llsp3") == "M11 run 2"
    # Picking another program in the setup form points the test at it.
    data = tt.read_test(tmp_path / "tests" / tt.GYRO_TEST)
    out = tt.apply_form(data, {"program": "Square against the wall.llsp3"}, [], tmp_path)
    assert out["program"] == "../programs/Square against the wall.llsp3"
