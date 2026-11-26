"""M17 test runner: random changes, the sampler, test files, checks and reports."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
LINE_TEST = EXAMPLES / "tests" / "line-follow.test.yaml"


def test_twelve_changes_with_names_and_descriptions():
    from robotbench.testing.changes import CHANGES, PRESETS

    names = [c.name for c in CHANGES]
    assert names == [
        "Start position a bit off",
        "Mission models moved a bit",
        "Dusty wheels",
        "One wheel slips more",
        "Dusty mat",
        "Bumpy mat",
        "Table not level",
        "Low battery",
        "Wobbly gears",
        "Worn tires",
        "Different room light",
        "Bendy beams",
    ]
    assert all(c.description and set(c.numbers) == {"a-little", "a-lot"} for c in CHANGES)
    assert PRESETS["perfect-conditions"][0] == "Perfect conditions"
    assert set(PRESETS["perfect-conditions"][1].values()) == {"off"}
    practice = PRESETS["practice-table"][1]
    assert PRESETS["practice-table"][0] == "Practice table"
    assert practice["dusty_wheels"] == "a-little" and practice["bendy_beams"] == "off"


def test_settings_from_a_test_file_block():
    from robotbench.testing.changes import Settings

    s = Settings.from_dict(
        {
            "preset": "practice-table",
            "start_position": "a-lot",
            "bendy_beams": "a-lot",
            "low_battery": False,
            "numbers": {"dusty_wheels": {"a-little": {"grip": 0.8}}},
        }
    )
    assert s.levels["start_position"] == "a-lot"
    assert s.levels["low_battery"] == "off"
    assert s.levels["bendy_beams"] == "off"  # not available until M12
    assert s.numbers["dusty_wheels"]["a-little"]["grip"] == 0.8
    assert s.summary().startswith("Practice table, Start position a bit off set to A lot")
    with pytest.raises(ValueError):
        Settings.from_dict({"sticky_wheels": "a-lot"})
    with pytest.raises(ValueError):
        Settings.from_dict({"dusty_wheels": "very"})


def test_sampler_is_seeded_and_independent_per_change():
    from robotbench.testing.changes import Settings, draw

    s = Settings.preset_only("practice-table")
    a, b = draw(s, 7), draw(s, 7)
    assert a == b
    assert draw(s, 8) != a
    assert set(a) == {k for k, v in s.levels.items() if v != "off"}
    g = a["dusty_wheels"]["grip"]
    assert 0.9 <= g <= 1.0
    # Turning another change off leaves this one's draw the same.
    s2 = Settings.preset_only("practice-table")
    s2.levels["start_position"] = "off"
    assert draw(s2, 7)["dusty_wheels"] == a["dusty_wheels"]
    lot = Settings.from_dict({"preset": "perfect-conditions", "wobbly_gears": "a-lot"})
    bl = draw(lot, 3)["wobbly_gears"]["backlash_mm"]
    assert 0.2 <= bl <= 0.3
    assert draw(Settings.preset_only(), 1) == {}


def test_describe_drawn_values():
    from robotbench.testing.changes import describe

    assert describe("dusty_wheels", {"grip": 0.76}) == "Dusty wheels, grip 76% of normal"
    assert describe("one_wheel_slips", {"side": "left", "less": 0.2}) == (
        "One wheel slips more, left tire 20% less grip"
    )


def test_test_file_reads_plan_and_ux_fields(tmp_path):
    from robotbench.testing.testfile import TestFileError, load

    f = tmp_path / "m04.test.yaml"
    f.write_text(
        "test: 0.2\nkind: run\nmodel: robot.tdl.yaml\n"
        "attachments: [attachments/fork.tdl.yaml]\nprogram: programs/m04.llsp3\n"
        "field: ../environments/bioglow-2026\n"
        "start: {area: launch-left, x: 120, y: 80, heading: 0, arms: {D: 0}}\n"
        "program_start: [center]\nseconds: 30\n"
        "checks:\n  - {score: M04, at_least: 10}\n"
        "  - {robot_end: {x: 600, y: 300, within_mm: 40}}\n  - {no_tip: true}\n"
        "runs: 20\nrandom_changes:\n  preset: practice-table\n  start_position: a-lot\n"
        "  bendy_beams: off\nreferee_setup: random\nvariants: [tree-taped, tree-not-taped]\n",
        encoding="utf-8",
    )
    spec = load(f)
    assert spec.kind == "run" and spec.runs == 20 and spec.seconds == 30
    assert spec.model == (tmp_path / "robot.tdl.yaml").resolve()
    assert spec.attachments[0].name == "fork.tdl.yaml"
    assert spec.start.area == "launch-left" and spec.start.arms == {"D": 0}
    assert spec.program_start == ["center"]
    assert [c.kind for c in spec.checks] == ["score", "robot_end", "no_tip"]
    assert spec.checks[1].params == {"x": 600.0, "y": 300.0, "within_mm": 40.0}
    assert spec.settings.levels["start_position"] == "a-lot"
    assert spec.variants == ["tree-taped", "tree-not-taped"]
    assert spec.referee_setup == "random"
    assert not spec.field_is_mat
    json.dumps(spec.to_dict())
    f.write_text("test: 0.2\nprogram: p.py\n", encoding="utf-8")
    with pytest.raises(TestFileError):
        load(f)


def test_example_line_follow_test_file_loads():
    from robotbench.testing.testfile import load

    spec = load(LINE_TEST)
    assert spec.model.exists() and spec.program.exists() and spec.field.exists()
    assert spec.field_is_mat
    assert {c.kind for c in spec.checks} >= {"robot_end", "no_tip"}


def _small(tmp_path: Path, runs: int, extra: str = "") -> Path:
    """The example line-follow test, cut to a few short runs."""
    text = LINE_TEST.read_text(encoding="utf-8")
    base = LINE_TEST.parent.as_posix()
    lines = []
    for line in text.splitlines():
        key = line.split(":")[0]
        if key in ("model", "program", "field"):
            line = f"{key}: {base}/{line.split(':', 1)[1].strip()}"
        if key == "runs":
            line = f"runs: {runs}"
        lines.append(line)
    f = tmp_path / "small.test.yaml"
    f.write_text("\n".join(lines) + "\n" + extra, encoding="utf-8")
    return f


def test_one_run_in_perfect_conditions_follows_the_line(ldraw):
    pytest.importorskip("mujoco")
    from robotbench.testing.changes import Settings
    from robotbench.testing.run import run_one
    from robotbench.testing.testfile import load

    spec = load(LINE_TEST)
    r = run_one(spec, Settings.preset_only(), 0, label="perfect")
    assert r["error"] is None, r.get("traceback")
    assert r["start"]["x_mm"] == pytest.approx(170, abs=0.5)
    assert r["start"]["heading_deg"] == pytest.approx(-90, abs=0.5)
    assert r["passed"], r["checks"]
    assert r["drawn"] == {} and r["max_tilt_deg"] < 5


def test_report_replay_and_find_what_breaks(ldraw, tmp_path):
    """Two workers, two random runs: the report has the perfect run, both runs with their
    seeds and drawn values, and a replay of a run ends where the report says."""
    pytest.importorskip("mujoco")
    from robotbench.testing import run as runner
    from robotbench.testing import world as adapter
    from robotbench.testing.testfile import load

    spec = load(_small(tmp_path, 2))
    report = runner.run_test(spec, workers=2)
    assert report["perfect"]["passed"]
    assert [r["index"] for r in report["runs"]] == [1, 2]
    s = report["summary"]
    assert s["random"]["runs"] == 2 and s["random"]["text"].endswith("of 2 passed")
    assert s["end_positions"]["spread_mm"] is not None
    assert "Dusty mat" in report["waiting_for_physics"]
    run1 = report["runs"][0]
    assert run1["seed"] == runner.run_seed(spec, 1)
    assert set(run1["applied"]) == {"start_position", "dusty_wheels", "wobbly_gears", "room_light"}
    assert "one_wheel_slips" in run1["waiting_for_physics"]
    out = runner.save(report, tmp_path / "r.json")
    back = json.loads(out.read_text(encoding="utf-8"))
    again = runner.replay(spec, back["runs"][0])
    assert again["drawn"] == run1["drawn"]
    assert again["end"]["x_mm"] == pytest.approx(run1["end"]["x_mm"], abs=0.01)
    assert again["end"]["y_mm"] == pytest.approx(run1["end"]["y_mm"], abs=0.01)

    fw = runner.find_what_breaks(spec, runs_each=1, workers=3)
    rows = fw["find_what_breaks"]
    assert {r["change"] for r in rows} == set(adapter.supported())
    assert all(r["runs"] == 1 for r in rows)
    assert [r["failed"] for r in rows] == sorted((r["failed"] for r in rows), reverse=True)
    assert rows[0]["text"].endswith("of 1 failed")
    names = {r["name"] for r in fw["not_run"]}
    assert "Bendy beams" in names and "Dusty mat" in names


def test_cli_spike_test_writes_a_report(ldraw, tmp_path):
    pytest.importorskip("mujoco")
    from typer.testing import CliRunner

    from robotbench.cli import app

    f = _small(tmp_path, 1)
    out = tmp_path / "report.json"
    res = CliRunner().invoke(app, ["spike", "test", str(f), "--workers", "1", "--out", str(out)])
    assert res.exit_code == 0, res.output
    assert "Perfect conditions  Passed" in res.output
    assert "1 of 1 passed" in res.output
    report = json.loads(out.read_text(encoding="utf-8"))
    assert len(report["runs"]) == 1
    res = CliRunner().invoke(app, ["spike", "test", str(f), "--replay", "1", "--out", str(out)])
    assert res.exit_code == 0 and "Same end position" in res.output
    missing = tmp_path / "missing.json"
    res = CliRunner().invoke(app, ["spike", "test", str(f), "--replay", "1", "--out", str(missing)])
    assert res.exit_code == 2 and "Run the test first" in res.output


def test_worker_count():
    from robotbench.testing.run import pick_workers

    assert pick_workers(3, 8) == 3
    assert pick_workers(10, 2) == 2
    assert 1 <= pick_workers(500) <= 500


def test_checks_without_scoring_are_skipped():
    from robotbench.testing.checks import evaluate
    from robotbench.testing.testfile import _check

    checks = [
        _check({"score": "M04", "at_least": 10}),
        _check({"no_tip": True}),
        _check({"robot_end": {"x": 0, "y": 0, "within_mm": 10}}),
    ]
    res = evaluate(checks, {"x_mm": 6, "y_mm": 8}, 50.0, None, "no scoring")
    assert [r["result"] for r in res] == ["skipped", "fail", "pass"]
    res = evaluate(checks[:1], {"x_mm": 0, "y_mm": 0}, 0, {"missions": {"M04": 20}}, None)
    assert res[0]["result"] == "pass"
