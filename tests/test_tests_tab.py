"""The Tests tab on the server: tests made from start positions, the setup form, the newest
report and the run a replay picks."""

from __future__ import annotations

import json

from robotbench.studio import tests_tab as tt
from robotbench.testing.testfile import load

POS = {
    "name": "M01 push bar",
    "area": "launch-left",
    "x": 190,
    "y": 140,
    "heading": 0,
    "attachments": [
        {
            "file": "attachments/m01-drone-survey.tdl.yaml",
            "mount": ["{insert: ATT.hook_a, into: left/rear_beam.hole[6]}"],
        }
    ],
    "program": "m01.llsp3",
}


def _made(tmp_path, **kw):
    data = tt.test_from_position(
        tmp_path, tmp_path / "robot.tdl.yaml", tmp_path / "env", POS, "M01", **kw
    )
    path = tmp_path / "tests" / tt.free_name(tmp_path, POS["name"])
    tt.write_test(path, data)
    return path


def test_a_test_made_from_a_start_position_loads(tmp_path):
    path = _made(tmp_path)
    assert path.name == "m01-push-bar.test.yaml"
    spec = load(path)
    assert spec.position == "M01 push bar"
    assert spec.model == (tmp_path / "robot.tdl.yaml").resolve()
    assert spec.program == (tmp_path / "programs" / "m01.llsp3").resolve()
    assert spec.attachments == [(tmp_path / "attachments/m01-drone-survey.tdl.yaml").resolve()]
    assert spec.mounts == [["{insert: ATT.hook_a, into: left/rear_beam.hole[6]}"]]
    assert (spec.start.x, spec.start.y, spec.start.point) == (190.0, 140.0, "wheels")
    assert [c.label() for c in spec.checks] == ["M01 scores at least 10"]
    assert spec.settings.preset == "practice-table"
    # A second test from the same position gets its own file.
    assert tt.free_name(tmp_path, POS["name"]) == "m01-push-bar-2.test.yaml"


def test_mission_from_position_name():
    assert tt.mission_of("M12 support tie", ["M01", "M12"]) == "M12"
    assert tt.mission_of("Line follow", ["M01", "M12"]) == "M01"
    assert tt.mission_of("m03 push", []) is None


def test_setup_form_round_trip(tmp_path):
    path = _made(tmp_path)
    form = tt.form_of(load(path))
    assert form["mission"] == "M01" and form["at_least"] == 10 and form["runs"] == 10
    other = dict(POS, name="M03 push frame", program="m03.llsp3", attachments=[])
    form.update(
        title="Push frame",
        position="M03 push frame",
        mission="M03",
        at_least=30,
        runs=4,
        levels={**form["levels"], "dusty_wheels": "a-lot"},
    )
    data = tt.apply_form(tt.read_test(path), form, [POS, other], tmp_path)
    tt.write_test(path, data)
    spec = load(path)
    assert spec.name == "Push frame" and spec.position == "M03 push frame"
    assert spec.program.name == "m03.llsp3" and spec.attachments == []
    assert [c.label() for c in spec.checks] == ["M03 scores at least 30"]
    assert spec.runs == 4
    assert spec.settings.levels["dusty_wheels"] == "a-lot"
    assert spec.settings.summary() == "Practice table, Dusty wheels set to A lot"


def test_newest_report_and_its_runs(tmp_path):
    reports = tmp_path / "reports"
    old, new = reports / "2026-11-25-100000-m01", reports / "2026-11-26-100000-m01"
    perfect = {"label": "perfect", "index": 0, "seed": 1}
    runs = [{"label": "random", "index": i, "seed": 1 + i} for i in (1, 2)]
    for d, n in ((old, 1), (new, 2)):
        d.mkdir(parents=True)
        rep = {"perfect": perfect, "runs": runs[:n], "elapsed_seconds": 30.0, "summary": {}}
        (d / "report.json").write_text(json.dumps(rep), encoding="utf-8")
    find = {"find_what_breaks": [{"change": "dusty_wheels", "records": [{"index": 3, "seed": 9}]}]}
    (new / "find.json").write_text(json.dumps(find), encoding="utf-8")
    rep, fnd, folder = tt.last_report(tmp_path, "m01.test.yaml")
    assert folder == new and len(rep["runs"]) == 2 and fnd == find
    assert tt.find_record(rep, fnd, "perfect", 0)["seed"] == 1
    assert tt.find_record(rep, fnd, "random", 2)["seed"] == 3
    assert tt.find_record(rep, fnd, "dusty_wheels", 3)["seed"] == 9
    assert tt.find_record(rep, fnd, "random", 7) is None
    # The Run button's estimate: 30 s for three runs.
    _, per = tt._last_summary(tmp_path, "m01.test.yaml")
    assert per == 10.0
    # A new test doesn't take the name of a deleted test that still has reports.
    assert tt.free_name(tmp_path, "M01") == "m01-2.test.yaml"


def test_replay_title_lists_the_changes():
    rec = {"label": "random", "index": 3, "drawn_words": ["Dusty wheels, grip 76% of normal"]}
    assert tt.replay_title("M01 push bar", rec) == (
        "M01 push bar, run 3: Dusty wheels, grip 76% of normal"
    )
    assert tt.replay_title("T", {"label": "perfect"}) == "T, perfect run, no random changes"
