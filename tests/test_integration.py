"""Where the build packages meet: environment scoring in the test runner, the Program tab's
score panel and the Tests tab."""

from __future__ import annotations

import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
CAMP = EXAMPLES / "environments" / "training-camp"
LINE_TEST = EXAMPLES / "tests" / "line-follow.test.yaml"


def test_score_run_scores_an_environment_and_not_a_mat_image():
    from robotbench.environment.scoring import environment_folder, score_run

    assert score_run(EXAMPLES / "mats" / "line-oval.png") is None
    assert score_run(None) is None
    assert environment_folder(CAMP / "environment.yaml") == CAMP
    out = score_run(CAMP)
    # Without field contact the models stay where they were set up, so only the two markers
    # standing in their starting position score (T3, 5 points each).
    assert out["total"] == 10
    assert out["missions"] == {"T1": 0, "T2": 0, "T3": 10, "T4": 0}
    assert [m["id"] for m in out["list"]] == ["T1", "T2", "T3", "T4"]
    assert out["static_field"] and "in_home" not in out


def test_score_run_reads_a_world_that_reports_a_field_state():
    from robotbench.environment.field import StaticField
    from robotbench.environment.load import load
    from robotbench.environment.scoring import score_run

    world = StaticField(load(CAMP), measure=False)
    world.state().home = "home-left"
    out = score_run(CAMP, world)
    assert out["total"] == 10 and out["in_home"] is True and "static_field" not in out


def test_test_runner_score_hook_uses_environment_scoring():
    from robotbench.testing.checks import evaluate, score
    from robotbench.testing.testfile import _check

    built = SimpleNamespace(world=None, hub=None)
    scored, why = score(SimpleNamespace(field=CAMP), built)
    assert why is None and scored["total"] == 10
    scored, why = score(SimpleNamespace(field=EXAMPLES / "mats" / "line-oval.png"), built)
    assert scored is None and "no missions" in why
    checks = [_check({"total": 10}), _check({"score": "T3", "at_least": 15})]
    res = evaluate(
        checks, {"x_mm": 0, "y_mm": 0}, 0.0, score(SimpleNamespace(field=CAMP), built)[0], None
    )
    assert [r["result"] for r in res] == ["pass", "fail"]


def _program_tab(root: Path, environment):
    from robotbench.studio.program_tab import ProgramTab

    proj = SimpleNamespace(root=root, settings={"environment": environment})
    return ProgramTab(SimpleNamespace(project=proj, owner=None))


def test_program_tab_scores_a_run_with_the_project_environment(tmp_path):
    run = SimpleNamespace(world=None, hub=None, score=None, environment=None)
    tab = _program_tab(tmp_path, str(CAMP))
    tab._score(run)
    assert run.score["total"] == 10 and run.environment == "Training camp, version 1"

    run = SimpleNamespace(world=None, hub=None, score=None, environment=None)
    _program_tab(tmp_path, None)._score(run)
    assert run.score is None

    run = SimpleNamespace(world=None, hub=None, score=None, environment=None)
    _program_tab(tmp_path, "missing-folder")._score(run)
    assert run.score == {"error": "The FLL field files aren't in this project."}


def test_live_run_done_message_and_result_carry_the_score():
    from robotbench.studio import live

    fields = live.LiveRun.__dataclass_fields__
    assert "score" in fields and "environment" in fields


def _project_with_test(tmp_path: Path) -> Path:
    root = tmp_path / "proj"
    (root / "tests").mkdir(parents=True)
    base = LINE_TEST.parent.as_posix()
    lines = []
    for line in LINE_TEST.read_text(encoding="utf-8").splitlines():
        key = line.split(":")[0]
        if key in ("model", "program", "field"):
            line = f"{key}: {base}/{line.split(':', 1)[1].strip()}"
        lines.append(line)
    (root / "tests" / "line.test.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (root / "tests" / "broken.test.yaml").write_text("test: 0.2\nkind: run\n", encoding="utf-8")
    return root


def test_tests_tab_lists_runs_and_saves_a_report(tmp_path, monkeypatch):
    from robotbench.studio import tests_tab
    from robotbench.testing import run as runner

    root = _project_with_test(tmp_path)
    sent: list[dict] = []

    async def owner_send(msg):
        sent.append(msg)

    def fake_run_test(spec, runs=None, workers=None, on_result=None, should_stop=None):
        recs = [
            {
                "index": 0,
                "label": "perfect",
                "passed": True,
                "error": None,
                "score": None,
                "checks": [],
                "end": {"x_mm": 430.0, "y_mm": 167.0},
            },
            {
                "index": 1,
                "label": "random",
                "passed": False,
                "error": None,
                "score": None,
                "checks": [],
                "end": {"x_mm": 500.0, "y_mm": 167.0},
            },
        ]
        for r in recs:
            on_result(r)
        return {
            "summary": runner.summarize(recs[0], recs[1:], spec),
            "notes": [],
            "waiting_for_physics": [],
            "stopped_text": None,
            "runs": recs[1:],
        }

    monkeypatch.setattr(runner, "run_test", fake_run_test)
    sess = SimpleNamespace(
        project=SimpleNamespace(root=root), owner=SimpleNamespace(send=owner_send)
    )

    async def go():
        tab = tests_tab.tab_for(sess)
        await tab.handle({"type": "tests_list"})
        await tab.handle({"type": "test_run", "name": "line.test.yaml", "runs": 1})
        await tab.task
        await tab.handle({"type": "tests_list"})

    asyncio.run(go())
    files = sent[0]["files"]
    assert [f["name"] for f in files] == ["broken.test.yaml", "line.test.yaml"]
    assert files[0]["error"] and files[1]["title"] == "Line follow on the oval"
    kinds = [m["type"] for m in sent]
    assert kinds == [
        "tests",
        "test_started",
        "test_result",
        "test_result",
        "test_done",
        "tests",
        "tests",
    ], sent[4]
    assert sent[1]["total"] == 2
    done = sent[4]
    assert done["report"]["summary"]["random"]["text"] == "0 of 1 passed"
    folder = sent[5]["files"][1]["last"]["folder"]
    assert (root / "reports" / folder / "report.json").is_file()


@pytest.mark.library
@pytest.mark.slow
def test_a_test_on_an_environment_field_is_scored(ldraw, tmp_path):
    """A run test whose field is the training camp environment drives on its mat and is
    scored by robotbench.environment."""
    pytest.importorskip("mujoco")
    from robotbench.testing.changes import Settings
    from robotbench.testing.run import run_one
    from robotbench.testing.testfile import load

    root = _project_with_test(tmp_path)
    f = root / "tests" / "line.test.yaml"
    text = f.read_text(encoding="utf-8").splitlines()
    out = []
    for line in text:
        key = line.split(":")[0]
        if key == "field":
            line = f"field: {CAMP.as_posix()}"
        elif key == "seconds":
            line = "seconds: 1"
        elif key == "mat_size_mm":
            continue
        out.append(line)
    out = [ln for ln in out if not ln.strip().startswith("- {robot_end")]
    f.write_text("\n".join(out) + "\n", encoding="utf-8")
    f.write_text(
        f.read_text(encoding="utf-8").replace("checks:\n", "checks:\n  - {total: 10}\n"),
        encoding="utf-8",
    )
    spec = load(f)
    r = run_one(spec, Settings.preset_only(), 0, label="perfect")
    assert r["error"] is None, r.get("traceback")
    assert r["score"] == 10 and r["missions"]["T3"] == 10
    assert [c["result"] for c in r["checks"]] == ["pass", "pass"]
    assert spec.mat_size_mm == (2000.0, 1134.0)
