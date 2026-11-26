"""Environment folders: loading, problem reports, the CLI, the mat image and the start field."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest
from typer.testing import CliRunner

from robotbench.cli import app
from robotbench.environment.field import StaticField, start_state
from robotbench.environment.geometry import Box
from robotbench.environment.load import EnvironmentError_, check, load
from robotbench.environment.scoring import score
from robotbench.environment.state import BodyState, MatchSetup

ROOT = Path(__file__).parents[1] / "examples" / "environments"
BIOGLOW = ROOT / "bioglow-2026"
CAMP = ROOT / "training-camp"


def test_no_environment_yaml(tmp_path):
    with pytest.raises(EnvironmentError_, match="This folder has no environment.yaml"):
        load(tmp_path)


def test_problems_are_reported_not_raised(tmp_path):
    folder = tmp_path / "env"
    shutil.copytree(CAMP, folder)
    text = (folder / "environment.yaml").read_text(encoding="utf-8")
    text = text.replace(
        "file: ../../spike/competition/crates/book1.tdl.yaml", "file: models/crates.tdl.yaml"
    )
    text = text.replace("area: crate-zone,", "area: crate-yard,")
    text = text.replace("in_area: robot, area: parking,", "glow: robot, area: parking,")
    text = text.replace(
        "[[20, 0], [360, 0], [360, 300], [20, 300]]", "[[20, 0], [392, 0], [392, 300], [20, 300]]"
    )
    (folder / "environment.yaml").write_text(text, encoding="utf-8")
    msgs = [str(p) for p in load(folder).problems]
    assert (
        "error: model crates: models/crates.tdl.yaml is listed in environment.yaml but "
        "isn't in the folder."
    ) in msgs
    assert "error: mission T1: Area crate-yard isn't defined." in msgs
    assert (
        "error: mission T4: T4 uses a condition kind this app doesn't have. That mission "
        "won't be scored. Update the app."
    ) in msgs
    assert (
        "error: area launch-left: Launch area launch-left reaches 12 mm outside home-left."
    ) in msgs


def test_unknown_kind_mission_not_scored():
    loaded = load(CAMP)
    env = loaded.env.model_copy(deep=True)
    raw = env.missions[3].model_dump()
    raw["score"][0] = {"glow": "robot", "points": 20}
    from robotbench.environment.schema import Mission

    env.missions[3] = Mission.model_validate(raw)
    r = score(env, start_state(loaded, measure=False))
    t4 = r.missions[3]
    assert t4.points == 0 and "doesn't have" in t4.not_scored


def test_mat_ratio_warning(tmp_path):
    from PIL import Image

    folder = tmp_path / "env"
    shutil.copytree(CAMP, folder)
    Image.new("RGB", (2200, 1000)).save(folder / "mat.png")
    msgs = [str(p) for p in check(load(folder))]
    assert (
        "warning: mat: This image is 2.20 wide for every 1 tall, and the mat is 1.76. "
        "Check that the image shows the whole mat and nothing else."
    ) in msgs


def test_generated_mat_matches_the_file():
    from PIL import Image

    from robotbench.environment import matgen

    with Image.open(CAMP / "mat.png") as im:
        assert im.size == (4000, 2268)
        assert matgen.draw().tobytes() == im.convert("RGB").tobytes()


def test_mat_line_is_black_under_the_line():
    from PIL import Image

    from robotbench.physics.world import Mat

    mat = Mat.load(CAMP / "mat.png", (2000, 1134))
    with Image.open(CAMP / "mat.png") as im:
        x, y = 1000, 560  # on the top run of the line
        px = im.getpixel((x * 2, (1134 - y) * 2))
    assert max(px) < 60
    assert mat is not None


def test_cli_check():
    r = CliRunner().invoke(app, ["environment", "check", str(BIOGLOW)])
    assert r.exit_code == 0, r.output
    assert "BIOGLOW 2026-27, version 1 (Update 03, October 14, 2026)" in r.output
    assert "0 errors" in r.output
    assert "M04 Lucky Leaves: 2 conditions, No Equipment Constraint" in r.output
    r = CliRunner().invoke(app, ["environment", "check", str(ROOT)])
    assert r.exit_code == 1
    assert "has no environment.yaml" in r.output


def test_bioglow_placeholder_start_field():
    loaded = load(BIOGLOW)
    st = start_state(loaded, measure=False)
    assert st.bodies["m04.katydid"].start_position == st.bodies["m04.katydid"].position
    # Dock models sit at their dock, at the dock poses fitted to the wireframe sheet.
    assert st.bodies["m13.platform"].position[:2] == pytest.approx((1888.5, 1036.2))
    other = start_state(
        loaded, MatchSetup(docks={"mine": "m15", "city": "m13", "farm": "m14"}), measure=False
    )
    assert other.bodies["m13.platform"].position[:2] == pytest.approx((1280.1, 90.8))
    by = {m.id: m.points for m in score(loaded.env, st).missions}
    assert by["M10"] == 20


def test_static_field_park_and_watch():
    loaded = load(CAMP)
    w = StaticField(loaded, robot_boxes=[Box.flat(0, 0, 180, 140, 100)], measure=False)
    w.place_robot((1000, 120, 90))
    assert score(loaded.env, w.state()).missions[3].points == 20
    w.place_robot((200, 150, 0))
    assert score(loaded.env, w.state()).missions[3].points == 0
    w.step(0.01)
    assert w.events() == []


@pytest.mark.library
def test_training_camp_measured_start(ldraw):
    loaded = load(CAMP)
    assert [p for p in check(loaded, validate_models=True) if p.severity == "error"] == []
    st = start_state(loaded)
    crate = st.bodies["crates.green"]
    assert 35 < crate.half[2] * 2 < 60  # brick, pin and crate frame, about 47 mm
    result = score(loaded.env, st)
    assert {m.id: m.points for m in result.missions} == {"T1": 0, "T2": 0, "T3": 10, "T4": 0}
    # Push the four crates into the crate zone and the rack in by 40 mm.
    for i, c in enumerate(("green", "blue", "red", "yellow")):
        b = st.bodies[f"crates.{c}"]
        b.position = (900 + 60 * i, 950, b.position[2])
    st.joints["game-module.rack"] = 40
    st.add(BodyState("robot", (1000, 120, 50), half=(90, 70, 50), kind="robot"))
    st.touch("robot", "markers.a")
    result = score(loaded.env, st)
    assert {m.id: m.points for m in result.missions} == {"T1": 40, "T2": 20, "T3": 0, "T4": 20}
