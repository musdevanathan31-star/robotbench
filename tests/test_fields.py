"""The past season fields, the field editor's saving and two-point placement, and the
season choices on the start screen."""

from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np
import pytest
from ruamel.yaml import YAML

from robotbench.environment import edit
from robotbench.environment.load import load
from robotbench.environment.scoring import score
from robotbench.environment.state import FieldState
from robotbench.physics.field_env import load_field_environment

from .conftest import needs_attachments

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ROOT / "examples" / "environments"
PAST = {
    "masterpiece-2023": ("MASTERPIECE 2023-24", 26, 15),
    "submerged-2024": ("SUBMERGED 2024-25", 25, 15),
    "unearthed-2025": ("UNEARTHED 2025-26", 17, 15),
}


def safe(path: Path) -> dict:
    return YAML(typ="safe").load(path.read_text(encoding="utf-8"))


# --- past seasons ----------------------------------------------------------------------


@pytest.mark.parametrize("key", sorted(PAST))
def test_past_season_loads(key):
    name, n_models, n_missions = PAST[key]
    loaded = load(FIELDS / key)
    env = loaded.env
    assert env.season == name
    assert len(env.models) == n_models
    assert len(env.missions) == n_missions
    assert [p for p in loaded.problems if p.severity == "error"] == []
    assert env.mat.image is None  # FIRST and LEGO mat art isn't shipped
    for m in env.models:
        assert m.at is not None, m.id
        assert loaded.path(m.file).exists(), m.file
    assert set(env.homes()) == {"home-left", "home-right"}
    assert set(env.launch_areas()) == {"launch-left", "launch-right"}
    assert (FIELDS / key / "README.md").exists()


@pytest.mark.parametrize("key", sorted(PAST))
def test_past_season_physics_loader_places_every_model(key):
    fe = load_field_environment(FIELDS / key)
    ids = {i for p in fe.models for i in p.ids}
    assert ids == {m.id for m in fe.env.models}
    for p in fe.models:
        assert p.file.exists()
    x0, y0, x1, y1 = fe.walls_mm
    for p in fe.models:
        x, y, _ = p.at
        # VirtualSpike's submersible sits on the top wall between the two tables.
        assert x0 - 1 <= x <= x1 + 1 and y0 - 1 <= y <= y1 + 60, p.name


@pytest.mark.parametrize("key", sorted(PAST))
def test_past_season_models_build_on_the_table(key):
    """Each model file assembles, and its outline at its position stays near the table."""
    pytest.importorskip("robotbench.parts.catalog")
    from robotbench.environment.footprint import footprint, on_mat

    loaded = load(FIELDS / key)
    env = loaded.env
    ox, oy = env.mat_offset()
    W, H = env.table.inside_mm
    try:
        prints = {m.file: footprint(loaded.path(m.file)) for m in env.models}
    except FileNotFoundError as e:  # no LDraw library on this computer
        pytest.skip(str(e))
    for m in env.models:
        pts = np.concatenate([np.asarray(p) for p in on_mat(prints[m.file], m.at)])
        assert len(pts), m.id
        tx, ty = pts[:, 0] + ox, pts[:, 1] + oy
        assert tx.min() > -40 and tx.max() < W + 40, m.id
        assert ty.min() > -40, m.id
        # Models VirtualSpike puts across the top wall, into the opposing table.
        if (key, m.id) not in {("submerged-2024", "m10"), ("unearthed-2025", "m03-04")}:
            assert ty.max() < H + 40, m.id


def test_virtualspike_pose():
    from robotbench.environment.virtualspike import pose

    # Center of the 2026 mat, turned -90 in VirtualSpike, is heading 90 here.
    x, y, h = pose({"x": 0, "z": 0, "r": -90}, 78.74015748)
    assert (x, y, h) == (1000.0, 571.5, 90.0)
    # The south edge of the table (z = 22.5 in) is y = 0.
    assert pose({"x": -39.37007874, "z": 22.5, "r": 0}, 78.74015748)[:2] == (0.0, 0.0)
    assert pose({"x": 0, "z": 0, "r": [45, 225]}, 79)[2] == 315
    assert pose({"x": 0, "z": 0, "r": "random"}, 79)[2] == 0


def test_missions_without_conditions_are_not_scored_yet():
    env = load(FIELDS / "unearthed-2025").env
    res = score(env, FieldState(), tokens_left=4)
    assert all(m.not_scored == f"{m.id} isn't scored yet." for m in res.missions)
    assert res.total == 35


# --- two-point placement ----------------------------------------------------------------


def _to_mat(at, p):
    x, y, h = at
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return (x + c * p[0] - s * p[1], y + s * p[0] + c * p[1])


@pytest.mark.parametrize("at", [(500, 300, 0), (1234.5, 678.9, 37.5), (90, 1000, 270), (10, 20, 359)])
def test_two_point_pose_recovers_the_pose(at):
    a, b = (-40, 12), (85, -30)
    tp = edit.two_point_pose(a, b, _to_mat(at, a), _to_mat(at, b))
    assert tp.at[0] == pytest.approx(at[0], abs=0.06)
    assert tp.at[1] == pytest.approx(at[1], abs=0.06)
    assert (tp.at[2] - at[2] + 180) % 360 - 180 == pytest.approx(0, abs=0.01)
    assert tp.warning() is None


def test_two_point_pose_warns_when_marks_dont_match():
    tp = edit.two_point_pose((0, 0), (312, 0), (100, 100), (396, 100))
    assert tp.model_mm == pytest.approx(312) and tp.mat_mm == pytest.approx(296)
    assert tp.warning().startswith("The two marks are 312 mm apart on the model and 296 mm")
    # The midpoints line up, so each mark is off by half the difference.
    assert tp.at == (92.0, 100.0, 0.0)
    with pytest.raises(ValueError):
        edit.two_point_pose((0, 0), (0, 0), (1, 1), (2, 2))


def test_straighten_maps_corners():
    src = [(10, 200), (300, 210), (290, 20), (20, 15)]
    dst = [(0, 100), (200, 100), (200, 0), (0, 0)]
    m = edit.homography(src, dst)
    for (x, y), (u, v) in zip(src, dst, strict=True):
        p = m @ [x, y, 1]
        assert p[0] / p[2] == pytest.approx(u, abs=1e-6)
        assert p[1] / p[2] == pytest.approx(v, abs=1e-6)
    from PIL import Image

    img = Image.new("RGB", (320, 240), "white")
    out = edit.straighten(img, src, (100, 50), px_per_mm=2)
    assert out.size == (200, 100)


# --- saving ------------------------------------------------------------------------------


@pytest.fixture
def bioglow_copy(tmp_path):
    return edit.copy_field(FIELDS / "bioglow-2026", tmp_path / "field")


@needs_attachments
def test_copy_brings_the_mat_picture_along(bioglow_copy):
    data = safe(bioglow_copy / "environment.yaml")
    image = data["mat"]["image"]
    assert not image.startswith("..")
    assert (bioglow_copy / image).exists()
    load_field_environment(bioglow_copy)


def test_save_without_changes_keeps_the_data(bioglow_copy):
    before = safe(bioglow_copy / "environment.yaml")
    edit.save_changes(bioglow_copy, {})
    assert safe(bioglow_copy / "environment.yaml") == before
    # Comments stay.
    assert "# FLL Challenge BIOGLOW" in (bioglow_copy / "environment.yaml").read_text(encoding="utf-8")


def test_save_round_trip(bioglow_copy):
    before = safe(bioglow_copy / "environment.yaml")
    changes = {
        "models": {"m03": [80.5, 650, 185], "m05": None},
        "areas": {
            "practice": {"kind": "scoring", "name": "Practice box",
                         "points": [[100, 100], [200, 100], [200, 180.5]]},
            "m01-survey-area": None,
        },
        "rules": {"match_seconds": 120, "height_limit_mm": 300, "tokens_start": 4,
                  "token_points": {"0": 0, "1": 5, "2": 10, "3": 20, "4": 40}},
    }
    edit.save_changes(bioglow_copy, changes)
    after = safe(bioglow_copy / "environment.yaml")

    want = before
    for m in want["models"]:
        if m["id"] == "m03":
            m["at"] = [80.5, 650, 185]
        if m["id"] == "m05":
            m.pop("at")
    del want["areas"]["m01-survey-area"]
    want["areas"]["practice"] = {"kind": "scoring", "name": "Practice box",
                                 "points": [[100, 100], [200, 100], [200, 180.5]]}
    want["rules"]["match_seconds"] = 120
    want["rules"]["inspection"]["height_limit_mm"] = 300
    want["rules"]["precision_tokens"]["start"] = 4
    want["rules"]["precision_tokens"]["points"] = {0: 0, 1: 5, 2: 10, 3: 20, 4: 40}
    assert after == want

    # Load, save again with no changes, load: the same data.
    env = load(bioglow_copy).env
    assert env.model("m03").at == (80.5, 650, 185)
    assert env.model("m05").at is None
    assert env.rules.precision_tokens.points_for(3) == 20
    edit.save_changes(bioglow_copy, {})
    assert safe(bioglow_copy / "environment.yaml") == after


def test_save_refuses_a_broken_field(bioglow_copy):
    from robotbench.environment.load import EnvironmentError_

    text = (bioglow_copy / "environment.yaml").read_text(encoding="utf-8")
    with pytest.raises(EnvironmentError_):
        edit.save_changes(bioglow_copy, {"areas": {"bad": {"kind": "scoring", "points": [[0, 0], [1, 1]]}}})
    assert (bioglow_copy / "environment.yaml").read_text(encoding="utf-8") == text


# --- start screen -------------------------------------------------------------------------


def test_season_starters_list_every_season_field():
    from robotbench.studio.project import season_starters

    rows = season_starters()
    labels = [r["label"] for r in rows]
    assert labels[:4] == ["BIOGLOW 2026-27", "UNEARTHED 2025-26", "SUBMERGED 2024-25",
                          "MASTERPIECE 2023-24"]
    assert "Training camp" in labels
    assert rows[0]["key"] == "bioglow"
    assert rows[1]["key"] == "season:unearthed-2025"


def test_new_project_on_a_past_season(tmp_path):
    from robotbench.studio import project as projects

    proj = projects.new_project(tmp_path, "Old season", "season:submerged-2024")
    assert proj.environment() == (FIELDS / "submerged-2024").resolve()
    assert proj.settings["environment_version"] == "SUBMERGED 2024-25"
    assert (proj.root / "robot.tdl.yaml").exists()
    assert not list((proj.root / "attachments").iterdir())
    with pytest.raises(projects.ProjectError):
        projects.new_project(tmp_path, "Bad", "season:../bioglow-2026")


def test_field_editor_words():
    """The editor's words: no "environment" in what a coach reads."""
    from tests.test_ui_words import banned_in, js_strings

    web = ROOT / "src" / "robotbench" / "data" / "web"
    strings = js_strings((web / "fieldeditor.js").read_text(encoding="utf-8"))
    assert banned_in(strings) == []
    assert [s for s in strings if re.search(r"\benvironments?\b", s, re.I)] == []
