"""The Match tab: match plans, their problems and timeline, the token rule when a launch is
interrupted, saved results, and a whole three-launch match on the BIOGLOW field."""

from __future__ import annotations

import json
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from robotbench.environment.geometry import Box
from robotbench.studio import match as plans
from robotbench.studio import matchrun

from .conftest import DATA, needs_attachments

EXAMPLES = DATA.parent.parent / "examples"
BIOGLOW = EXAMPLES / "environments" / "bioglow-2026"
MISSIONS = EXAMPLES / "fll" / "bioglow" / "handouts" / "missions.yaml"
TEAM_DOCKS = {"mine": "m13", "farm": "m14", "city": "m15"}


@pytest.fixture(scope="module")
def env():
    from robotbench.environment.load import load

    return load(BIOGLOW).env


def _positions():
    def pos(name, area, att):
        return {
            "name": name,
            "area": area,
            "x": 200,
            "y": 120,
            "heading": 90,
            "attachments": [{"file": f"attachments/{att}.tdl.yaml"}],
            "program": f"{att[:3]}.llsp3",
        }

    return [
        pos("M01 push bar", "launch-left", "m01-drone-survey"),
        pos("M03 push frame", "launch-left", "m03-flip-the-rock"),
        pos("M06 rear bumper", "launch-right", "m06-leafcutter-frenzy"),
    ]


def _plan(*rows) -> plans.MatchPlan:
    return plans.MatchPlan("Test", [plans.LaunchRow(**r) for r in rows])


# --- plans ---------------------------------------------------------------------------------


def test_plan_problems_come_from_the_rules_engine(env):
    pos = _positions()
    ok = _plan(
        {"position": "M01 push bar", "comes_back_to": "home-left", "seconds": 20},
        {"position": "M03 push frame", "comes_back_to": "stop", "seconds": 30},
    )
    assert plans.problems(env, ok, pos) == []

    # The M03 frame waits in right home, and launch 2 starts on the left.
    ok.equipment_home = {"attachments/m03-flip-the-rock.tdl.yaml": "home-right"}
    texts = [p["text"] for p in plans.problems(env, ok, pos)]
    assert texts == [
        "Launch 2 starts in the left launch area, and the m03-flip-the-rock is in right home."
    ]

    # Launch 2 starts on the right after launch 1 came back left, launch 1 stops in place
    # with a launch after it, and a start position that isn't in positions.yaml.
    bad = _plan(
        {"position": "M01 push bar", "comes_back_to": "stop"},
        {"position": "M06 rear bumper", "comes_back_to": "home-right"},
        {"position": "Gone", "comes_back_to": "stop"},
    )
    out = plans.problems(env, bad, pos)
    assert {
        "launch": 1,
        "text": "Launch 1 stops in place, which only the last launch can do.",
    } in out
    assert {
        "launch": 2,
        "text": "Launch 2 starts in the right launch area, and launch 1 stops in place.",
    } in out
    assert {"launch": 3, "text": "Launch 3 has no start position. Pick one."} in out


def test_timeline_totals_and_over_time(env):
    plan = _plan(
        {"position": "M01 push bar", "seconds": 40, "measured": True},
        {"position": "M03 push frame", "change_s": 10, "seconds": None},
        {"position": "M06 rear bumper", "change_s": 12, "seconds": 100},
    )
    tl = plans.timeline(env, plan)
    assert tl["length"] == 150
    # The first launch has no change before it, and a launch not run yet takes no time.
    assert tl["total"] == pytest.approx(40 + 10 + 0 + 12 + 100)
    assert tl["over"] == pytest.approx(12)
    kinds = [(b["kind"], b["launch"], b["start"]) for b in tl["blocks"]]
    assert kinds == [
        ("launch", 1, 0.0),
        ("change", 2, 40.0),
        ("launch", 2, 50.0),
        ("change", 3, 50.0),
        ("launch", 3, 62.0),
    ]
    assert tl["blocks"][2]["known"] is False
    texts = [p["text"] for p in plans.problems(env, plan, _positions())]
    assert "The plan is 162 s, 12 s over the match length." in texts


@needs_attachments
def test_plan_file_round_trip_and_starter(tmp_path):
    from ruamel.yaml import YAML

    from robotbench.studio.project import write_positions

    plan = _plan(
        {"position": "M01 push bar", "starts": "buttons", "buttons": ["right", "center"]},
        {"position": "M03 push frame", "comes_back_to": "stop", "seconds": 7.5, "measured": True},
    )
    plan.docks = dict(TEAM_DOCKS)
    plan.random_changes = {"preset": "practice-table", "levels": {"dusty_wheels": "a-lot"}}
    f = plans.free_file(tmp_path, "My match")
    assert f == "my-match.yaml"
    plans.write_plan(tmp_path, f, plan)
    back = plans.read_plan(tmp_path, f)
    assert back.to_dict() == plan.to_dict()
    assert back.launches[0].buttons == ["right", "center"]
    assert plans.list_plans(tmp_path) == [{"file": f, "name": "Test"}]
    assert plans.free_file(tmp_path, "My match") == "my-match-2.yaml"

    # The BIOGLOW starter: three launches from the left launch area that fit in 150 s.
    missions = YAML().load(MISSIONS.read_text(encoding="utf-8"))
    rows = []
    for key in ("m01", "m03", "m09"):
        m = missions[key]
        for run in m["runs"]:
            rows.append({"name": f"{m['code']} {run['name']}", "area": "launch-left"})
    write_positions(tmp_path, rows)
    name = plans.seed_starter(tmp_path, missions, TEAM_DOCKS)
    starter = plans.read_plan(tmp_path, name)
    assert [r.position for r in starter.launches] == [
        "M03 push frame",
        "M09 ramps",
        "M01 push bar",
    ]
    assert [r.comes_back_to for r in starter.launches] == ["home-left", "home-left", "stop"]
    assert all(r.seconds and not r.measured for r in starter.launches)
    assert plans.rules_plan(None, starter, []).launches  # works without an environment
    assert sum(r.seconds for r in starter.launches) + 16 < 150


@needs_attachments
def test_new_bioglow_project_gets_the_starter_plan(tmp_path):
    from robotbench.studio.project import new_project

    proj = new_project(tmp_path, "Team", "bioglow")
    assert plans.list_plans(proj.root) == [
        {"file": "three-launches-left-side.yaml", "name": plans.STARTER_NAME}
    ]
    assert (proj.root / "results").is_dir()


def test_start_presses_and_random_changes():
    row = plans.LaunchRow("x", starts="buttons", buttons=["right", "center"])
    p = matchrun.press_plan(row)
    assert [(b, d) for _, b, d in p] == [
        ("right", True),
        ("right", False),
        ("center", True),
        ("center", False),
    ]
    assert matchrun.press_plan(plans.LaunchRow("x")) == []
    pytest.importorskip("mujoco")
    ch, waiting = matchrun.field_changes_for({"dusty_wheels": "a-lot", "bumpy_mat": "a-little"})
    assert ch.tire_grip == pytest.approx(0.70)
    assert ch.start_xy_mm == 0
    assert waiting == ["Bumpy mat"]


# --- the token rule and the saved result ---------------------------------------------------


def _match(tmp_path, plan):
    return matchrun.MatchRun(
        tmp_path, "test.yaml", plan, _positions(), BIOGLOW, None, None, None, seed=1
    )


def _launch(result_s, ended_in=None, left_home=True, frames=None):
    run = SimpleNamespace(
        result=SimpleNamespace(reason="finished", message="", seconds=result_s),
        ended_in=ended_in,
        left_home=left_home,
        world=SimpleNamespace(hub_world=None),
        frames=frames or [],
        lock=threading.Lock(),
    )
    run.started_message = lambda: {"type": "run_started", "instances": []}
    run.done_message = lambda: {"type": "run_done", "reason": "finished"}
    return run


def test_interruption_costs_a_token(tmp_path, monkeypatch):
    plan = _plan(
        {"position": "M01 push bar", "comes_back_to": "home-left"},
        {"position": "M03 push frame", "comes_back_to": "home-left"},
        {"position": "M01 push bar", "comes_back_to": "stop"},
    )
    mr = _match(tmp_path, plan)
    mr.launches = mr._records()
    assert mr.tokens.left == 6
    # The program ends with the robot out on the field, far from home.
    out = [Box((1200.0, 600.0, 50.0), (80.0, 90.0, 50.0), np.eye(3), "robot")]
    monkeypatch.setattr(matchrun, "robot_boxes", lambda world: out)
    r1 = mr.launches[0]
    r1.seconds = 12.0
    assert mr._ending(r1, _launch(12.0)) == "home-left"
    assert r1.kind == "interrupted" and r1.token_lost
    assert mr.tokens.left == 5
    assert mr.tokens.line() == "Precision tokens 5 left, 50 points"

    # A launch that comes back by itself loses nothing.
    r2 = mr.launches[1]
    assert mr._ending(r2, _launch(9.0, ended_in="home-left")) == "home-left"
    assert r2.kind == "home" and mr.tokens.left == 5

    # The last launch is set to stop in place: no token lost.
    r3 = mr.launches[2]
    assert mr._ending(r3, _launch(20.0)) == "stop"
    assert r3.kind == "stop" and mr.tokens.left == 5

    # The same robot stopped out on the field when it isn't the last launch costs a token.
    mr.launches[2].comes_back_to = "home-left"
    assert mr._ending(mr.launches[2], _launch(20.0)) == "home-left"
    assert mr.tokens.left == 4


class FakeField:
    """The FieldWorld calls the referee uses. Bodies that are part of a larger model
    raise ValueError, as FieldWorld.move_body and remove_body do."""

    def __init__(self, whole=()):
        self.whole = set(whole)
        self.moved, self.removed = {}, []

    def owner_names(self):
        return ["robot", "m02", "m04", "m14-seeds", "m14-seeds.seed-1"]

    def pose_of(self, name):
        return (500.0, 500.0, 90.0)

    def _check(self, name):
        if "." in name and name not in self.whole:
            raise ValueError(f"'{name}' is part of a model")

    def move_body(self, name, pose, start=True):
        self._check(name)
        self.moved[name] = pose

    def remove_body(self, name):
        self._check(name)
        self.removed.append(name)

    def removed_bodies(self):
        return list(self.removed)

    def loose_bodies(self):
        return sorted(n for n in self.whole if n.startswith("m02.seed-"))


def test_referee_setup_moves_the_bodies_it_can(tmp_path):
    plan = _plan({"position": "M01 push bar", "comes_back_to": "home-left"})
    plan.referee = "random"
    mr = _match(tmp_path, plan)
    w = FakeField(whole={"m02.stalk"})
    mr._referee_setup(w)
    # The stalk faces one way or the other, so it stays put or turns 180 degrees.
    x, y, h = w.moved["m02.stalk"]
    assert (x, y) == (500.0, 500.0) and h in (90.0, 270.0)
    assert set(w.moved) == {"m02.stalk"}
    assert mr.notes[0].startswith("Before the match, the M02 stalk ")
    assert mr.notes[1] == (
        "The app can't move the M04 katydid, M04 leaf-1 and M04 leaf-2 on their own "
        "yet, so they started at the usual spot."
    )
    # The same seed draws the same setup.
    again = _match(tmp_path, plan)
    w2 = FakeField(whole={"m02.stalk"})
    again._referee_setup(w2)
    assert w2.moved == w.moved


def test_referee_takes_held_pieces(tmp_path):
    plan = _plan({"position": "M01 push bar", "comes_back_to": "home-left"})
    mr = _match(tmp_path, plan)
    rec = mr._records()[0]
    w = FakeField()
    # A team piece and a model whose Dual Lock let go go to the referee. A model still held
    # to the mat stays, and a body that is part of a larger model can't be taken off.
    mr.events = [{"kind": "release", "time_s": 2.0, "model": "m03"}]
    mr._referee_takes(rec, w, ["piece:jig", "m03", "m07", "m03.rock"])
    assert w.removed == ["piece:jig", "m03"]
    assert mr.notes[0] == (
        "Launch 1: the referee took the team piece jig and M03 Flip the Rock off the field."
    )
    assert mr.notes[1].startswith("Launch 1: the robot held the M03 rock when it was")


def test_result_is_saved_in_results(tmp_path):
    plan = _plan(
        {"position": "M01 push bar", "comes_back_to": "home-left"},
        {"position": "M03 push frame", "comes_back_to": "stop"},
    )
    mr = _match(tmp_path, plan)
    mr.launches = mr._records()
    frames = [{"t": 0.0, "g": []}, {"t": 0.033, "g": []}]
    mr.launches[0].run = _launch(5.0, frames=frames)
    mr.launches[0].kind, mr.launches[0].text = "home", "Back in left home at 5.0 s"
    mr.launches[0].seconds = 5.0
    mr.launches[0].events = ["Hit M01 Drone Survey at 2.1 s", "Tipped over at 4.0 s"]
    mr.launches[1].kind, mr.launches[1].text = "not-run", "Not run"
    mr.clock = 5.0
    mr.tokens.lose("test")
    mr.result = mr._result()
    folder = mr.save()
    assert folder.parent == tmp_path / "results"
    saved = json.loads((folder / "result.json").read_text(encoding="utf-8"))
    assert saved["tokens"] == {"start": 6, "left": 5, "points": 50}
    assert saved["time_used"] == 5.0
    assert saved["launches"][0]["replay"] == "launch-1"
    assert saved["launches"][1]["replay"] is None
    assert saved["launches"][0]["events"][1] == "Tipped over at 4.0 s"
    assert saved["launches"][1]["events"] == []
    trace = json.loads((folder / "launch-1" / "trace.json").read_text(encoding="utf-8"))
    assert trace["frames"] == frames
    assert matchrun.list_results(tmp_path)[0]["folder"] == folder.name
    assert matchrun.read_result(tmp_path, folder.name)["name"] == "Test"


# --- a whole match on the field -------------------------------------------------------------


@pytest.mark.slow
def test_three_launch_match_carries_the_field_over(tmp_path, ldraw, monkeypatch):
    pytest.importorskip("mujoco")
    missing = matchrun.physics_ready()
    if missing:
        pytest.skip(missing)
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import field, live
    from robotbench.studio.project import new_project, read_positions

    proj = new_project(tmp_path, "Match", "bioglow")
    root = proj.root
    file = plans.list_plans(root)[0]["file"]
    plan = plans.read_plan(root, file)
    cat = default_catalog()
    robots = {}

    def robot_for(att):
        if att not in robots:
            robots[att] = live.load_robot(root / "robot.tdl.yaml", cat, None, att, root)
        return robots[att]

    sims = {}

    def sim_for(rob):
        if "s" not in sims:
            sims["s"] = live.FieldSim(rob, field.physics_environment(BIOGLOW, TEAM_DOCKS))
        return sims["s"]

    # Record the field at each robot swap, and count the field resets.
    swaps = []
    resets = []
    use_robot = live.FieldSim.use_robot

    def recording(self, robot, pose=None):
        before = self.world.field_body_poses().copy()
        use_robot(self, robot, pose)
        if pose is not None:
            swaps.append((before, self.world.field_body_poses().copy(), robot))

    monkeypatch.setattr(live.FieldSim, "use_robot", recording)
    mr = matchrun.MatchRun(
        root,
        file,
        plan,
        read_positions(root),
        BIOGLOW,
        robot_for,
        sim_for,
        lambda r: field.reference(r.asm, r.mech),
        seed=5,
    )
    reset = None

    def wrap_reset():
        nonlocal reset
        w = sims["s"].world
        if reset is None:
            reset = w.reset

            def counted(*a, **kw):
                resets.append(kw.get("docks"))
                return reset(*a, **kw)

            w.reset = counted

    orig_sim_for = mr.sim_for

    def sim_and_count(rob):
        sim = orig_sim_for(rob)
        wrap_reset()
        return sim

    mr.sim_for = sim_and_count
    mr.begin()
    t0 = time.perf_counter()
    while mr.state != "done" and time.perf_counter() - t0 < 900:
        time.sleep(0.2)
    assert mr.state == "done", mr.status
    assert mr.error is None, mr.error
    r = mr.result
    assert [x["kind"] for x in r["launches"]] != ["not-run"] * 3
    assert all(x["kind"] not in ("", "error", "not-run") for x in r["launches"]), r["launches"]
    # One reset for the whole match, with the plan's docks.
    assert resets == [TEAM_DOCKS]
    # Launches 2 and 3 put another robot on the same field, and every mission model kept
    # its place through the swap, to 0.1 LDU (0.04 mm). Models on a soft Dual Lock hold
    # settle by a few micrometers.
    assert len(swaps) == 2
    for before, after, _robot in swaps:
        assert np.abs(before - after).max() < 0.1
    assert swaps[0][2] is not swaps[1][2]
    # The match clock is program time plus the two 8 s changes.
    launched = [x for x in r["launches"]]
    assert launched[1]["start_s"] == pytest.approx(launched[0]["seconds"] + 8.0, abs=0.01)
    assert r["time_used"] == pytest.approx(sum(x["seconds"] for x in launched) + 16.0, abs=0.05)
    assert r["tokens"]["left"] == 6 - sum(1 for x in launched if x["token_lost"])
    assert r["total"] == r["mission_points"] + r["inspection_points"] + r["tokens"]["points"]
    folder = mr.save()
    assert (folder / "launch-3" / "trace.json").exists()


# --- plain words for students ----------------------------------------------------------------


def test_program_and_attachment_labels():
    assert plans.program_label("m01.llsp3") == "Program M01"
    assert plans.program_label("m11_run2.llsp3") == "Program M11 run 2"
    assert plans.program_label(None) == "No program"
    assert plans.attachment_label("attachments/m01-drone-survey.tdl.yaml") == (
        "M01 drone survey attachment"
    )
    assert plans.attachment_label("attachments/lift-arm.tdl.yaml") == "Lift arm attachment"


def _said(env, st) -> dict[str, list[str]]:
    """Each BIOGLOW mission's conditions in plain words, scored on the field state st."""
    from robotbench.environment.scoring import score
    from robotbench.environment.state import MatchSetup

    setup = MatchSetup(docks=st.docks)
    sc = score(env, st, [], setup)
    missions = [
        {
            "id": m.id,
            "zeroed": m.zeroed,
            "conditions": [
                {"text": c.text, "passed": c.passed, "measured": c.measured} for c in m.conditions
            ],
        }
        for m in sc.missions
    ]
    plans.explain_missions(env, setup, st, [], missions)
    return {m["id"]: [c["said"] for c in m["conditions"]] for m in missions}


def test_conditions_in_plain_words(env):
    from .test_environment_bioglow import field

    st = field(env)
    said = _said(env, st)
    assert said["M10"] == ["The spider habitat didn't move.", "The snail habitat didn't move."]
    assert said["M12"][1] == "The support tie isn't around the post."
    # Nothing touches in this field, so the drone is off the mat and the vine isn't on it.
    assert said["M01"][0] == "The drone isn't touching the mat."
    assert said["M08"] == ["The vine isn't touching the mat."]
    st.touch("m01.drone", "mat")
    assert _said(env, st)["M01"][0] == "The drone is still touching the mat."
    st.joints.pop("m03.flag")
    said = _said(env, st)
    assert said["M03"][0] == "The app can't tell where the flag is yet."
    words = " ".join(s for v in said.values() for s in v)
    for internal in ("m10-", "m12.", " mm ", " deg", "isn't on the field", " of 0"):
        assert internal not in words
    assert all(s for v in said.values() for s in v)


def test_moved_model_in_plain_words(env):
    from .test_environment_bioglow import field, move

    st = field(env)
    b = st.bodies["m10-spider.habitat"]
    move(st, "m10-spider.habitat", b.position[0] + 40, b.position[1])
    assert _said(env, st)["M10"][0] == "The spider habitat moved 4 cm from where it started."


def test_launch_flags_round_trip():
    row = plans.LaunchRow.from_dict({"position": "M01 push bar", "ends_away": True})
    assert row.ends_away and not row.starts_outside
    plan = plans.MatchPlan("P", [row, plans.LaunchRow("M03 push frame")])
    out = plan.to_dict()["launches"]
    assert out[0]["ends_away"] is True and "starts_outside" not in out[0]
    assert "ends_away" not in out[1]


def test_first_touch_event_in_plain_words():
    assert plans.event_words("Hit the wall at 0.0 s") == "Started touching the wall."
    assert plans.event_words("Hit M07 Humongous Fungus at 12.4 s") == (
        "Hit M07 Humongous Fungus at 12.4 s"
    )


def test_referee_takes_a_loose_seed(tmp_path):
    """A loose piece split off a held model goes to the referee on its own."""
    plan = _plan({"position": "M01 push bar", "comes_back_to": "home-left"})
    mr = _match(tmp_path, plan)
    rec = mr._records()[0]
    w = FakeField(whole={"m02.seed-1"})
    mr._referee_takes(rec, w, ["m02.seed-1", "m02.stalk"])
    assert w.removed == ["m02.seed-1"]
    assert mr.notes[0].startswith("Launch 1: the referee took the ")
