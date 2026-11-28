"""BIOGLOW scoring, checked by hand mission by mission on synthetic field states.

Every expected score below was counted from the rulebook (pages 8 to 12) and the Challenge
Updates of October 14, 2026, not from the scoring code. The field state starts with every
declared body of every model standing where environment.yaml places it, and each test moves
the bodies a mission looks at.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from robotbench.environment import geometry as geo
from robotbench.environment.load import load
from robotbench.environment.scoring import Scorer, Watcher, score
from robotbench.environment.state import BodyState, FieldEvent, FieldState, MatchSetup

FOLDER = Path(__file__).parents[1] / "examples" / "environments" / "bioglow-2026"
FLIPPED = np.diag([1.0, -1.0, -1.0])  # turned 180 degrees about x: z points down


@pytest.fixture(scope="module")
def env():
    return load(FOLDER).env


def field(env, docks: dict[str, str] | None = None) -> FieldState:
    """Every declared body at its model's position, standing still since the start."""
    st = FieldState(docks=docks or env.default_docks())
    dock_at = {d.id: env.model(d.model).at for d in env.docks}
    model_at = {m: dock_at[d] for d, m in st.docks.items()}
    for m in env.models:
        at = m.at or model_at.get(m.id) or (200.0, 200.0, 0.0)  # loose pieces start in home
        for i, b in enumerate(m.bodies):
            p = (at[0] + 0.01 * i, at[1], 10.0)  # bodies of one model share a spot
            r = geo.rotation_z(at[2])
            st.add(BodyState(f"{m.id}.{b}", p, r, (8.0, 8.0, 8.0), "model", p, r))
        for j in m.joints:
            st.joints[f"{m.id}.{j}"] = 0.0
    # The M12 support tie starts hung on the tree, away from the post.
    tie = st.bodies["m12.support-tie"]
    tie.position = tie.start_position = (1850.0, 700.0, 60.0)
    return st


def move(st: FieldState, name: str, x: float, y: float, z: float = 10.0, rot=None):
    b = st.bodies[name]
    b.position = (x, y, z)
    if rot is not None:
        b.rotation = rot


def _post_upright(st: FieldState):
    """Where the M12 post's upright 3L arm stands: 32 mm along the post body's -x."""
    import numpy as np

    b = st.bodies["m12.post"]
    return np.asarray(b.rotation, float) @ np.array([-32.0, -1.0, 0.0]) + np.asarray(b.position)


def points(env, st, mission, events=None, setup=None) -> int:
    s = Scorer(env, setup or MatchSetup(docks=st.docks))
    return s.mission(env.mission(mission), st, events or []).points


def test_loads_without_errors(env):
    problems = load(FOLDER).problems
    assert not [p for p in problems if p.severity == "error"], problems
    assert len(env.missions) == 15
    assert {m.id for m in env.missions if m.no_equipment} == {
        "M01",
        "M04",
        "M05",
        "M07",
        "M10",
        "M12",
        "M15",
    }


def test_untouched_field_scores_the_start_position_missions(env):
    st = field(env)
    # Nothing moved: M10 scores both habitats (20). M03's rock is in its start position, but
    # the bonus needs the flag down. Every M02 seed and M04 leaf still touches nothing, which
    # the start field doesn't record as contact, so those are set up per test below.
    for b in ("m02.seed-1", "m02.seed-2", "m02.seed-3"):
        st.touch(b, "m02.stalk")
    for b in ("m04.leaf-1", "m04.leaf-2"):
        st.touch(b, "m04.nest")
    st.touch("m01.drone", "mat")
    st.touch("tree.seed", "tree.trunk")
    result = score(env, st)
    by = {m.id: m.points for m in result.missions}
    assert by == {m: 0 for m in by} | {"M10": 20}


# --- M01 ----------------------------------------------------------------------------------


def test_m01_drone_and_bonus(env):
    st = field(env)
    st.touch("m01.drone", "mat")
    assert points(env, st, "M01") == 0
    st.contacts.clear()
    assert points(env, st, "M01") == 20
    # Bonus: map flipped and the scan marker at least partly in the survey area.
    move(st, "m01-stand.lidar-map", 900, 300, rot=FLIPPED)
    move(st, "m01.scan-marker", 1095, 230)  # straddles the area's right corner
    assert points(env, st, "M01") == 30
    move(st, "m01.scan-marker", 1300, 230)
    assert points(env, st, "M01") == 20
    # The bonus needs the drone off the mat too.
    move(st, "m01.scan-marker", 1059, 220)
    st.touch("m01.drone", "mat")
    assert points(env, st, "M01") == 0


def test_m01_no_equipment_constraint(env):
    st = field(env)
    st.add(BodyState("robot", (1150, 100, 50), kind="robot"))
    st.touch("m01.base", "robot")
    assert points(env, st, "M01") == 0


# --- M02 ----------------------------------------------------------------------------------


def test_m02_ten_per_seed(env):
    st = field(env)
    for b in ("m02.seed-1", "m02.seed-2", "m02.seed-3"):
        st.touch(b, "m02.stalk")
    assert points(env, st, "M02") == 0
    st.contacts.discard(frozenset(("m02.seed-1", "m02.stalk")))
    assert points(env, st, "M02") == 10
    st.contacts.clear()
    assert points(env, st, "M02") == 30
    # No symbol on M02: a seed touching the robot still counts.
    st.add(BodyState("robot", (600, 500, 50), kind="robot"))
    st.touch("m02.seed-2", "robot")
    assert points(env, st, "M02") == 30


# --- M03 ----------------------------------------------------------------------------------


def test_m03_flag_and_rock(env):
    st = field(env)
    st.joints["m03.flag"] = 90
    assert points(env, st, "M03") == 30
    move(st, "m03.rock", 75 + 30, 646)  # 30 mm from the start position
    assert points(env, st, "M03") == 20
    st.joints["m03.flag"] = 20
    assert points(env, st, "M03") == 0
    # The rock back in place with the flag still up earns nothing: the bonus needs the flag.
    move(st, "m03.rock", *st.bodies["m03.rock"].start_position)
    assert points(env, st, "M03") == 0


# --- M04 ----------------------------------------------------------------------------------


def m04_field(env):
    st = field(env)
    for b in ("m04.leaf-1", "m04.leaf-2", "m04.katydid"):
        st.touch(b, "m04.nest")
    # The katydid starts in the marked area next to the nest.
    k = st.bodies["m04.katydid"]
    k.position = k.start_position = (150.0, 990.0, 10.0)
    return st


def test_m04_scores_0_10_30(env):
    st = m04_field(env)
    assert points(env, st, "M04") == 0
    st.contacts.discard(frozenset(("m04.leaf-1", "m04.nest")))
    move(st, "m04.leaf-1", 400, 900)
    assert points(env, st, "M04") == 10
    st.contacts.discard(frozenset(("m04.leaf-2", "m04.nest")))
    move(st, "m04.leaf-2", 420, 900)
    assert points(env, st, "M04") == 30
    # The katydid knocked 30 mm out of its start position: the bonus is lost.
    move(st, "m04.katydid", 165, 975)
    assert points(env, st, "M04") == 10


def test_m04_update_01_katydid_out_of_the_nest_keeps_the_bonus(env):
    # Before Update 01, the bonus was lost if the katydid was ever completely removed from
    # the nest. Now only completely outside the leaf habitat (nest plus marked area) counts.
    st = m04_field(env)
    st.contacts.clear()
    for leaf, x in (("m04.leaf-1", 400), ("m04.leaf-2", 420)):
        move(st, leaf, x, 900)
    k = st.bodies["m04.katydid"]
    k.start_position = (165.0, 975.0, 10.0)  # the referee put it in the marked area
    k.position = k.start_position
    s = Scorer(env, MatchSetup(docks=st.docks))
    assert s.relation(st, "m04.katydid", "m04-nest-space") == "outside"
    assert s.relation(st, "m04.katydid", "m04-habitat-mat") == "completely"
    assert points(env, st, "M04") == 30


def test_m04_update_01_completely_outside_at_any_time_loses_the_bonus(env):
    st = m04_field(env)
    st.contacts.clear()
    for leaf, x in (("m04.leaf-1", 400), ("m04.leaf-2", 420)):
        move(st, leaf, x, 900)
    # The katydid left the habitat at 40 s and was put back by the robot by the end.
    key = "M04.score.1.unless"
    events = [FieldEvent(40.0, "condition", key, True), FieldEvent(41.0, "condition", key, False)]
    assert points(env, st, "M04", events) == 10
    # The robot events FieldWorld logs next to the conditions change nothing.
    robot = [
        FieldEvent(5.0, kind, "m04", bodies=("robot",))
        for kind in ("contact", "stuck", "tipped", "wheel-lift", "snag", "release", "latch")
    ]
    assert points(env, st, "M04", robot + events) == 10
    assert points(env, st, "M04", robot) == 30
    # Partly outside at some time doesn't count as completely outside.
    assert points(env, st, "M04", []) == 30


def test_m04_update_01_zero_only_when_completely_outside_at_the_end(env):
    st = m04_field(env)
    st.contacts.clear()
    for leaf, x in (("m04.leaf-1", 400), ("m04.leaf-2", 420)):
        move(st, leaf, x, 900)
    # Partly outside the habitat at the end: before Update 01 this scored 0, now it scores
    # the leaf points (the katydid isn't in its start position, so no bonus).
    move(st, "m04.katydid", 150, 950)
    r = Scorer(env, MatchSetup(docks=st.docks)).mission(env.mission("M04"), st, [])
    assert r.points == 10 and r.zeroed is None
    # Completely outside at the end: 0 for the mission.
    move(st, "m04.katydid", 600, 800)
    r = Scorer(env, MatchSetup(docks=st.docks)).mission(env.mission("M04"), st, [])
    assert r.points == 0 and "completely outside the leaf habitat" in r.zeroed


def test_m04_watcher_records_the_katydid_leaving(env):
    st = m04_field(env)
    w = Watcher(env)
    events = w.observe(st)
    st.time_s = 40.0
    move(st, "m04.katydid", 600, 800)
    events += w.observe(st)
    st.time_s = 41.0
    move(st, "m04.katydid", 150, 990)
    events += w.observe(st)
    assert [(e.time_s, e.value) for e in events if e.key == "M04.score.1.unless"] == [
        (40.0, True),
        (41.0, False),
    ]


# --- M05 to M09 ---------------------------------------------------------------------------


def test_m05_only_one_of(env):
    st = field(env)
    assert points(env, st, "M05") == 0
    st.joints["m05.root"] = 40
    assert points(env, st, "M05") == 10
    st.joints["m05.root"] = 90
    assert points(env, st, "M05") == 20  # not 30


# The middle of the M06 nest top, where the leaf fragments stand (environment.yaml's
# m06-nest-inside area).
NEST_TOP = (1523.7, 1076.6)


def test_m06_needs_the_ant_and_counts_fragments(env):
    st = field(env)
    nest = NEST_TOP
    for i in (1, 2, 3):
        move(st, f"m06.fragment-{i}", nest[0] + 5 * i, nest[1], 40)
    move(st, "m06.fragment-4", nest[0] + 300, nest[1] - 300)
    assert points(env, st, "M06") == 0  # the ant isn't touching the nest
    # The sled stops where the ant touches the nest, at 48 mm.
    st.joints["m06.ant"] = 40
    assert points(env, st, "M06") == 0
    st.joints["m06.ant"] = 48
    assert points(env, st, "M06") == 30
    move(st, "m06.fragment-4", nest[0], nest[1] + 5, 40)
    assert points(env, st, "M06") == 40


def test_m07_bonus_is_never_scored_in_the_app(env):
    st = field(env)
    st.joints["m07.mycelium"] = 90
    r = Scorer(env, MatchSetup(docks=st.docks)).mission(env.mission("M07"), st, [])
    assert r.points == 20
    assert r.conditions[1].scored is False and r.conditions[1].measured == "Not scored in the app"


def test_m08_vine(env):
    st = field(env)
    assert points(env, st, "M08") == 0
    st.touch("tree.vine", "mat")
    assert points(env, st, "M08") == 30


def test_m09_three_parts(env):
    st = field(env)
    st.touch("tree.seed", "tree.trunk")
    st.joints["tree.platform"] = 85
    assert points(env, st, "M09") == 10
    st.joints["tree.camera-trap"] = 70
    assert points(env, st, "M09") == 20
    st.contacts.clear()
    st.touch("tree.seed", "mat")
    assert points(env, st, "M09") == 30
    st.touch("tree.seed", "tree.vine")  # the vine is part of the tree
    assert points(env, st, "M09") == 20


# --- M10 to M15 ---------------------------------------------------------------------------


def test_m10_habitats_and_no_equipment(env):
    st = field(env)
    assert points(env, st, "M10") == 20
    move(st, "m10-snail.habitat", 1060, 790)
    assert points(env, st, "M10") == 10
    # Touching equipment at the end zeroes the whole mission, even the spider habitat.
    st.add(BodyState("lift-arm.beam", (750, 1000, 30), kind="equipment"))
    st.touch("m10-spider.habitat", "lift-arm.beam")
    r = Scorer(env, MatchSetup(docks=st.docks)).mission(env.mission("M10"), st, [])
    assert r.points == 0 and "touches your equipment" in r.zeroed


def test_m11_root_cover(env):
    st = field(env)
    st.joints["m11.root-cover"] = 90
    assert points(env, st, "M11") == 0  # down but not touching the mat
    st.touch("m11.root-cover", "mat")
    assert points(env, st, "M11") == 20


def test_m12_cane_and_tie(env):
    st = field(env)
    st.joints["m12.cane"] = 110
    assert points(env, st, "M12") == 20
    post = _post_upright(st)
    move(st, "m12.support-tie", 1700, 400)
    assert points(env, st, "M12") == 20
    # Over the frame's flat arm, away from the upright, the tie isn't around the post.
    flat = st.bodies["m12.post"].position
    move(st, "m12.support-tie", flat[0], flat[1], 20)
    assert points(env, st, "M12") == 20
    move(st, "m12.support-tie", post[0], post[1], 20)
    assert points(env, st, "M12") == 30


def test_m13_keystone_species(env):
    st = field(env)
    st.joints["m13.young-trees"] = 70
    assert points(env, st, "M13") == 0  # no team piece
    plat = st.bodies["m13.platform"].position
    st.add(BodyState("piece:keystone-species", (plat[0], plat[1], 80), kind="team-piece"))
    assert points(env, st, "M13") == 30
    st.joints["m13.young-trees"] = 28  # a full push down
    assert points(env, st, "M13") == 30
    st.joints["m13.young-trees"] = 16  # half a push
    assert points(env, st, "M13") == 0
    st.joints["m13.young-trees"] = 0
    assert points(env, st, "M13") == 0


def test_m14_five_each_and_mat_bonus(env):
    st = field(env)
    station = st.bodies["m14.station"].position  # on the city dock by default
    assert st.docks["city"] == "m14"
    move(st, "m02.seed-1", station[0], station[1], 20)
    move(st, "m02.seed-2", station[0] + 20, station[1], 20)
    assert points(env, st, "M14") == 10
    st.touch("m02.seed-1", "mat")
    assert points(env, st, "M14") == 15
    # A seed touching the mat outside the station earns nothing.
    st.touch("m02.seed-3", "mat")
    assert points(env, st, "M14") == 15


def test_m14_station_box_moves_with_the_dock(env):
    docks = {"mine": "m14", "city": "m13", "farm": "m15"}
    st = field(env, docks)
    station = st.bodies["m14.station"].position
    assert station[:2] == pytest.approx(env.model("dock-mine").at[:2], abs=0.1)
    move(st, "m02.seed-1", station[0], station[1], 20)
    assert points(env, st, "M14") == 5


@pytest.mark.parametrize(
    "dock, joint, value, touch",
    [
        ("mine", "m15.canopy", 70, False),
        ("city", "m15.skylight", 30, False),
        ("farm", "m15.hatch", 90, True),
    ],
)
def test_m15_environmental_bonus_by_dock(env, dock, joint, value, touch):
    others = [d for d in ("mine", "city", "farm") if d != dock]
    st = field(env, {dock: "m15", others[0]: "m13", others[1]: "m14"})
    st.joints[joint] = value
    if touch:
        st.touch("m15.hatch", "mat")
    assert points(env, st, "M15") == 20  # 10 for the task, 10 for the matching dock


def test_m15_bonus_only_for_the_dock_need(env):
    st = field(env, {"city": "m15", "mine": "m13", "farm": "m14"})
    st.joints["m15.canopy"] = 70  # the mine dock's need, but the model is on the city dock
    st.joints["m15.hatch"] = 90
    st.touch("m15.hatch", "mat")
    assert points(env, st, "M15") == 20
    st.joints["m15.skylight"] = 30
    assert points(env, st, "M15") == 40  # three tasks and one bonus


# --- precision tokens and the match total -------------------------------------------------


@pytest.mark.parametrize(
    "left, pts", [(6, 50), (5, 50), (4, 35), (3, 25), (2, 15), (1, 10), (0, 0)]
)
def test_precision_tokens(env, left, pts):
    assert score(env, FieldState(), tokens_left=left).token_points == pts


def test_full_field_total(env):
    st = field(env)
    for b in ("m02.seed-1", "m02.seed-2", "m02.seed-3", "m04.leaf-1", "m04.leaf-2"):
        move(st, b, 900 + len(b), 300)
    k = st.bodies["m04.katydid"]
    k.position = k.start_position = (150.0, 990.0, 10.0)
    move(st, "m01-stand.lidar-map", 900, 300, rot=FLIPPED)
    move(st, "m01.scan-marker", 1059, 220)
    st.joints.update(
        {
            "m03.flag": 90,
            "m05.root": 90,
            "m07.mycelium": 90,
            "tree.platform": 90,
            "tree.camera-trap": 90,
            "m11.root-cover": 90,
            "m12.cane": 110,
            "m13.young-trees": 90,
            "m15.canopy": 90,
            "m15.skylight": 30,
            "m15.hatch": 90,
        }
    )
    for a, b in (
        ("tree.vine", "mat"),
        ("m11.root-cover", "mat"),
        ("m12.cane", "m12.tree"),
        ("m15.hatch", "mat"),
    ):
        st.touch(a, b)
    st.joints["m06.ant"] = 48
    nest = NEST_TOP
    for i in range(1, 5):
        move(st, f"m06.fragment-{i}", nest[0] + 3 * i, nest[1], 40)
    post = _post_upright(st)
    move(st, "m12.support-tie", post[0], post[1], 20)
    plat = st.bodies["m13.platform"].position
    st.add(BodyState("piece:keystone-species", (plat[0], plat[1], 80), kind="team-piece"))
    station = st.bodies["m14.station"].position
    # M14 counts the seeds the team collected: the three M02 seeds, the M09 tree seed
    # and the M11 seed.
    for i, name in enumerate(["m02.seed-1", "m02.seed-2", "m02.seed-3", "tree.seed"], 1):
        move(st, name, station[0] + 5 * i, station[1], 20)
        st.touch(name, "mat")
    result = score(env, st, tokens_left=5, inspection_points=20)
    by = {m.id: m.points for m in result.missions}
    assert by == {
        "M01": 30,
        "M02": 30,
        "M03": 30,
        "M04": 30,
        "M05": 20,
        "M06": 40,
        "M07": 20,
        "M08": 30,
        "M09": 30,
        "M10": 20,
        "M11": 20,
        "M12": 30,
        "M13": 30,
        "M14": 40,
        "M15": 40,
    }
    assert result.mission_points == 440
    assert result.total == 440 + 20 + 50
