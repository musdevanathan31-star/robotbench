"""Build > Try with an attachment open: the robot's motors turn the attachment, and the tip
wobble comes from the gear play between the motor and the tip."""

import asyncio
import shutil
from types import SimpleNamespace

import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
ADB = EXAMPLES / "spike" / "advanced-driving-base"
LIFT_ARM = EXAMPLES / "fll" / "bioglow" / "lift-arm.tdl.yaml"
REL = "attachments/lift-arm.tdl.yaml"


def test_wobble_words():
    from robotbench.studio.trymotor import wobble_words

    text, hint = wobble_words(4.04, 3)
    assert text == ("The tip can move 4 mm before the motor turns it. "
                    "3 gears between the motor and the tip.")
    assert hint == "Fewer gears wobble less."
    assert wobble_words(2.5, 2)[1] == (
        "Move the arm the last few degrees from the same side every time."
    )
    assert wobble_words(0.84, 2) == (
        "The tip can move 0.8 mm before the motor turns it. 2 gears between the motor and the tip.",
        "",
    )
    assert wobble_words(0.0, 0)[0].startswith("The tip moves only when the motor turns.")


@pytest.fixture(scope="module")
def cat():
    from robotbench.parts.catalog import default_catalog

    c = default_catalog()
    try:
        c.library  # noqa: B018
    except FileNotFoundError:
        pytest.skip("LDraw library not in the cache; run `robotbench ldraw fetch`")
    return c


class Client:
    def __init__(self):
        self.sent = []

    async def send(self, msg):
        self.sent.append(msg)

    def of(self, kind):
        return [m for m in self.sent if m["type"] == kind]


@pytest.fixture(scope="module")
def tools(cat, tmp_path_factory):
    """BuildTools with the lift arm open, on the Advanced Driving Base at a start position
    that mounts it on the two red front pins."""
    from robotbench.studio import project
    from robotbench.studio.buildsession import BuildTools
    from robotbench.studio.meshes import MeshStore

    tmp = tmp_path_factory.mktemp("trymotor")
    root = tmp / "proj"
    for f in ("attachments", "programs"):
        (root / f).mkdir(parents=True)
    for p in ADB.glob("*.tdl.yaml"):
        shutil.copy2(p, root / p.name)
    shutil.copy2(LIFT_ARM, root / REL)
    (root / "project.yaml").write_text("project: '0.1'\nname: Test\n", encoding="utf-8")
    project.write_positions(root, [
        {"name": "Lift", "area": "launch-left", "x": 0, "y": 0, "heading": 0,
         "attachments": [{"file": REL, "mount": [
             "{mount: ATT.hang_r, on: front_frame_pin_1.b}",
             "{mount: ATT.hang_l, on: front_frame_pin_2.b}"]}]},
    ])
    proj = project.Project(root.resolve(), "Test", {})
    s = SimpleNamespace(
        project=proj, catalog=cat, meshes=MeshStore(cat, tmp / "meshes"),
        read=lambda rel: proj.path(rel).read_text(encoding="utf-8"), file=REL, shown=None,
    )
    return BuildTools(s)


def _try(tools, msg):
    client = Client()

    async def go():
        await tools.try_motor(client, msg)
        if tools._try_task is not None:
            await tools._try_task

    asyncio.run(go())
    return client


def test_try_lists_the_robots_arm_motor_with_an_attachment_open(tools):
    client = _try(tools, {"cmd": "open"})
    scene = client.of("try_scene")[-1]
    # The front motor turns the arm, named and lettered as the robot's Ports tab shows it.
    assert scene["motors"] == [{"id": "front/motor", "kind": "motor",
                                "label": "front arm motor", "port": "D"}]
    ids = {i["id"] for i in scene["instances"]}
    assert "att1/pivot" in ids and "hub" in ids
    assert all(i["att"] == i["id"].startswith("att1/") for i in scene["instances"])
    wob = client.of("try_wobble")[-1]
    assert wob["motor"] == "front/motor" and wob["gears"] == 4 and wob["mm"] > 0
    assert wob["lo"] and wob["hi"] and wob["lo"].keys() == wob["hi"].keys()


def test_a_motor_move_moves_the_attachment(tools):
    _try(tools, {"cmd": "open"})
    run = tools.trying[1]
    before = run.matrices()
    client = _try(tools, {"cmd": "to", "motor": "front/motor", "angle": 90, "speed": 720})
    moved = {}
    for m in client.of("try_pose"):
        moved.update(m["m"])
    assert abs(run.angle["front/motor"] - 90) < 1e-6
    # The arm turns, and the robot's frame stays where it is.
    assert not np.allclose(moved["att1/pivot"], before["att1/pivot"], atol=1e-4)
    assert "front_frame" not in moved
    assert run.matrices()["front_frame"] == before["front_frame"]
    assert client.of("try_wobble")
    # Sweep goes a quarter turn and back, so the motor ends where it started.
    _try(tools, {"cmd": "sweep", "motor": "front/motor", "speed": 1800})
    assert abs(run.angle["front/motor"] - 90) < 1e-6
    _try(tools, {"cmd": "start", "motor": "front/motor"})
    assert run.angle["front/motor"] == 0 and run.matrices() == before


def test_wobble_of_a_spur_gear_pair_matches_a_hand_calculation(tools):
    from robotbench.export.gltf import C4
    from robotbench.studio.trymotor import backlash_mm

    _try(tools, {"cmd": "open"})
    run = tools.trying[1]
    _try(tools, {"cmd": "start", "motor": "front/motor"})
    # A point 40 LDU (16 mm) from the 36-tooth gear's axle, on the gear. The 28-tooth motor
    # gear drives it, so with the motor still it turns j / r = 0.1 mm / 18 mm, and the
    # point moves 16 mm * 0.1 / 18 = 0.089 mm.
    gear = run.asm.instances["att1/drive_gear"]
    frame = gear.matrix @ gear.part.gear.frame()
    p = frame[:3, 3] + 40 * frame[:3, 0]
    client = _try(tools, {"cmd": "tip", "motor": "front/motor", "id": "att1/drive_gear",
                          "point": list((C4 @ np.array([*p, 1.0]))[:3])})
    wob = client.of("try_wobble")[-1]
    assert backlash_mm() == 0.1
    assert wob["gears"] == 2
    assert wob["mm"] == pytest.approx(16 * 0.1 / 18, abs=0.005)
    assert wob["text"].startswith("The tip can move 0.1 mm")
    # The arm on the pivot axle has both meshes before it: 4 gears, and at least the 20-tooth
    # bevel's own play, 0.1 mm / 10 mm, at its distance from the pivot.
    piv = run.asm.instances["att1/pivot_gear"]
    frame = piv.matrix @ piv.part.gear.frame()
    p = frame[:3, 3] + 100 * frame[:3, 0]
    client = _try(tools, {"cmd": "tip", "motor": "front/motor", "id": "att1/pivot_gear",
                          "point": list((C4 @ np.array([*p, 1.0]))[:3])})
    wob = client.of("try_wobble")[-1]
    assert wob["gears"] == 4
    assert 40 * 0.1 / 10 < wob["mm"] < 40 * (0.1 / 10 + 0.1 / 18)
    run.tip = None
