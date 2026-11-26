import numpy as np
import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
pytestmark = pytest.mark.library


@pytest.fixture(scope="module")
def reduction(ldraw):
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml")
    return a, analyze(a)


@pytest.fixture(scope="module")
def four_bar(ldraw):
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "mechanisms" / "four-bar.tdl.yaml")
    return a, analyze(a)


def _by_name(mech, frames):
    return {mech.group_name(g): frames.body_angle(g) for g in range(len(mech.bodies))}


def test_reduction_output_turns_at_one_fifteenth(reduction):
    from robotbench.solve.kinematics import simulate

    asm, mech = reduction
    fr = simulate(mech, {"motor": 1050}, seconds=1.0, fps=20)
    ang = _by_name(mech, fr)
    assert abs(ang["in_axle"][-1]) == pytest.approx(1050, rel=1e-3)
    assert abs(ang["out_axle"][-1]) == pytest.approx(70, rel=1e-3)
    assert fr.max_drift < 0.01


def test_four_bar_full_turn(four_bar):
    from robotbench.solve.kinematics import simulate

    asm, mech = four_bar
    fr = simulate(mech, {"crank_axle": 360}, seconds=1.0, fps=30)
    ang = _by_name(mech, fr)
    assert ang["crank_axle"][-1] == pytest.approx(360, abs=0.5)
    rocker = ang["rocker"]
    assert rocker.max() - rocker.min() > 20  # it swings
    assert abs(rocker[-1]) < 0.5  # and comes back after one crank turn
    assert fr.max_drift < 0.05


def test_glb_has_animation(reduction, tmp_path):
    import pygltflib

    from robotbench.export.gltf import export_glb, write_viewer
    from robotbench.solve.kinematics import simulate

    asm, mech = reduction
    fr = simulate(mech, {"motor": 500}, seconds=0.5, fps=10)
    out = export_glb(asm, tmp_path / "r.glb", fr)
    g = pygltflib.GLTF2().load(str(out))
    assert len(g.animations) == 1 and g.animations[0].channels
    times = g.accessors[g.animations[0].samplers[0].input]
    assert times.count == len(fr.times)
    page = write_viewer(out, tmp_path / "r.html", "Reduction")
    text = page.read_text(encoding="utf-8")
    assert "__GLB_BASE64__" not in text and "three@0.160.0" in text


def test_still_glb_without_frames(reduction, tmp_path):
    import pygltflib

    from robotbench.export.gltf import export_glb

    asm, _ = reduction
    g = pygltflib.GLTF2().load(str(export_glb(asm, tmp_path / "s.glb")))
    assert not g.animations
    assert len([n for n in g.nodes if n.mesh is not None]) == len(asm.placements())
    assert np.isfinite(g.nodes[0].matrix).all()
