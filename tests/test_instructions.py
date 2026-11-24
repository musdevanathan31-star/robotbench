import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
pytestmark = pytest.mark.library


def test_part_steps_without_markers(ldraw):
    from technik.render.instructions import part_steps
    from technik.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml")
    steps = part_steps(a)
    assert steps["frame_l"] == 0
    assert steps["frame_r"] == 0  # first statement places both frames and the input axle
    assert steps["g8a"] < steps["g24"] < steps["crank"]


def test_selection_and_faded_colors(ldraw):
    from technik.ldraw.colors import ColorTable
    from technik.render.instructions import faded, selection_model
    from technik.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml")
    m = selection_model(a, {"g24"})
    gray = sum(1 for i in m.instances if i.color == 0x2D4D4D4)
    assert gray == len(m.instances) - 1
    t = ColorTable(ldraw.ldconfig)
    assert faded(t, 0) != 0 and faded(t, 0) >= 0x2000000


@pytest.mark.gpu
def test_build_pdf(gpu, tmp_path):
    from technik.render.instructions import build_pdf
    from technik.tdl.assemble import load

    out = build_pdf(load(EXAMPLES / "reduction.tdl.yaml"), tmp_path / "steps.pdf")
    data = out.read_bytes()
    assert data.startswith(b"%PDF") and data.count(b"/Type /Page") >= 10
