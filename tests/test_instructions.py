import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
pytestmark = pytest.mark.library


def test_part_steps_without_markers(ldraw):
    from robotbench.render.instructions import part_steps
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml")
    steps = part_steps(a)
    assert steps["frame_l"] == 0
    assert steps["frame_r"] == 0  # first statement places both frames and the input axle
    assert steps["g8a"] < steps["g24"] < steps["crank"]


def test_selection_and_faded_colors(ldraw):
    from robotbench.ldraw.colors import ColorTable
    from robotbench.render.instructions import faded, selection_model
    from robotbench.tdl.assemble import load

    a = load(EXAMPLES / "reduction.tdl.yaml")
    m = selection_model(a, {"g24"})
    gray = sum(1 for i in m.instances if i.color == 0x2D4D4D4)
    assert gray == len(m.instances) - 1
    t = ColorTable(ldraw.ldconfig)
    assert faded(t, 0) != 0 and faded(t, 0) >= 0x2000000


@pytest.mark.gpu
def test_build_pdf(gpu, tmp_path):
    from robotbench.render.instructions import build_pdf
    from robotbench.tdl.assemble import load

    out = build_pdf(load(EXAMPLES / "reduction.tdl.yaml"), tmp_path / "steps.pdf")
    data = out.read_bytes()
    assert data.startswith(b"%PDF") and data.count(b"/Type /Page") >= 10


def test_placed_part_arrives_in_its_place_step(ldraw):
    from robotbench.parts.catalog import Catalog
    from robotbench.render.instructions import part_steps
    from robotbench.tdl.assemble import build
    from robotbench.tdl.parse import parse_text

    text = (
        "tdl: 0.1\nparts:\n  beam: {part: beam-5}\n  pin: {part: pin-friction}\n"
        "  loose: {part: beam-3}\nconnect:\n  - {insert: pin.a, into: beam.hole[1], step: true}\n"
        "  - {step: true}\n  - {place: loose, pose: {pos: [0, -3, 0]}, step: true}\n"
    )
    doc, diags = parse_text(text)
    steps = part_steps(build(doc, Catalog(ldraw), diags))
    assert steps["loose"] == 3
    assert steps["pin"] == 1
