import numpy as np
import pytest

from robotbench.ldraw import model as ldmodel
from robotbench.ldraw.colors import ColorTable
from robotbench.render.offscreen import render_file, render_model
from robotbench.render.scene import VIEWS, Outlines, View, fit_view

from .conftest import DATA, OUTPUT, compare_golden


def _mini(minilib):
    return ldmodel.load(DATA / "models" / "mini.mpd", library=minilib, use_disk_cache=False)


def test_fit_view_contains_points():
    pts = np.array([[x, y, z] for x in (-50, 50) for y in (-10, 30) for z in (-20, 20)], float)
    for name in VIEWS:
        for persp in (False, True):
            v = fit_view(pts, name, 4 / 3, perspective=persp)
            fwd = v.forward
            right = np.cross(fwd, v.up)
            right /= np.linalg.norm(right)
            up = np.cross(right, fwd)
            rel = pts - v.eye
            depth = rel @ fwd
            assert (depth > 0).all()
            x, y = rel @ right, rel @ up
            if persp:
                h = 2 * np.tan(np.radians(15))
                x, y = x / depth / (h * 4 / 3 / 2), y / depth / (h / 2)
            else:
                rel_t = pts - v.target
                x = (rel_t @ right) / (v.extent[0] / 2)
                y = (rel_t @ up) / (v.extent[1] / 2)
            assert np.abs(x).max() <= 1.0 + 1e-9 and np.abs(y).max() <= 1.0 + 1e-9, name


def test_conditional_lines_follow_the_view(minilib):
    m = ldmodel.load_text("1 16 0 0 0 1 0 0 0 1 0 0 0 1 cube.dat\n", "c.ldr", library=minilib)
    outlines = Outlines(m, ColorTable(minilib.ldconfig))
    assert len(outlines.conds) == 1

    # The conditional line runs along the cube's top front edge, which in scene coordinates
    # is y = 10, z = 10. Seen from in front and slightly below, only the front face shows,
    # so the edge is a silhouette. Seen from in front and above, both faces show.
    def view(direction):
        d = np.array(direction, float)
        return View(
            eye=50 * d / np.linalg.norm(d),
            target=np.zeros(3),
            up=np.array([0.0, 1, 0]),
            perspective=False,
            extent=(40, 40),
        )

    assert outlines.visible_conditionals(view([0, -0.3, 1])).all()
    assert not outlines.visible_conditionals(view([0, 0.5, 1])).any()


@pytest.mark.gpu
def test_golden_mini(minilib, gpu):
    m = _mini(minilib)
    img = render_model(m, view="iso", size=(320, 240))
    assert img.shape == (240, 320, 4)
    compare_golden(img, "mini_iso")


@pytest.mark.gpu
def test_golden_mini_top_perspective(minilib, gpu):
    m = _mini(minilib)
    img = render_model(m, view="top", size=(320, 240), perspective=True)
    compare_golden(img, "mini_top_persp")


@pytest.mark.gpu
@pytest.mark.library
def test_golden_spike_sample(ldraw, gpu):
    m = ldmodel.load(DATA / "models" / "spike_sample.ldr", library=ldraw)
    img = render_model(m, view="iso", size=(480, 360))
    compare_golden(img, "spike_sample_iso")


@pytest.mark.gpu
@pytest.mark.library
def test_m1_exit_500_part_model_under_5_s(ldraw, gpu):
    # Warm the mesh cache first; the exit criterion is about rendering, not first-time
    # flattening.
    m = ldmodel.load(DATA / "omr" / "42037-1.mpd", library=ldraw)
    for inst in m.instances:
        m.mesh(inst.part)
    stats = render_file(DATA / "omr" / "42037-1.mpd", OUTPUT / "42037_iso.png", size=(1280, 960))
    assert stats["instances"] == 498
    assert stats["timing"]["total"] < 5.0, stats["timing"]


def test_view_direction_accepts_azimuth_and_elevation():
    from robotbench.render.scene import view_direction

    d, up = view_direction("0,0")
    assert np.allclose(d, [0, 0, 1]) and np.allclose(up, [0, 1, 0])
    d, _ = view_direction("90,0")
    assert np.allclose(d, [1, 0, 0])
    d, up = view_direction("0,90")
    assert np.allclose(d, [0, 1, 0]) and np.allclose(up, [0, 0, -1])
    iso = np.array(VIEWS["iso"][0])
    d, _ = view_direction("45,30")
    assert np.dot(d, iso / np.linalg.norm(iso)) > 0.99
    with pytest.raises(ValueError):
        view_direction("sideways")


def test_leocad_camera_angles_follow_view():
    from robotbench.render.leocad import camera_angles

    assert np.allclose(camera_angles("front"), (0, 0), atol=1e-6)
    assert np.allclose(camera_angles("40,30"), (30, 40), atol=1e-6)
    assert np.allclose(camera_angles("right"), (0, 90), atol=1e-6)
