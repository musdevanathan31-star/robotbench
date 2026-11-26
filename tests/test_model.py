import time

import numpy as np
import pytest

from robotbench.ldraw import model as ldmodel

from .conftest import DATA


def test_mpd_walk(minilib):
    m = ldmodel.load(DATA / "models" / "mini.mpd", library=minilib, use_disk_cache=False)
    parts = [(i.part, i.color, i.step) for i in m.instances]
    assert parts == [
        ("cube.dat", 7, 0),  # top-level 16 becomes light gray
        ("cube.dat", 4, 1),
        ("cube.dat", 0, 1),  # sub.ldr in red
        ("cube.dat", 7, 1),
        ("cube.dat", 0, 1),  # sub.ldr in the inherited color
        ("plate.dat", 14, 2),
    ]
    assert m.missing == {"notapart.dat"}
    # sub.ldr is turned 90 degrees about Y for its second use.
    np.testing.assert_allclose(m.instances[3].matrix[:3, 3], [-40, 0, 0])
    np.testing.assert_allclose(m.instances[4].matrix[:3, 3], [-40, -20, 0])
    lo, hi = m.bbox()
    np.testing.assert_allclose(lo, [-50, -30, -20])
    np.testing.assert_allclose(hi, [50, 30, 20])


def test_loose_geometry_becomes_a_part(minilib):
    m = ldmodel.load_text("3 4 0 0 0 10 0 0 0 10 0\n", "loose.ldr", library=minilib)
    assert [i.part for i in m.instances] == ["loose.ldr#geometry"]
    assert m.mesh("loose.ldr#geometry").triangle_count == 1


@pytest.mark.library
# 42075 embeds its rope as a 200-segment file with no header; it loads as one part.
@pytest.mark.parametrize("name,count", [("42037-1.mpd", 498), ("42075-1.mpd", 518)])
def test_omr_models_load(ldraw, name, count):
    t = time.perf_counter()
    m = ldmodel.load(DATA / "omr" / name, library=ldraw)
    assert len(m.instances) == count
    assert not m.missing
    for inst in m.instances:
        m.mesh(inst.part)
    assert time.perf_counter() - t < 30  # cold cache; a warm cache takes about 0.4 s


@pytest.mark.library
def test_spike_parts_resolve(ldraw):
    for name in (
        "45601c01.dat",
        "54675c01.dat",
        "54696p01c01.dat",
        "37316c01.dat",
        "37308c01.dat",
        "37312c01.dat",
    ):
        assert ldraw.find(name) is not None, name


@pytest.mark.library
def test_cables_hidden_by_default(ldraw):
    text = "1 16 0 0 0 1 0 0 0 1 0 0 0 1 54675c01.dat\n"
    hidden = ldmodel.load_text(text, "a.ldr", library=ldraw)
    shown = ldmodel.load_text(text, "b.ldr", library=ldraw, cables=True)
    a = hidden.mesh("54675c01.dat")
    b = shown.mesh("54675c01.dat")
    assert a.triangle_count < b.triangle_count
    assert b.bbox[1][2] > a.bbox[1][2] + 50  # the cable reaches far along +Z
