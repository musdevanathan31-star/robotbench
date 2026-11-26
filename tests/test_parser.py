import numpy as np

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.parser import parse, parse_color, split_mpd

from .conftest import DATA


def test_line_types_and_quad_split():
    f = parse(
        "0 BFC CERTIFY CCW\n"
        "1 4 1 2 3 1 0 0 0 1 0 0 0 1 Sub File.dat\n"
        "2 24 0 0 0 1 0 0\n"
        "3 16 0 0 0 1 0 0 0 1 0\n"
        "4 16 0 0 0 1 0 0 1 1 0 0 1 0\n"
        "5 24 0 0 0 1 0 0 0 1 0 0 -1 0\n",
        "T.DAT",
    )
    assert f.name == "t.dat"
    assert f.certified
    assert f.tris.shape == (3, 3, 3)  # one triangle plus a quad split in two
    assert f.edges.shape == (1, 2, 3)
    assert f.conds.shape == (1, 4, 3)
    assert f.refs[0].name == "sub file.dat"
    assert f.refs[0].color == 4
    np.testing.assert_array_equal(f.refs[0].matrix[:3, 3], [1, 2, 3])


def test_bfc_state_per_triangle():
    f = parse(
        "0 BFC CERTIFY CW\n"
        "3 16 0 0 0 1 0 0 0 1 0\n"
        "0 BFC CCW\n"
        "3 16 0 0 0 1 0 0 0 1 0\n"
        "0 BFC INVERTNEXT\n"
        "1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\n"
        "1 16 0 0 0 1 0 0 0 1 0 0 0 1 b.dat\n"
    )
    assert f.tri_ccw.tolist() == [False, True]
    assert [r.invert for r in f.refs] == [True, False]


def test_uncertified_and_late_certify():
    assert not parse("3 16 0 0 0 1 0 0 0 1 0\n").certified
    # CERTIFY after geometry doesn't count.
    assert not parse("3 16 0 0 0 1 0 0 0 1 0\n0 BFC CERTIFY\n").certified


def test_malformed_lines_are_skipped():
    f = parse("3 16 0 0 0 1 0 x 0 1 0\n4 16 1 2\n2 24 0 0 0 1 0 0\n")
    assert len(f.tris) == 0 and len(f.edges) == 1


def test_direct_colors():
    assert parse_color("0x2FF0000") == 0x2FF0000
    assert parse_color("#00FF00") == 0x200FF00
    table = ColorTable(None)
    assert table.get(0x2FF0000).rgb == (1.0, 0.0, 0.0)


def test_split_mpd():
    text = (DATA / "models" / "mini.mpd").read_text()
    files = split_mpd(text)
    assert [n for n, _ in files] == ["main.ldr", "sub.ldr"]
    assert "cube.dat" in files[1][1]
    assert split_mpd("1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat")[0][0] == ""


def test_ldconfig():
    table = ColorTable((DATA / "minilib" / "LDConfig.ldr").read_text())
    assert table.get(4).name == "Red"
    assert table.get(47).alpha < 0.6
    assert table.get(383).finish == "CHROME"
    assert table.get(256).edge == table.get(0).rgb  # EDGE given as a color code
    assert table.resolve(16, 4) == table.get(4).rgba
    assert table.resolve(24, 4)[:3] == table.get(4).edge
    assert table.resolve(-(14 + 1), 4)[:3] == table.get(14).edge
