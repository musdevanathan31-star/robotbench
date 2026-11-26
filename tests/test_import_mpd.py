"""MPD files that embed part definitions, as OMR, Studio and LDCad exports do."""

import pytest

from robotbench.ldraw import model as ldmodel

pytestmark = pytest.mark.library

HEADERLESS_PART = """0 FILE main.ldr
1 16 0 0 0 1 0 0 0 1 0 0 0 1 custom-motor.ldr
1 16 40 0 0 1 0 0 0 1 0 0 0 1 3713.dat
0 FILE custom-motor.ldr
0 Studio low-quality copy of a motor, no LDRAW_ORG header
1 16 0 0 0 1 0 0 0 1 0 0 0 1 4-4cyli.dat
1 16 0 0 0 1 0 0 0 1 0 0 0 1 4-4edge.dat
"""

BUNDLE = """0 FILE main.ldr
1 16 0 0 0 1 0 0 0 1 0 0 0 1 3713.dat
0 FILE 3713.dat
0 copy of the bush with its header stripped
1 16 0 0 0 1 0 0 0 1 0 0 0 1 4-4cyli.dat
0 FILE 4-4cyli.dat
0 copy of a primitive
"""

CABLE = """0 FILE main.ldr
1 16 0 0 0 1 0 0 0 1 0 0 0 1 3713.dat
1 16 0 0 0 1 0 0 0 1 0 0 0 1 u9218.dat
1 16 0 8 0 1 0 0 0 1 0 0 0 1 u9218.dat
"""


def parts(text, ldraw):
    return sorted(i.part for i in ldmodel.load_text(text, "t.mpd", library=ldraw).instances)


def test_headerless_embedded_part_is_one_instance(ldraw):
    assert parts(HEADERLESS_PART, ldraw) == ["3713.dat", "custom-motor.ldr"]


def test_embedded_library_copies_keep_library_kind(ldraw):
    assert parts(BUNDLE, ldraw) == ["3713.dat"]


def test_ribbon_cable_segments_are_skipped(ldraw):
    assert parts(CABLE, ldraw) == ["3713.dat"]
