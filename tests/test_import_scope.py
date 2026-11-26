"""Import names belong to the file that declares them."""

import pytest

from .conftest import DATA

pytestmark = pytest.mark.library
FILES = DATA / "imports"


def test_import_named_like_its_own_import_loads(ldraw):
    """field-m15 imports m15-on-dock as m15, and m15-on-dock imports m15.tdl.yaml as m15."""
    from robotbench.tdl.assemble import load

    a = load(FILES / "field-m15.tdl.yaml")
    assert [d.code for d in a.diagnostics if d.severity == "error"] == []
    assert a.instances["m15/dock"].part.name == "beam-9"
    assert a.instances["m15/model/beam"].part.name == "beam-5"
    assert a.instances["m15/model/axle"].matrix is not None


def test_nested_tree_and_outer_tree_stay_apart(ldraw):
    from robotbench.tdl.assemble import load

    a = load(FILES / "field-trees.tdl.yaml")
    assert [d.code for d in a.diagnostics if d.severity == "error"] == []
    assert a.instances["forest/tree/trunk"].part.name == "beam-5"
    assert a.instances["tree/trunk"].part.name == "beam-9"


def test_subassembly_that_uses_itself_stops(ldraw):
    from robotbench.tdl.assemble import loads

    a = loads(
        "tdl: 0.1\nparts:\n  base: {part: beam-5}\n"
        "subassemblies:\n  loop:\n    parts:\n      b: {part: beam-3}\n"
        "    connect:\n      - {use: loop, as: inner}\n"
        "connect:\n  - {use: loop}\n"
    )
    msgs = [d.message for d in a.diagnostics if d.code == "E105"]
    assert msgs == ["Subassembly 'loop' uses itself."]
