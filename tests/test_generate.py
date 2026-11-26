import numpy as np
import pytest


def test_generated_parts_are_closed_and_outward():
    from robotbench.generate.parts import axle, beam, gear, pin

    for p in (beam(5), beam(3, "thin"), axle(4), axle(3, "end"), pin(), pin(length=3), gear(16)):
        assert p.volume() > 0, p.name
        # Every edge is shared by exactly two faces: the mesh is closed.
        edges = {}
        for a, b, c in p.faces:
            for e in ((a, b), (b, c), (c, a)):
                key = tuple(sorted(e))
                edges[key] = edges.get(key, 0) + 1
        assert set(edges.values()) == {2}, p.name


def test_dat_parses_with_the_ldraw_parser():
    from robotbench.generate.parts import beam
    from robotbench.ldraw.parser import parse

    p = beam(3)
    f = parse(p.dat(), "gen-beam-3.dat")
    assert f.certified and len(f.tris) == len(p.faces) and len(f.edges) > 0


def test_gear_teeth_connector():
    from robotbench.generate.parts import gear

    g = gear(40)
    teeth = next(c for c in g.connectors if c.kind == "gear")
    assert teeth.teeth == 40 and teeth.radius == pytest.approx(50)


def test_import_needs_a_sidecar(tmp_path):
    import trimesh

    from robotbench.generate.parts import import_mesh

    stl = tmp_path / "block.stl"
    trimesh.creation.box((8, 8, 8)).export(stl)
    with pytest.raises(ValueError):
        import_mesh(stl, None)
    side = tmp_path / "block.yaml"
    side.write_text(
        "part: block\nconnectors:\n  - {name: hole, kind: pin_hole, "
        "center: [0, 0, 0], axis: [0, -1, 0], length: 20}\n",
        encoding="utf-8",
    )
    p = import_mesh(stl, side)
    assert [c.name for c in p.connectors] == ["hole"]
    assert np.ptp(p.vertices[:, 0]) == pytest.approx(20)  # 8 mm is 20 LDU


@pytest.mark.library
def test_generated_beam_matches_32278(ldraw):
    """M11 exit criterion: a generated 15-hole beam has 32278's connectors."""
    from robotbench.generate.parts import beam
    from robotbench.parts.catalog import Catalog

    ref = Catalog(ldraw).get("beam-15")
    gen = beam(15)
    assert len(gen.connectors) == len(ref.connectors) == 15
    for c in gen.connectors:
        r = ref.connector(c.name)
        np.testing.assert_allclose(c.center, r.center, atol=1e-9)
        np.testing.assert_allclose(c.axis, r.axis, atol=1e-9)
        assert c.kind == r.kind and c.length == pytest.approx(r.length)
