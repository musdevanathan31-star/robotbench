import numpy as np
import pytest

from robotbench.ldraw.flatten import MeshCache, Resolver, build_mesh, smooth_normals
from robotbench.ldraw.library import Kind


def signed_volume(tris: np.ndarray) -> float:
    return float(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum() / 6)


def test_library_lookup(minilib):
    assert minilib.find("CUBE.DAT").kind is Kind.PART
    assert minilib.find("s\\cubes01.dat").kind is Kind.SUBPART
    assert minilib.find("face.dat").kind is Kind.PRIMITIVE
    assert minilib.find("nothing.dat") is None
    assert minilib.ldconfig is not None


def test_bfc_cube_faces_point_outward(minilib):
    # Every face of cube.dat is placed a different way: plain, mirrored matrix, rotated,
    # INVERTNEXT, and a CW subpart. All six must end up facing out.
    g = Resolver(minilib).geom("cube.dat")
    assert len(g.tris) == 12
    assert not g.two_sided.any()
    assert signed_volume(g.tris) == pytest.approx(8000)
    centers = g.tris.mean(axis=1)
    normals = np.cross(g.tris[:, 1] - g.tris[:, 0], g.tris[:, 2] - g.tris[:, 0])
    assert (np.einsum("ij,ij->i", normals, centers) > 0).all()


def test_color_slots(minilib):
    g = Resolver(minilib).geom("cube.dat")
    assert sorted(set(g.tri_colors.tolist())) == [4, 16]  # right face is fixed red
    assert set(g.edge_colors.tolist()) == {24}
    assert len(g.conds) == 1


def test_uncertified_part_is_two_sided(minilib):
    g = Resolver(minilib).geom("plate.dat")
    assert g.two_sided.all()


def test_missing_subfile_is_recorded(minilib):
    r = Resolver(
        minilib, local={"x.dat": "0 !LDRAW_ORG Part\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 gone.dat\n"}
    )
    assert r.geom("x.dat").tris.size == 0
    assert "gone.dat" in r.missing


def test_smooth_normals_respect_angle():
    # Two faces meeting at 90 degrees keep separate normals; a 10-degree fold is smoothed.
    def fold(bend):
        a = np.radians(bend)
        return np.array(
            [[[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 0, 0], [0, 1, 0], [-np.cos(a), 0, np.sin(a)]]],
            float,
        )

    sharp, _ = smooth_normals(fold(90))
    np.testing.assert_allclose(sharp[0, 0], [0, 0, 1], atol=1e-9)
    soft, _ = smooth_normals(fold(10))
    assert soft[0, 0][0] != 0  # the shared corner blends both face normals


def test_mesh_groups_and_cache(minilib):
    r = Resolver(minilib)
    m = build_mesh("cube.dat", r.geom("cube.dat"))
    assert [(c, n) for c, _, n, _ in m.groups] == [(4, 2), (16, 10)]
    np.testing.assert_allclose(m.bbox, [[-10, -10, -10], [10, 10, 10]])
    cache = MeshCache(r)
    a = cache.get("cube.dat")
    b = MeshCache(Resolver(minilib)).get("cube.dat")  # second cache reads the .npz
    np.testing.assert_array_equal(a.indices, b.indices)
    assert cache.flattened == 1
