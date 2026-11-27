"""The folded, per-group constraint solve gives the same answers as the full matrix."""

import numpy as np
import pytest

from .conftest import DATA

pytestmark = pytest.mark.library
EXAMPLES = DATA.parent.parent / "examples"
MODELS = [
    "mechanisms/worm-drive.tdl.yaml",
    "mechanisms/spike-wheel-module.tdl.yaml",
    "mechanisms/four-bar.tdl.yaml",
    "spike/competition/driving-base/driving-base.tdl.yaml",
]


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    return Catalog(ldraw)


def _full(mech):
    """The matrices the solver built before folding: all rows, all bodies."""
    from robotbench.solve.mechanism import _idle_rows, constraint_rows

    a, _ = constraint_rows(mech)
    locked = np.concatenate([a, _idle_rows(mech)]) if mech.idle else a
    return a, locked


@pytest.mark.parametrize("name", MODELS)
def test_folded_dof_matches_full_matrix(cat, name):
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    path = EXAMPLES / name
    if not path.exists():
        pytest.skip(f"{name} missing")
    mech = analyze(load(path, cat))
    a, locked = _full(mech)
    n = 6 * len(mech.bodies)
    assert mech.dof == n - np.linalg.matrix_rank(locked, 1e-7)
    assert mech.dof_total == n - np.linalg.matrix_rank(a, 1e-7)


@pytest.mark.parametrize("name", MODELS)
def test_folded_speeds_match_full_solve(cat, name):
    import math

    from robotbench.solve.mechanism import analyze, body_speeds
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import _motors

    path = EXAMPLES / name
    if not path.exists():
        pytest.skip(f"{name} missing")
    asm = load(path, cat)
    mech = analyze(asm)
    _, locked = _full(mech)
    for m in _motors(asm):
        sp = body_speeds(mech, {m: 100.0})
        j = next(j for j in mech.joints if j.kind == "motor" and j.a[0] == m)
        r = np.zeros(locked.shape[1])
        g_out, g_house = mech.group_of[j.b], mech.group_of[j.a]
        r[6 * g_out : 6 * g_out + 3] += j.axis
        r[6 * g_house : 6 * g_house + 3] -= j.axis
        full = np.concatenate([locked, r[None]])
        b = np.zeros(len(full))
        b[-1] = math.radians(100.0)
        x, *_ = np.linalg.lstsq(full, b, rcond=None)
        _, s, vt = np.linalg.svd(full)
        null = vt[int((s > 1e-7).sum()) :].T
        for g, w in (sp or {}).items():
            if w is None:
                continue
            assert np.linalg.norm(null[6 * g : 6 * g + 3]) < 1e-6
            assert np.allclose(w, np.degrees(x[6 * g : 6 * g + 3]), atol=1e-6)


def test_loose_parts_need_no_factoring(cat):
    from robotbench.solve.mechanism import Constraints, analyze
    from robotbench.tdl.assemble import loads

    text = "tdl: 0.1\nparts:\n" + "".join(f"  b{k}: {{part: beam-5}}\n" for k in range(40))
    text += "connect:\n" + "".join(
        f"  - {{place: b{k}, pose: {{pos: [0, 0, {2 * k}]}}}}\n" for k in range(40)
    )
    mech = analyze(loads(text, cat))
    assert mech.dof == 6 * 39
    cons = Constraints(mech)
    assert len(cons.members) == 40
    cons.dof()
    # Only the ground's group has rows, so only it was factored.
    assert list(cons._factors) == [cons.comp[cons.cls[mech.ground]]]


def test_one_blas_thread():
    from threadpoolctl import threadpool_info

    from robotbench.solve.mechanism import one_blas_thread

    with one_blas_thread(), one_blas_thread():
        blas = [x for x in threadpool_info() if x["user_api"] == "blas"]
        assert blas
        assert all(x["num_threads"] == 1 for x in blas)


@pytest.mark.library
def test_bevel_pair_turns_at_its_tooth_ratio():
    """The lift arm's 12-tooth bevel drives a 20-tooth bevel at 12/20 = 0.6 of its speed.
    The pitch point used to sit in the 12's plane, which gave the 20 a lever arm of the
    12's distance from where the axes cross, and a ratio of 0.75."""
    from robotbench.solve.mechanism import analyze
    from robotbench.tdl.assemble import load

    a = load(DATA.parent.parent / "examples" / "fll" / "bioglow" / "lift-arm.tdl.yaml")
    m = analyze(a)
    (gm,) = [g for g in m.meshes if g.kind == "bevel"]
    k = []
    for iid in (gm.a, gm.b):
        inst = a.instances[iid]
        f = inst.matrix @ inst.part.gear.frame()
        k.append(float(np.cross(f[:3, 2], gm.contact - f[:3, 3]) @ gm.tangent))
    assert abs(k[0] / k[1]) == pytest.approx(12 / 20, abs=1e-3)
