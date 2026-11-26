"""The analyzed-model cache in robotbench.tdl.cache."""

import shutil
import subprocess
import sys
import textwrap

import numpy as np
import pytest

from .conftest import DATA

pytestmark = pytest.mark.library
EXAMPLES = DATA.parent.parent / "examples"


@pytest.fixture(scope="module")
def cat(ldraw):
    from robotbench.parts.catalog import Catalog

    return Catalog(ldraw)


@pytest.fixture
def folder(tmp_path, monkeypatch):
    import robotbench.tdl.cache as cache

    d = tmp_path / "analyzed"
    d.mkdir()
    monkeypatch.setattr(cache, "analyzed_cache_dir", lambda: d)
    monkeypatch.delenv("ROBOTBENCH_NO_CACHE", raising=False)
    return d


def _fresh(path, cat, collisions=False):
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    a = load(path, cat)
    return a, run_checks(a, collisions=collisions)


def test_hit_matches_a_fresh_load(cat, folder):
    from robotbench.tdl.cache import load_analyzed

    path = EXAMPLES / "spike" / "competition" / "driving-base" / "driving-base.tdl.yaml"
    load_analyzed(path, cat)
    assert len(list(folder.glob("*.pkl"))) == 1
    a, m = load_analyzed(path, cat)
    b, n = _fresh(path, cat)
    assert a.catalog is cat
    assert [d.to_dict() for d in a.diagnostics] == [d.to_dict() for d in b.diagnostics]
    assert set(a.instances) == set(b.instances)
    for k, inst in a.instances.items():
        assert np.allclose(inst.matrix, b.instances[k].matrix)
    for field in ("dof", "dof_total", "idle", "bodies"):
        assert getattr(m, field) == getattr(n, field)
    assert m.asm is a


def test_editing_an_imported_file_misses(cat, folder, tmp_path):
    from robotbench.tdl.cache import load_analyzed

    src = tmp_path / "models"
    shutil.copytree(DATA / "imports", src)
    a, _ = load_analyzed(src / "field-m15.tdl.yaml", cat)
    assert a.instances["m15/model/beam"].part.name == "beam-5"
    inner = src / "m15.tdl.yaml"
    inner.write_text(inner.read_text().replace("beam-5", "beam-7"))
    a, _ = load_analyzed(src / "field-m15.tdl.yaml", cat)
    assert a.instances["m15/model/beam"].part.name == "beam-7"


def test_code_data_and_options_are_in_the_key(cat, folder, monkeypatch):
    import robotbench.tdl.cache as cache

    path = EXAMPLES / "mechanisms" / "gear-pair.tdl.yaml"
    cache.load_analyzed(path, cat)
    cache.load_analyzed(path, cat, collisions=True)
    monkeypatch.setattr(cache, "_code_digest", lambda: "edited source")
    cache.load_analyzed(path, cat)
    assert len(list(folder.glob("*.pkl"))) == 3


def test_corrupt_entry_is_rewritten(cat, folder):
    import pickle

    from robotbench.tdl.cache import load_analyzed

    path = EXAMPLES / "mechanisms" / "gear-pair.tdl.yaml"
    load_analyzed(path, cat)
    (entry,) = folder.glob("*.pkl")
    entry.write_bytes(b"not a pickle")
    a, m = load_analyzed(path, cat)
    assert m.dof == 1
    assert pickle.loads(entry.read_bytes())["mech"].dof == 1


def test_no_cache_switch(cat, folder, monkeypatch):
    from robotbench.tdl.cache import load_analyzed

    monkeypatch.setenv("ROBOTBENCH_NO_CACHE", "1")
    load_analyzed(EXAMPLES / "mechanisms" / "gear-pair.tdl.yaml", cat)
    assert list(folder.iterdir()) == []


def test_four_processes_write_one_key(cat, folder):
    script = textwrap.dedent(
        f"""
        import sys, time
        from pathlib import Path
        import robotbench.tdl.cache as cache
        folder = Path({str(folder)!r})
        cache.analyzed_cache_dir = lambda: folder
        path = Path({str(EXAMPLES / "mechanisms" / "gear-pair.tdl.yaml")!r})
        asm, mech = cache.load_analyzed(path)
        entry = next(folder.glob("*.pkl"))
        for _ in range(30):
            cache._write(entry, asm, mech)
            got = cache._read(entry, asm.catalog)
            assert got is None or got[1].dof == 1
        """
    )
    procs = [
        subprocess.Popen([sys.executable, "-c", script], stderr=subprocess.PIPE, text=True)
        for _ in range(4)
    ]
    errors = [p.communicate(timeout=300)[1] for p in procs]
    assert [p.returncode for p in procs] == [0, 0, 0, 0], errors
    assert not list(folder.glob("*.tmp"))
    from robotbench.tdl.cache import load_analyzed

    assert load_analyzed(EXAMPLES / "mechanisms" / "gear-pair.tdl.yaml", cat)[1].dof == 1
