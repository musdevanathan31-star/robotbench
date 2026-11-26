"""Cache of analyzed models.

``load_analyzed`` returns a model's assembly, with every diagnostic, and its mechanism. It
loads them from a pickle in ``paths.analyzed_cache_dir()`` when one matches, and otherwise
builds them with ``load`` and ``run_checks`` and writes the pickle. The ADB's entry is about
0.4 MB and reads in about 10 ms, against a few seconds to build it.

An entry's key is a SHA-256 over everything that decides the result:

- the cache format number
- the source of ``robotbench.tdl``, ``robotbench.solve``, ``robotbench.parts`` and the LDraw flattener
- the catalog, override and gear data
- the generated part sidecars
- the LDraw and LDCad library stamps
- the numpy and SciPy versions
- the main file's path and bytes, and whether overlaps were checked

Imported files aren't in the key. The entry stores the path and hash of each one, as the
parser recorded them in ``Document.deps``, and a lookup rehashes them, so editing any
imported file misses the cache. Writes go to a temporary file first and then replace the
entry, so a reader never sees half an entry and several processes can write one key at
once. An entry that can't be read is built again and rewritten. Entries unused for 30 days
are removed. Set ``ROBOTBENCH_NO_CACHE=1`` to turn the cache off.

Pickle runs code when it loads, which is acceptable for a cache folder you own.

``physics.field`` and the studio can call ``load_analyzed(path)`` in place of ``load(path)``
followed by ``run_checks``. The assembly comes back with its catalog attached. Treat it as
read-only, or copy it before you change it, since the next lookup reads the same entry.
"""

from __future__ import annotations

import contextlib
import functools
import hashlib
import os
import pickle
import tempfile
import time
from pathlib import Path

from robotbench.paths import analyzed_cache_dir

FORMAT = 1
MAX_AGE_DAYS = 30


def load_analyzed(path, catalog=None, collisions: bool = False):
    """(assembly, mechanism) of a TDL file, with the checks run. The mechanism is None when
    nothing is placed. ``collisions`` adds the overlap check (E301)."""
    from robotbench.parts.catalog import default_catalog

    cat = catalog or default_catalog()
    path = Path(path).resolve()
    if os.environ.get("ROBOTBENCH_NO_CACHE", "") not in ("", "0"):
        return _build(path, cat, collisions)
    key = _key(path, cat, collisions)
    entry = analyzed_cache_dir() / f"{key}.pkl"
    hit = _read(entry, cat)
    if hit is not None:
        return hit
    asm, mech = _build(path, cat, collisions)
    _write(entry, asm, mech)
    _prune(entry.parent)
    return asm, mech


def _build(path: Path, cat, collisions: bool):
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(path, cat)
    mech = run_checks(asm, collisions=collisions) if asm.placed() else None
    return asm, mech


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _text_hash(path: str) -> str | None:
    """Hash of a file's text as the parser reads it, or None if it can't be read."""
    try:
        return _sha(Path(path).read_text(encoding="utf-8").encode("utf-8"))
    except (OSError, UnicodeDecodeError):
        return None


@functools.cache
def _code_digest() -> str:
    """Hash of the solver's source and data files. It is computed once per process."""
    import robotbench

    root = Path(robotbench.__file__).parent
    files = []
    for sub in ("tdl", "solve", "parts"):
        files += sorted((root / sub).rglob("*.py"))
    files.append(root / "ldraw" / "flatten.py")
    files += sorted((root / "data").glob("*.yaml"))
    h = hashlib.sha256()
    for f in files:
        h.update(f.relative_to(root).as_posix().encode())
        h.update(f.read_bytes())
    return h.hexdigest()


def _generated_digest() -> str:
    """Hash of the generated and imported parts: each sidecar's bytes, and each part file's
    name, size and modification time."""
    from robotbench.paths import generated_dir

    h = hashlib.sha256()
    for f in sorted((generated_dir() / "parts").iterdir()):
        h.update(f.name.encode())
        if f.name.endswith(".connectors.yaml"):
            h.update(f.read_bytes())
        else:
            st = f.stat()
            h.update(f"{st.st_size}:{st.st_mtime_ns}".encode())
    return h.hexdigest()


def _library_stamp(cat) -> str:
    stamp = str(getattr(cat.library, "stamp", ""))
    shadow = getattr(cat.shadow, "path", None)
    if shadow is not None:
        try:
            st = Path(shadow).stat()
            stamp += f"|{Path(shadow).name}:{st.st_size}:{int(st.st_mtime)}"
        except OSError:
            stamp += "|no shadow"
    return stamp


def _key(path: Path, cat, collisions: bool) -> str:
    import numpy
    import scipy

    h = hashlib.sha256()
    for part in (
        f"format {FORMAT}",
        _code_digest(),
        _generated_digest(),
        _library_stamp(cat),
        f"numpy {numpy.__version__} scipy {scipy.__version__}",
        str(path),
        f"collisions {collisions}",
    ):
        h.update(part.encode())
        h.update(b"\0")
    h.update(path.read_bytes())
    return h.hexdigest()


def _read(entry: Path, cat):
    try:
        with open(entry, "rb") as f:
            data = pickle.load(f)
    except Exception:
        return None  # missing, or corrupt: build it again
    if not isinstance(data, dict) or data.get("format") != FORMAT:
        return None
    for dep, digest in data["deps"]:
        if _text_hash(dep) != digest:
            return None
    asm, mech = data["asm"], data["mech"]
    asm.catalog = cat
    with contextlib.suppress(OSError):
        os.utime(entry)  # keep entries in use from being pruned
    return asm, mech


def _write(entry: Path, asm, mech) -> None:
    if any(d.code in ("E101", "E102") for d in asm.diagnostics):
        # A file with YAML or shape errors may name an import that doesn't exist yet, which
        # no hash in the entry would catch when it appears.
        return
    doc = asm.document
    deps = [(p, _sha(text.encode("utf-8"))) for p, text in (doc.deps if doc else [])]
    data = {"format": FORMAT, "deps": deps, "asm": asm, "mech": mech}
    cat = asm.catalog
    asm.catalog = None
    try:
        blob = pickle.dumps(data, protocol=pickle.HIGHEST_PROTOCOL)
    finally:
        asm.catalog = cat
    fd, tmp = tempfile.mkstemp(dir=entry.parent, prefix=entry.stem, suffix=".tmp")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(blob)
        os.replace(tmp, entry)
    except OSError:
        # Another process holds the entry open or wrote it first. Its copy is as good.
        with contextlib.suppress(OSError):
            os.unlink(tmp)


def _prune(folder: Path) -> None:
    cutoff = time.time() - MAX_AGE_DAYS * 86400
    for f in folder.iterdir():
        try:
            if f.stat().st_mtime < cutoff:
                f.unlink()
        except OSError:
            pass
