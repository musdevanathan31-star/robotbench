"""Cache of the collision shapes and MJCF pieces of field models.

``FieldWorld`` builds the robot and each mission model with ``world.mechanism_xml``, which
works out every body's convex hulls, splits hollow bodies, cuts loose bodies apart from
their models and sums the masses. On the BIOGLOW field that took 17 s of a 60 s build.
``mechanism_xml`` here returns the same pieces from a pickle in ``<cache>/field-models``
when one matches, and otherwise builds them and writes the pickle. The outline points
that the area tests use (``names["outline"]``) are kept with them, and ``footprint`` keeps
each model's lowest point, so a second build of an unchanged field loads no part meshes
for its models.

An entry's key is a SHA-256 over:

- a format number
- the key of the model file's analyzed-model entry (``tdl.cache``), which covers the
  solver's code, the catalog, the parts and the file's own bytes
- the path and text of every file the model file imports
- the source of ``physics/world.py``, ``physics/collision.py`` and this module
- the build options with the root pose left out, the realism settings, and the
  mechanism's root group and joints, which the environment's moving parts and loose
  bodies decide

The root pose goes into the pieces after the lookup, so a model moved to another dock still
finds its entry. Writes go through a temporary file and ``os.replace``, an entry that can't
be read is built again, and entries unused for 30 days are removed, as in ``tdl.cache``.
``ROBOTBENCH_NO_CACHE=1`` turns this cache off too.
"""

from __future__ import annotations

import contextlib
import copy
import dataclasses
import functools
import hashlib
import os
import pickle
import tempfile
from pathlib import Path

import numpy as np

FORMAT = 1
POS = "@root-pos@"
QUAT = "@root-quat@"
OUTLINE_VERTS = 32  # outline points per body group, as FieldWorld's area tests use


def _off() -> bool:
    return os.environ.get("ROBOTBENCH_NO_CACHE", "") not in ("", "0")


def _folder() -> Path:
    from robotbench.paths import cache_root

    d = cache_root() / "field-models"
    d.mkdir(parents=True, exist_ok=True)
    return d


@functools.cache
def _code_digest() -> str:
    root = Path(__file__).parent
    h = hashlib.sha256()
    for name in ("world.py", "collision.py", "fieldcache.py"):
        h.update(name.encode())
        h.update((root / name).read_bytes())
    return h.hexdigest()


def model_key(asm, path=None) -> str | None:
    """The part of an entry's key that a model file decides: its analyzed-model key and
    the hash of every file it imports. ``path`` defaults to the file the assembly was read
    from. None when the cache is off or the file can't be read. Work it out once per file,
    because the analyzed-model key reads every generated part's size and time."""
    from robotbench.tdl.cache import _key as analyzed_key

    if _off():
        return None
    if path is None:
        path = asm.document.source if asm.document is not None else ""
    if not path:
        return None
    path = Path(path).resolve()
    if not path.is_file():
        return None
    h = hashlib.sha256()
    deps = asm.document.deps if asm.document is not None else []
    try:
        parts = [f"format {FORMAT}", _code_digest(), analyzed_key(path, asm.catalog, False)]
    except OSError:
        return None
    parts += [f"{p}\0{hashlib.sha256(t.encode('utf-8')).hexdigest()}" for p, t in deps]
    for part in parts:
        h.update(part.encode())
        h.update(b"\0")
    return h.hexdigest()


def _key(key: str, mech, real, opts) -> str:
    h = hashlib.sha256()

    # Each joint's axis and point too: a slide declared in physics.yaml changes only those
    # when its axis is edited, and the old model was served from the cache. A slide's tilt
    # likewise changes only the joint.
    def tilt(j) -> tuple:
        t = getattr(j, "tilt", None)
        if t is None:
            return ()
        return (
            tuple(np.round(np.asarray(t.point, float), 4)),
            tuple(np.round(np.asarray(t.axis, float), 6)),
            tuple(t.touch),
        )

    joints = sorted(
        (
            j.a,
            j.b,
            j.kind,
            tuple(np.round(np.asarray(j.axis, float), 6)),
            tuple(np.round(np.asarray(j.point, float), 4)),
            tilt(j),
        )
        for j in mech.joints
    )
    for part in (key, repr(opts), repr(real), f"ground {mech.ground} joints {joints}"):
        h.update(part.encode())
        h.update(b"\0")
    return h.hexdigest()


def footprint(asm, mech, key: str | None):
    """(x middle, y middle, lowest z) of a mechanism as built, in meters, as
    ``field._footprint`` works it out, through the cache when ``key`` (``model_key``) is
    given. It reads every part's mesh, so a cached field needn't load them."""
    from robotbench.physics.field import _footprint

    entry = _folder() / f"{key}-footprint.pkl" if key is not None else None
    got = _read(entry) if entry is not None else None
    if got is None:
        got = _footprint(asm, mech)
        if entry is not None:
            _write(entry, got)
    return got


def outlines(asm, mech, names: dict) -> dict:
    """Outline points (m, model as built) of every body group, for the area tests and the
    field state: at most ``OUTLINE_VERTS`` hull vertices of its parts, wheels included.
    Groups folded into another body are included too, so the field state never works out
    an outline in the middle of a run, which cost a 1.7 s stall on the BIOGLOW field."""
    from robotbench.physics.world import group_points, hull_points

    out = {}
    for g in range(len(mech.bodies)):
        h = hull_points(group_points(asm, mech, g), OUTLINE_VERTS)
        if h is not None:
            out[g] = h
    return out


def mechanism_xml(asm, mech, real, opts, key: str | None):
    """``world.mechanism_xml`` with ``names["outline"]`` from ``outlines``, through the
    cache when ``key`` (``model_key``) is given. The result is a fresh copy, so callers can
    add to it."""
    from robotbench.physics.world import mechanism_xml as build

    pos, quat = opts.root_pos, opts.root_quat
    generic = dataclasses.replace(opts, root_pos=POS, root_quat=QUAT)
    part = None
    entry = None
    if key is not None and not _off():
        try:
            entry = _folder() / f"{_key(key, mech, real, generic)}.pkl"
        except OSError:
            entry = None
    if entry is not None:
        part = _read(entry)
    if part is None:
        part = build(asm, mech, real, generic)
        part.names["outline"] = outlines(asm, mech, part.names)
        if entry is not None:
            _write(entry, part)
            _prune(entry.parent)
    else:
        part = copy.deepcopy(part)
    pos, quat = pos or "0 0 0", quat or "1 0 0 0"
    part.body = [line.replace(POS, pos).replace(QUAT, quat) for line in part.body]
    return part


def _read(entry: Path):
    try:
        with open(entry, "rb") as f:
            data = pickle.load(f)
    except Exception:
        return None  # missing, or corrupt: build it again
    if not isinstance(data, dict) or data.get("format") != FORMAT:
        return None
    with contextlib.suppress(OSError):
        os.utime(entry)  # keep entries in use from being pruned
    return data["part"]


def _write(entry: Path, part) -> None:
    blob = pickle.dumps({"format": FORMAT, "part": part}, protocol=pickle.HIGHEST_PROTOCOL)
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
    from robotbench.tdl.cache import _prune as prune

    prune(folder)
