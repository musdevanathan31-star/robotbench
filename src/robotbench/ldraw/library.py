"""LDraw library access: download, index and file lookup.

The official library is read straight from ``complete.zip`` without unpacking it. An
existing unpacked library can be used instead by setting ``LDRAW_DIR``. The unofficial
library (``ldrawunf.zip``) is an optional second source searched after the official one.

Lookup follows the LDraw search order: ``p/``, then ``parts/``, then ``models/``. Names are
case-insensitive and use forward slashes, so ``S\\3001s01.DAT`` and ``s/3001s01.dat`` match.
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import urllib.request
import zipfile
from collections.abc import Callable
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

from robotbench.paths import ldraw_dir

OFFICIAL_URL = "https://library.ldraw.org/library/updates/complete.zip"
UNOFFICIAL_URL = "https://library.ldraw.org/library/unofficial/ldrawunf.zip"
OFFICIAL_ZIP = "complete.zip"
UNOFFICIAL_ZIP = "ldrawunf.zip"
# LDCad shadow library (CC BY-SA 4.0): connection data for LDraw parts.
SHADOW_URL = "https://codeload.github.com/RolandMelkert/LDCadShadowLibrary/zip/refs/heads/main"
SHADOW_ZIP = "ldcad-shadow.zip"
INDEX_VERSION = 1

SEARCH_DIRS = ("p", "parts", "models")


class Kind(StrEnum):
    PART = "part"  # parts/*.dat: a whole part, the unit that gets instanced and cached
    SUBPART = "subpart"  # parts/s/*.dat
    PRIMITIVE = "primitive"  # p/*.dat, p/48/*.dat, p/8/*.dat
    MODEL = "model"  # models/*.dat or a file outside the library


def normalize(name: str) -> str:
    return name.strip().replace("\\", "/").lower()


def _classify(top: str, rel: str) -> Kind:
    if top == "p":
        return Kind.PRIMITIVE
    if top == "models":
        return Kind.MODEL
    return Kind.SUBPART if rel.startswith("s/") else Kind.PART


@dataclass(frozen=True)
class Entry:
    source: int  # index into Library.sources
    member: str  # zip member name or path relative to the source root
    kind: Kind


class Source:
    """One library root, either a zip archive or a directory."""

    def __init__(self, path: Path):
        self.path = path
        self._zip: zipfile.ZipFile | None = None
        self.prefix = ""
        if path.is_file():
            self._zip = zipfile.ZipFile(path)
            names = self._zip.namelist()
            # complete.zip has everything under "ldraw/"; ldrawunf.zip has no prefix.
            if any(n.lower().startswith("ldraw/") for n in names[:50]):
                self.prefix = names[0][: len("ldraw/")]

    def stamp(self) -> str:
        st = self.path.stat()
        if self._zip is not None:
            return f"{self.path.name}:{st.st_size}:{int(st.st_mtime)}"
        # A directory's mtime changes when files are added or removed in it, not when a file
        # inside is edited. Editing library files in place needs `robotbench ldraw reindex`.
        dirs = [
            self.path,
            *(self.path / d for d in ("parts", "parts/s", "p", "p/48", "p/8", "models")),
        ]
        newest = max(int(d.stat().st_mtime) for d in dirs if d.is_dir())
        return f"{self.path.name}:dir:{newest}"

    def members(self) -> list[str]:
        if self._zip is not None:
            return [n[len(self.prefix) :] for n in self._zip.namelist() if not n.endswith("/")]
        out = []
        for top in (*SEARCH_DIRS, ""):
            base = self.path / top if top else self.path
            if not base.is_dir():
                continue
            if top == "":
                out += [p.name for p in base.iterdir() if p.is_file()]
                continue
            for p in base.rglob("*"):
                if p.is_file():
                    out.append(p.relative_to(self.path).as_posix())
        return out

    def read(self, member: str) -> str:
        if self._zip is not None:
            data = self._zip.read(self.prefix + member)
        else:
            data = (self.path / member).read_bytes()
        return decode(data)


def decode(data: bytes) -> str:
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode("latin-1")


class Library:
    """Resolves LDraw file names to file text across one or more sources."""

    def __init__(self, roots: list[Path]):
        if not roots:
            raise FileNotFoundError(
                "No LDraw library found. Run `robotbench ldraw fetch`, or set LDRAW_DIR to an "
                "unpacked LDraw library."
            )
        self.sources = [Source(r) for r in roots]
        self.index: dict[str, Entry] = {}
        self.ldconfig: str | None = None
        for i, src in enumerate(self.sources):
            self._add_source(i, src)

    @property
    def stamp(self) -> str:
        return "|".join(s.stamp() for s in self.sources)

    def _add_source(self, i: int, src: Source) -> None:
        cached = _load_index(src)
        if cached is None:
            cached = _build_index(src)
            _save_index(src, cached)
        for key, (member, kind) in cached["entries"].items():
            # Earlier sources win, so the official library shadows the unofficial one.
            self.index.setdefault(key, Entry(i, member, Kind(kind)))
        if self.ldconfig is None and cached.get("ldconfig"):
            self.ldconfig = src.read(cached["ldconfig"])

    def find(self, name: str) -> Entry | None:
        return self.index.get(normalize(name))

    def read(self, entry: Entry) -> str:
        return self.sources[entry.source].read(entry.member)

    def __contains__(self, name: str) -> bool:
        return normalize(name) in self.index

    def count(self, kind: Kind) -> int:
        return sum(1 for e in self.index.values() if e.kind is kind)


def _index_path(src: Source) -> Path:
    digest = hashlib.sha1(str(src.path.resolve()).encode()).hexdigest()[:10]
    return ldraw_dir() / f"index-{src.path.stem}-{digest}.json"


def _load_index(src: Source) -> dict | None:
    p = _index_path(src)
    if not p.exists():
        return None
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if data.get("version") != INDEX_VERSION or data.get("stamp") != src.stamp():
        return None
    return data


def _save_index(src: Source, data: dict) -> None:
    _index_path(src).write_text(json.dumps(data), encoding="utf-8")


def _build_index(src: Source) -> dict:
    entries: dict[str, tuple[str, str]] = {}
    ldconfig = None
    members = src.members()
    by_top: dict[str, list[str]] = {t: [] for t in SEARCH_DIRS}
    for m in members:
        low = m.lower()
        if low == "ldconfig.ldr":
            ldconfig = m
            continue
        top, _, rel = low.partition("/")
        if top in by_top and rel.endswith((".dat", ".ldr", ".mpd")):
            by_top[top].append(m)
    for top in SEARCH_DIRS:  # search order decides which file wins a name clash
        for m in by_top[top]:
            rel = normalize(m.partition("/")[2])
            if rel.startswith("textures/"):
                continue
            entries.setdefault(rel, (m, _classify(top, rel).value))
    return {
        "version": INDEX_VERSION,
        "stamp": src.stamp(),
        "entries": entries,
        "ldconfig": ldconfig,
    }


def default_roots(unofficial: bool = True) -> list[Path]:
    """Library roots in search order: LDRAW_DIR or the cached complete.zip, then ldrawunf.zip."""
    roots: list[Path] = []
    env = os.environ.get("LDRAW_DIR")
    if env and Path(env).exists():
        roots.append(Path(env))
    else:
        z = ldraw_dir() / OFFICIAL_ZIP
        if z.exists():
            roots.append(z)
    u = ldraw_dir() / UNOFFICIAL_ZIP
    if unofficial and u.exists():
        roots.append(u)
    from robotbench.paths import generated_dir

    g = generated_dir()
    if any((g / "parts").glob("*.dat")):
        roots.append(g)
    return roots


_default: Library | None = None


def default_library() -> Library:
    global _default
    if _default is None:
        _default = Library(default_roots())
    return _default


def download(url: str, dest: Path, progress: Callable[[int, int], None] | None = None) -> Path:
    """Download url to dest through a temporary file, and check that the result is a zip."""
    tmp = dest.with_suffix(dest.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": "robotbench-ldraw-fetch/0.0.1"})
    with urllib.request.urlopen(req, timeout=60) as resp, open(tmp, "wb") as out:
        total = int(resp.headers.get("Content-Length") or 0)
        done = 0
        while chunk := resp.read(1 << 20):
            out.write(chunk)
            done += len(chunk)
            if progress:
                progress(done, total)
    if not zipfile.is_zipfile(tmp):
        tmp.unlink(missing_ok=True)
        raise OSError(f"{url} did not return a zip file")
    shutil.move(tmp, dest)
    return dest
