"""One .glb per LDraw part and color, written once into the cache and served to the browser.

The browser asks for ``/mesh/<key>.glb``. A key is the LDraw file name in lower case
without ``.dat``, with ``/`` written as ``~``, then ``-`` and the LDraw color code, for
example ``3713-71`` or ``s~3069bs01-0``. The scene gives every instance its key, so the
browser fetches each part and color once and reuses it for every instance.
"""

from __future__ import annotations

import hashlib
import re
import threading
from pathlib import Path

from robotbench.ldraw.library import normalize
from robotbench.paths import cache_root

_KEY = re.compile(r"^([a-z0-9_.~()+-]+)-(-?\d+)$")


def mesh_key(ldraw: str, color: int) -> str:
    name = normalize(ldraw)
    if name.endswith(".dat"):
        name = name[:-4]
    return f"{name.replace('/', '~')}-{int(color)}"


def parse_key(key: str) -> tuple[str, int] | None:
    """(LDraw file name, color) for a key, or None if the key isn't well formed."""
    m = _KEY.match(key)
    if not m or ".." in m.group(1):
        return None
    name = m.group(1).replace("~", "/")
    if not name.endswith((".dat", ".ldr", ".mpd")):
        name += ".dat"
    return name, int(m.group(2))


class MeshStore:
    """Writes and finds the per-part .glb files for one catalog."""

    def __init__(self, catalog, folder: Path | None = None):
        self.catalog = catalog
        if folder is None:
            stamp = getattr(catalog.library, "stamp", "") or "nolib"
            tag = hashlib.sha1(str(stamp).encode()).hexdigest()[:12]
            folder = cache_root() / "studio-meshes" / tag
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self._known: dict[str, tuple[str, int]] = {}
        self._locks: dict[str, threading.Lock] = {}
        self._guard = threading.Lock()
        self.written = 0

    def register(self, ldraw: str, color: int) -> str:
        key = mesh_key(ldraw, color)
        self._known[key] = (ldraw, int(color))
        return key

    def path(self, key: str) -> Path | None:
        """The .glb for a key, written first if needed. None if the part can't be found."""
        target = self.folder / f"{key}.glb"
        if target.exists():
            return target
        spec = self._known.get(key) or parse_key(key)
        if spec is None:
            return None
        with self._guard:
            lock = self._locks.setdefault(key, threading.Lock())
        with lock:
            if target.exists():
                return target
            from robotbench.export.gltf import export_part_glb

            try:
                export_part_glb(self.catalog, spec[0], spec[1], target)
            except Exception:  # a missing or broken part file
                return None
            self.written += 1
        return target

    def warm(self, keys) -> None:
        """Write any missing files now, so the browser's first requests find them."""
        for k in keys:
            self.path(k)
