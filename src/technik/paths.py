"""Cache locations. Override the cache root with the TECHNIK_CACHE environment variable."""

from __future__ import annotations

import os
from pathlib import Path

from platformdirs import user_cache_dir


def cache_root() -> Path:
    env = os.environ.get("TECHNIK_CACHE")
    root = Path(env) if env else Path(user_cache_dir("technik", appauthor=False))
    root.mkdir(parents=True, exist_ok=True)
    return root


def ldraw_dir() -> Path:
    d = cache_root() / "ldraw"
    d.mkdir(parents=True, exist_ok=True)
    return d


def generated_dir() -> Path:
    """Folder for generated and imported parts: <cache>/generated, or TECHNIK_PARTS_DIR."""
    env = os.environ.get("TECHNIK_PARTS_DIR")
    d = Path(env) if env else cache_root() / "generated"
    (d / "parts").mkdir(parents=True, exist_ok=True)
    return d


def mesh_cache_dir() -> Path:
    d = cache_root() / "meshes"
    d.mkdir(parents=True, exist_ok=True)
    return d


def analyzed_cache_dir() -> Path:
    """Folder for analyzed models, see ``technik.tdl.cache``."""
    d = cache_root() / "analyzed"
    d.mkdir(parents=True, exist_ok=True)
    return d
