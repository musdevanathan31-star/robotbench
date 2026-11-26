"""Cache locations. Override the cache root with the ROBOTBENCH_CACHE environment variable.

The package was called technik until November 26, 2026. The old TECHNIK_* environment
variables still work, and an existing technik cache folder is used where it is."""

from __future__ import annotations

import os
from pathlib import Path

from platformdirs import user_cache_dir


def env(name: str) -> str | None:
    """ROBOTBENCH_<name>, or the old TECHNIK_<name> when only that is set."""
    return os.environ.get(f"ROBOTBENCH_{name}") or os.environ.get(f"TECHNIK_{name}")


def cache_root() -> Path:
    value = env("CACHE")
    if value:
        root = Path(value)
    else:
        root = Path(user_cache_dir("robotbench", appauthor=False))
        old = Path(user_cache_dir("technik", appauthor=False))
        # Use an existing technik cache where it is. Moving it isn't safe: a process started
        # by a packaged Windows app writes to its own copy of AppData, so a move there hides
        # the files from every other process.
        if not root.exists() and old.exists():
            root = old
    root.mkdir(parents=True, exist_ok=True)
    return root


def ldraw_dir() -> Path:
    d = cache_root() / "ldraw"
    d.mkdir(parents=True, exist_ok=True)
    return d


def generated_dir() -> Path:
    """Folder for generated and imported parts: <cache>/generated, or ROBOTBENCH_PARTS_DIR."""
    value = env("PARTS_DIR")
    d = Path(value) if value else cache_root() / "generated"
    (d / "parts").mkdir(parents=True, exist_ok=True)
    return d


def mesh_cache_dir() -> Path:
    d = cache_root() / "meshes"
    d.mkdir(parents=True, exist_ok=True)
    return d


def analyzed_cache_dir() -> Path:
    """Folder for analyzed models, see ``robotbench.tdl.cache``."""
    d = cache_root() / "analyzed"
    d.mkdir(parents=True, exist_ok=True)
    return d
