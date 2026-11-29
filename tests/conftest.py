from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

DATA = Path(__file__).parent / "data"
GOLDEN = DATA / "golden"
OUTPUT = Path(__file__).parent / "output"

# The BIOGLOW mission attachments and their mission pages (examples/fll/bioglow/m01-*.tdl.yaml
# and handouts/) aren't in the repository. Tests that use them run only where they're present.
BIOGLOW_ATTACHMENTS = DATA.parent.parent / "examples" / "fll" / "bioglow"
HAS_ATTACHMENTS = (BIOGLOW_ATTACHMENTS / "handouts" / "missions.yaml").exists()
NO_ATTACHMENTS = "needs the BIOGLOW mission attachments, which aren't in the repository"
needs_attachments = pytest.mark.skipif(not HAS_ATTACHMENTS, reason=NO_ATTACHMENTS)


@pytest.fixture
def minilib(tmp_path, monkeypatch):
    """The hand-written library in tests/data/minilib, with a throwaway cache."""
    from robotbench.ldraw.library import Library

    monkeypatch.setenv("ROBOTBENCH_CACHE", str(tmp_path / "cache"))
    return Library([DATA / "minilib"])


def _real_library():
    from robotbench.ldraw.library import default_library

    try:
        return default_library()
    except FileNotFoundError:
        return None


@pytest.fixture(scope="session")
def ldraw():
    lib = _real_library()
    if lib is None:
        pytest.skip("LDraw library not in the cache; run `robotbench ldraw fetch`")
    return lib


def _has_gpu() -> bool:
    try:
        import wgpu

        return wgpu.gpu.request_adapter_sync() is not None
    except Exception:
        return False


@pytest.fixture(scope="session")
def gpu():
    if os.environ.get("ROBOTBENCH_NO_GPU") or not _has_gpu():
        pytest.skip("no GPU adapter for offscreen rendering")


def compare_golden(
    img: np.ndarray, name: str, max_bad_fraction: float = 0.01, tolerance: int = 40
) -> None:
    """Compare an RGBA render with tests/data/golden/<name>.png.

    A pixel counts as different when any channel differs by more than ``tolerance`` after a
    3x3 box blur of both images, which absorbs antialiasing and driver differences. Set
    ROBOTBENCH_UPDATE_GOLDEN=1 to write new golden images.
    """
    from PIL import Image, ImageFilter

    path = GOLDEN / f"{name}.png"
    OUTPUT.mkdir(exist_ok=True)
    actual = Image.fromarray(img[..., :3])
    actual.save(OUTPUT / f"{name}.png")
    if os.environ.get("ROBOTBENCH_UPDATE_GOLDEN") or not path.exists():
        actual.save(path)
        if not os.environ.get("ROBOTBENCH_UPDATE_GOLDEN"):
            pytest.fail(f"no golden image yet; wrote {path}, check it by eye and rerun")
        return
    expected = Image.open(path).convert("RGB")
    assert expected.size == actual.size, f"size {actual.size} != golden {expected.size}"
    blur = ImageFilter.BoxBlur(1)
    a = np.asarray(actual.filter(blur), np.int16)
    e = np.asarray(expected.filter(blur), np.int16)
    bad = (np.abs(a - e).max(axis=2) > tolerance).mean()
    assert bad <= max_bad_fraction, (
        f"{bad:.2%} of pixels differ from {path.name}; see tests/output/{name}.png"
    )
