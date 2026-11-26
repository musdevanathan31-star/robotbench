"""Renders through LeoCAD, an independent LDraw viewer, to cross-check exported models.

LeoCAD reads the exported .mpd file with its own parts library, so a part that is misplaced
in the export shows up the same way here, while a fault in the built-in renderer does not.
Set ROBOTBENCH_LEOCAD to the LeoCAD executable if it isn't on PATH or in a standard folder.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from robotbench.render.scene import view_direction


def find_leocad() -> Path | None:
    env = os.environ.get("ROBOTBENCH_LEOCAD")
    if env and Path(env).is_file():
        return Path(env)
    found = shutil.which("leocad") or shutil.which("LeoCAD")
    if found:
        return Path(found)
    for drive in ("C:", "D:", "E:"):
        for folder in ("Program Files", "Program Files (x86)"):
            exe = Path(f"{drive}/{folder}/LeoCAD/LeoCAD.exe")
            if exe.is_file():
                return exe
    return None


def camera_angles(view: str) -> tuple[float, float]:
    """LeoCAD latitude and longitude, in degrees, for a view name or "AZ,EL" string."""
    d, _ = view_direction(view)
    lat = float(np.degrees(np.arcsin(np.clip(d[1], -1.0, 1.0))))
    lon = float(np.degrees(np.arctan2(d[0], d[2])))
    return lat, lon


def render_leocad(
    model_path: str | Path,
    out: str | Path,
    view: str = "iso",
    size: tuple[int, int] = (1280, 960),
    perspective: bool = False,
) -> Path:
    """Render an .ldr, .mpd or TDL file with LeoCAD and write a PNG."""
    exe = find_leocad()
    if exe is None:
        raise RuntimeError("LeoCAD not found; install it or set ROBOTBENCH_LEOCAD to LeoCAD.exe")
    out = Path(out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(model_path).resolve()
        from robotbench.tdl.render import is_tdl

        if is_tdl(src):
            from robotbench.export.ldraw import write_mpd
            from robotbench.tdl.assemble import load

            src = write_mpd(load(src), Path(tmp) / "model.mpd")
        lat, lon = camera_angles(view)
        cmd = [str(exe), "-i", str(out), "-w", str(size[0]), "-h", str(size[1])]
        cmd += ["--camera-angles", f"{lat:.3f}", f"{lon:.3f}"]
        if not perspective:
            cmd.append("--orthographic")
        cmd.append(str(src))
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=300, cwd=tmp)
    if res.returncode != 0 or not out.is_file():
        raise RuntimeError(f"LeoCAD failed: {res.stdout}{res.stderr}".strip())
    return out
