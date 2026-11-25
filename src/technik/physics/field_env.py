"""The parts of an FLL environment folder that FieldWorld reads.

This reads only what the simulation needs from ``environment.yaml``: the table, the mat,
the areas, and the models with their poses and mounts. The full format, with rules and
scoring, is in the "FLL environments" section of ``docs/virtual-environment.md``.

Every position is in mat coordinates, in millimeters: the origin is the mat's bottom-left
corner, x runs along the mat's long side and y runs away from the bottom wall. A model's
``at: [x, y, heading]`` puts the middle of the model's footprint (as built in its TDL
file) at (x, y) and turns it heading degrees counterclockwise, seen from above.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MOUNTS = ("dual-lock", "loose", "dock")


@dataclass
class Placement:
    """One mission model or game piece on the field."""

    name: str
    file: Path
    at: tuple[float, float, float]  # x mm, y mm, heading deg
    mount: str = "dual-lock"
    vary: dict = field(default_factory=dict)  # referee start variation, not used yet


@dataclass
class FieldEnvironment:
    folder: Path
    name: str
    inside_mm: tuple[float, float]  # inside of the border walls
    wall_height_mm: float
    wall_thickness_mm: float
    mat_size_mm: tuple[float, float]
    mat_offset_mm: tuple[float, float]  # mat's bottom-left corner from the walls' inside one
    mat_image: Path | None
    areas: dict[str, np.ndarray]  # name -> (N, 2) outline, mm
    models: list[Placement]

    @property
    def walls_mm(self) -> tuple[float, float, float, float]:
        """The inside of the border walls (x0, y0, x1, y1) in mat coordinates."""
        ox, oy = self.mat_offset_mm
        return (-ox, -oy, self.inside_mm[0] - ox, self.inside_mm[1] - oy)


def _mat_offset(table: dict, inside: tuple[float, float], mat: tuple[float, float]):
    if "mat_offset_mm" in table:
        x, y = table["mat_offset_mm"]
        return float(x), float(y)
    align = str(table.get("mat_align", "bottom-center"))
    dx = (inside[0] - mat[0]) / 2
    if align == "bottom-center":
        return dx, 0.0
    if align == "center":
        return dx, (inside[1] - mat[1]) / 2
    if align == "bottom-left":
        return 0.0, 0.0
    raise ValueError(f"Unknown mat_align {align!r}. Use bottom-center, center or bottom-left.")


def load_field_environment(path: str | Path) -> FieldEnvironment:
    """Read an environment folder, or its environment.yaml file."""
    from ruamel.yaml import YAML

    path = Path(path)
    if path.is_dir():
        path = path / "environment.yaml"
    folder = path.parent
    data = YAML(typ="safe").load(path.read_text(encoding="utf-8")) or {}
    table = data.get("table") or {}
    mat = data.get("mat") or {}
    inside = tuple(float(v) for v in table.get("inside_mm", (2438, 1219)))
    mat_size = tuple(float(v) for v in mat.get("size_mm", inside))
    image = folder / mat["image"] if mat.get("image") else None
    if image is not None and not image.exists():
        image = None  # the mat image is supplied by the user and may be missing
    areas = {
        str(k): np.asarray(v, float).reshape(-1, 2) for k, v in (data.get("areas") or {}).items()
    }
    models: list[Placement] = []
    seen: dict[str, int] = {}
    for key, default_mount in (("models", "dual-lock"), ("pieces", "loose")):
        for item in data.get(key) or []:
            file = folder / item["file"]
            name = str(item.get("name") or file.name.split(".")[0])
            seen[name] = seen.get(name, 0) + 1
            if seen[name] > 1:
                name = f"{name}-{seen[name]}"
            mount = str(item.get("mount", default_mount))
            if mount not in MOUNTS:
                raise ValueError(f"{file.name}: mount {mount!r} isn't one of {', '.join(MOUNTS)}.")
            x, y, *h = (float(v) for v in item["at"])
            models.append(
                Placement(
                    name, file, (x, y, h[0] if h else 0.0), mount, dict(item.get("vary") or {})
                )
            )
    return FieldEnvironment(
        folder=folder,
        name=str(data.get("season") or data.get("name") or folder.name),
        inside_mm=inside,
        wall_height_mm=float(table.get("wall_height_mm", 64)),
        wall_thickness_mm=float(table.get("wall_thickness_mm", 38)),
        mat_size_mm=mat_size,
        mat_offset_mm=_mat_offset(table, inside, mat_size),
        mat_image=image,
        areas=areas,
        models=models,
    )
