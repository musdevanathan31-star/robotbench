"""Boxes for each part of an assembly placed on the mat, and the electronics it carries.

TDL model coordinates are LDraw units with -Y up. A robot file uses +X for the robot's front
and +Z for its left (README of examples/fll/bioglow), so a part at model (x, y, z) sits at
(x, z, -y) in the robot's own mat-style frame: x forward, y left, z up. ``place`` then turns
that frame by the heading and moves it to the pose on the mat.

Part boxes need the part meshes, so they need the LDraw library in the cache.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass

import numpy as np

from robotbench.environment.geometry import Box, points_box

LDU_MM = 0.4
# model (LDraw) axes -> robot frame (x forward, y left, z up), in mm
TO_ROBOT = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]) * LDU_MM

SENSOR_TYPES = {
    "spike-color-sensor": "color",
    "spike-distance-sensor": "distance",
    "spike-force-sensor": "force",
}


def part_name(inst) -> str:
    """The name a message uses for a part: its instance id in words."""
    return inst.id.replace("_", " ").replace("/", ", ")


def local_boxes(asm) -> list[Box]:
    """One box per visible placed part, in the robot frame, mm, before the pose."""
    out = []
    corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float)
    for inst in asm.placed():
        if inst.hidden:
            continue
        pts = []
        for b in inst.part.bodies:
            mesh = asm.catalog.meshes.get(b.ldraw)
            bb = np.asarray(mesh.bbox, float)
            if not np.isfinite(bb).all():
                continue
            local = bb[0] + corners * (bb[1] - bb[0])
            m = inst.matrix @ b.matrix
            pts.append(local @ m[:3, :3].T + m[:3, 3])
        if pts:
            out.append(points_box(np.concatenate(pts) @ TO_ROBOT.T, part_name(inst)))
    return out


def place(boxes: list[Box], x: float, y: float, heading: float, on_mat: bool = True) -> list[Box]:
    """Carry robot-frame boxes to a pose on the mat. With on_mat, the lowest part sits at 0."""
    if not boxes:
        return []
    dz = -min(b.bottom() for b in boxes) if on_mat else 0.0
    return [b.moved(x, y, heading, dz) for b in boxes]


def assembly_boxes(asm, x: float = 0.0, y: float = 0.0, heading: float = 0.0) -> list[Box]:
    return place(local_boxes(asm), x, y, heading)


def overall(boxes: list[Box], name: str = "") -> Box:
    """The box around several boxes, aligned with the first box's axes."""
    r = np.asarray(boxes[0].rotation, float)
    pts = np.concatenate([b.corners() for b in boxes]) @ r
    b = points_box(pts, name)
    return Box(tuple(float(v) for v in r @ np.asarray(b.center)), b.half, r, name)


@dataclass
class Electronics:
    controllers: int = 0
    motors: int = 0
    sensors: Counter | None = None

    def __add__(self, other: Electronics) -> Electronics:
        return Electronics(
            self.controllers + other.controllers,
            self.motors + other.motors,
            (self.sensors or Counter()) + (other.sensors or Counter()),
        )


def electronics(asm) -> Electronics:
    """Hubs, motors and sensor types in an assembly, from the catalog part kinds."""
    out = Electronics(sensors=Counter())
    for inst in asm.placed():
        kind = inst.part.kind
        if kind == "hub":
            out.controllers += 1
        elif kind == "motor":
            out.motors += 1
        elif kind == "sensor":
            out.sensors[SENSOR_TYPES.get(inst.part.name, inst.part.name)] += 1
    return out
