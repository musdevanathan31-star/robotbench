"""Where the robot may stand at the start: no part of the robot or its attachments inside a
wall of the table or a mission model.

The check is done from above, part by part. Each part is the outline of its mesh's bounding
box seen from above (a convex polygon in mat millimeters) with the box's height range. Two
parts touch when their outlines overlap (separating axis test) and their height ranges
overlap by more than ``Z_TOL_MM``. A wall is a line on the mat that a robot part lower than
the wall may not cross.

The robot is in the frame the page draws it in: the glTF instances of ``live.Robot`` with
the floor at z = 0, moved by a ``live.Start`` (turned ``heading`` degrees about the model
origin, then moved ``x``, ``y`` mm). The field parts come from the studio's field instances
(``field.load_instances``), so the check matches what's on screen.

The messages are for students, so they use plain words: "The robot is inside the south wall.
Move it 12 mm away."
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from robotbench.export.gltf import C4, gltf_matrix

TOL_MM = 0.5  # deeper than this counts
Z_TOL_MM = 1.0  # height ranges must share more than this
CLEAR_MM = 0.5  # the gap "Push against the wall" leaves
WALLS = ("south", "north", "west", "east")

_CORNERS = np.array([[x, y, z, 1.0] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float)


def _hull(points: np.ndarray) -> np.ndarray:
    """Convex hull of (n, 2) points, counterclockwise (Andrew's monotone chain)."""
    pts = sorted({(round(float(x), 6), round(float(y), 6)) for x, y in points})
    if len(pts) <= 2:
        return np.array(pts, float)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], float)


def _box_points(gltf_m: np.ndarray, bbox) -> np.ndarray:
    """The 8 corners of an LDU mesh box under a glTF matrix, as (x mm, y mm, z mm) with mat
    axes: glTF x is mat x, glTF -z is mat y, glTF y is up."""
    bb = np.asarray(bbox, float)
    local = np.c_[bb[0] + _CORNERS[:, :3] * (bb[1] - bb[0]), np.ones(8)]
    g = (gltf_m @ C4 @ local.T).T[:, :3] * 1000.0
    return np.c_[g[:, 0], -g[:, 2], g[:, 1]]


@dataclass
class Shape:
    """One part from above: its outline (counterclockwise, mm), height range and who owns it."""

    poly: np.ndarray
    z0: float
    z1: float
    owner: str  # "robot", "attachment", or a mission model id


@dataclass
class Problem:
    """A robot part inside a wall or a mission model."""

    what: str  # "south wall", or a model id
    label: str  # "the south wall", "M01 Drone Survey"
    part: str  # "robot" or "attachment"
    depth_mm: float

    def text(self, names: dict[str, str]) -> str:
        who = names.get(self.part) or ("The robot" if self.part == "robot" else "The attachment")
        mm = max(1, math.ceil(self.depth_mm))
        return f"{who} is inside {self.label}. Move it {mm} mm away."


@dataclass
class Field:
    """The walls (x0, y0, x1, y1, height) and the mission model parts, in mat mm."""

    walls: tuple[float, float, float, float, float]
    shapes: list[Shape] = field(default_factory=list)
    labels: dict[str, str] = field(default_factory=dict)  # model id -> "M01 Drone Survey"

    def __post_init__(self):
        self._boxes = (
            np.array([[*s.poly.min(0), *s.poly.max(0)] for s in self.shapes], float)
            if self.shapes
            else np.zeros((0, 4))
        )
        self._z = np.array([[s.z0, s.z1] for s in self.shapes], float).reshape(-1, 2)


def field_shapes(info, instances: list[dict], catalog, labels: dict[str, str]) -> Field:
    """The ``Field`` for a ``field.FieldInfo`` and its instances (``field.load_instances``,
    with ``ldraw`` and ``m``)."""
    x0, y0, x1, y1 = info.walls_mm
    shapes = []
    for inst in instances:
        try:
            bbox = catalog.meshes.get(inst["ldraw"]).bbox
        except Exception:  # a part with no mesh takes no room
            continue
        if not np.isfinite(np.asarray(bbox, float)).all():
            continue
        m = np.array(inst["m"], float).reshape(4, 4).T
        p = _box_points(m, bbox)
        shapes.append(Shape(_hull(p[:, :2]), float(p[:, 2].min()), float(p[:, 2].max()), inst["model"]))
    return Field((x0, y0, x1, y1, float(info.wall_height_mm)), shapes, dict(labels))


class RobotShape:
    """The robot's parts as placed in its file, floor at z = 0, in the page's frame."""

    def __init__(self, robot, catalog):
        local = []
        for inst in robot.asm.placed():
            if inst.hidden:
                continue
            owner = "attachment" if inst.id.split("/")[0].startswith("att") else "robot"
            for body in inst.part.bodies:
                try:
                    bbox = catalog.meshes.get(body.ldraw).bbox
                except Exception:
                    continue
                if not np.isfinite(np.asarray(bbox, float)).all():
                    continue
                p = _box_points(gltf_matrix(inst.matrix @ body.matrix), bbox)
                local.append((p, owner))
        low = min((float(p[:, 2].min()) for p, _ in local), default=0.0)
        self.polys = [_hull(p[:, :2]) for p, _ in local]
        self.z = np.array([[p[:, 2].min() - low, p[:, 2].max() - low] for p, _ in local], float)
        self.owner = [o for _, o in local]

    def placed(self, start) -> list[np.ndarray]:
        a = math.radians(start.heading)
        r = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        t = np.array([start.x, start.y], float)
        return [p @ r.T + t for p in self.polys]


def _sat_depth(a: np.ndarray, b: np.ndarray) -> float:
    """How far two convex polygons overlap (the smallest push that parts them), 0 if apart."""
    best = math.inf
    for poly in (a, b):
        n = len(poly)
        if n < 2:
            continue
        e = np.roll(poly, -1, axis=0) - poly
        normals = np.c_[-e[:, 1], e[:, 0]]
        lens = np.linalg.norm(normals, axis=1)
        keep = lens > 1e-9
        normals = normals[keep] / lens[keep, None]
        pa = a @ normals.T
        pb = b @ normals.T
        overlap = np.minimum(pa.max(0), pb.max(0)) - np.maximum(pa.min(0), pb.min(0))
        if overlap.size:
            m = float(overlap.min())
            if m <= 0:
                return 0.0
            best = min(best, m)
    return 0.0 if best is math.inf else best


def problems(robot: RobotShape, fld: Field, start) -> list[Problem]:
    """Every wall and mission model a robot part is inside at ``start``, deepest part each."""
    polys = robot.placed(start)
    x0, y0, x1, y1, wall_h = fld.walls
    worst: dict[str, tuple[float, str]] = {}  # wall or model -> (depth, part)

    def note(what, part, depth):
        if depth > TOL_MM and depth > worst.get(what, (0.0, ""))[0]:
            worst[what] = (depth, part)

    for poly, (z0, _z1), owner in zip(polys, robot.z, robot.owner, strict=True):
        if z0 < wall_h:
            note("south", owner, y0 - poly[:, 1].min())
            note("north", owner, poly[:, 1].max() - y1)
            note("west", owner, x0 - poly[:, 0].min())
            note("east", owner, poly[:, 0].max() - x1)
    near = np.zeros(0, int)
    if len(fld.shapes):
        allp = np.concatenate(polys)
        lo, hi = allp.min(0), allp.max(0)
        b = fld._boxes
        near = np.flatnonzero(
            (b[:, 0] < hi[0]) & (b[:, 2] > lo[0]) & (b[:, 1] < hi[1]) & (b[:, 3] > lo[1])
        )
    if len(near):
        boxes, zr = fld._boxes[near], fld._z[near]
        for poly, (z0, z1), owner in zip(polys, robot.z, robot.owner, strict=True):
            lo, hi = poly.min(0), poly.max(0)
            hit = (
                (boxes[:, 0] < hi[0])
                & (boxes[:, 2] > lo[0])
                & (boxes[:, 1] < hi[1])
                & (boxes[:, 3] > lo[1])
                & (np.minimum(zr[:, 1], z1) - np.maximum(zr[:, 0], z0) > Z_TOL_MM)
            )
            for i in np.flatnonzero(hit):
                s = fld.shapes[int(near[i])]
                note(s.owner, owner, _sat_depth(poly, s.poly))
    out = []
    for what, (d, part) in sorted(worst.items(), key=lambda kv: -kv[1][0]):
        label = f"the {what} wall" if what in WALLS else fld.labels.get(what, what)
        out.append(Problem(what, label, part, d))
    return out


def clear_along(robot: RobotShape, fld: Field, frm, to, steps: int = 12):
    """The pose nearest ``to`` on the way from ``frm`` (clear) to ``to`` that is still clear,
    for dragging: the robot stops where it first touches a wall or a model."""
    from robotbench.studio.live import Start

    if not problems(robot, fld, to):
        return to
    if problems(robot, fld, frm):
        return to  # already inside something: let the student drag it out

    def at(t):
        return Start(
            frm.x + (to.x - frm.x) * t,
            frm.y + (to.y - frm.y) * t,
            frm.heading + (to.heading - frm.heading) * t,
        )

    lo, hi = 0.0, 1.0
    for _ in range(steps):
        mid = (lo + hi) / 2
        if problems(robot, fld, at(mid)):
            hi = mid
        else:
            lo = mid
    s = at(lo)
    return Start(round(s.x, 2), round(s.y, 2), round(s.heading, 3))


def push_to_wall(robot: RobotShape, fld: Field, start, ref) -> tuple[object, str]:
    """``start`` squared to the table (heading to the nearest 90 degrees, turned about the
    point between the wheels) and moved straight to the nearest wall until it touches.
    Returns the new start and the wall's name."""
    from robotbench.studio import field as fieldmod

    mp = fieldmod.mat_from_start(start, ref)
    h = round(mp["heading"] / 90.0) * 90.0
    s = fieldmod.start_from_mat(mp["x"], mp["y"], h, ref)
    x0, y0, x1, y1, wall_h = fld.walls
    low = [p for p, z in zip(robot.placed(s), robot.z, strict=True) if z[0] < wall_h]
    pts = np.concatenate(low) if low else np.zeros((1, 2))
    gaps = {
        "south": pts[:, 1].min() - y0,
        "north": y1 - pts[:, 1].max(),
        "west": pts[:, 0].min() - x0,
        "east": x1 - pts[:, 0].max(),
    }
    wall = min(gaps, key=lambda k: gaps[k])
    move = gaps[wall] - CLEAR_MM
    dx, dy = {"south": (0, -move), "north": (0, move), "west": (-move, 0), "east": (move, 0)}[wall]
    from robotbench.studio.live import Start

    return Start(round(s.x + dx, 2), round(s.y + dy, 2), s.heading), wall
