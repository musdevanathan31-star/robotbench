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

The messages are for students, so they use the words of the practice table and whole
centimeters: "The robot is in the bottom wall. Move it up 2 cm."

``measure`` gives the numbers a mission handout uses to place the robot in a launch area: how
far the robot's nearest edge is from the bottom wall and from the launch area's edge line
(the red or blue line), which way it faces, and the dashed rulers the page draws for them.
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
# What a student calls each wall of the table, and which way the robot moves to leave it.
WALL_WORDS = {
    "south": ("the bottom wall", "up"),
    "north": ("the top wall", "down"),
    "west": ("the left wall", "right"),
    "east": ("the right wall", "left"),
}
# The edge line of each launch area: the straight side of the quarter circle, printed on the
# BIOGLOW mat as a red line (left) and a blue line (right).
LINE_WORDS = {"launch-left": "red line", "launch-right": "blue line"}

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
        cm = _cm_up(self.depth_mm)
        if self.what in WALL_WORDS:
            wall, way = WALL_WORDS[self.what]
            return f"{who} is in {wall}. Move it {way} {cm} cm."
        return f"{who} is inside the {self.label} model. Move it {cm} cm away."


def _cm_up(mm: float) -> int:
    """Whole centimeters, rounded up, at least 1: how far to move to be clear."""
    return max(1, math.ceil(mm / 10.0 - 1e-9))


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
        shapes.append(
            Shape(_hull(p[:, :2]), float(p[:, 2].min()), float(p[:, 2].max()), inst["model"])
        )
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


def push_to_wall(robot: RobotShape, fld: Field, start, ref, wall: str | None = None):
    """``start`` squared to the table (heading to the nearest 90 degrees, turned about the
    point between the wheels) and moved straight to ``wall`` ("south" and so on), or the
    nearest wall, until it touches. Returns the new start and the wall's name."""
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
    if wall not in gaps:
        wall = min(gaps, key=lambda k: gaps[k])
    move = gaps[wall] - CLEAR_MM
    dx, dy = {"south": (0, -move), "north": (0, move), "west": (-move, 0), "east": (move, 0)}[wall]
    from robotbench.studio.live import Start

    return Start(round(s.x + dx, 2), round(s.y + dy, 2), s.heading), wall


def push_to_line(robot: RobotShape, launch: Launch, start, ref, walls) -> object:
    """``start`` moved straight along the bottom wall until the robot's nearest edge is on
    the launch area's edge line, inside the area."""
    m = measure(robot, walls, launch, start, ref)
    from robotbench.studio import field as fieldmod

    mp = fieldmod.mat_from_start(start, ref)
    to = moved_to(m, launch, mp, line_cm=CLEAR_MM / 10.0)
    return fieldmod.start_from_mat(to["x"], to["y"], to["heading"], ref)


# --- measurements for placing the robot in a launch area --------------------------------


@dataclass
class Launch:
    """A launch area: its outline, its straight edge line x = ``line_x`` and the side of the
    line the area is on (+1 east of it, -1 west). ``along`` is the mat heading that faces
    along the bottom wall, away from the line."""

    name: str
    poly: np.ndarray
    line_x: float
    side: int
    line: str  # "red line"

    @property
    def along(self) -> float:
        return 0.0 if self.side > 0 else 180.0


def launch_areas(info) -> dict[str, Launch]:
    """The launch areas of a ``field.FieldInfo`` by name."""
    from robotbench.studio import field as fieldmod

    out = {}
    for name, spec in (info.areas or {}).items():
        if not str(name).startswith("launch"):
            continue
        try:
            lines = fieldmod._outlines(spec, info.mat_size_mm)
        except (KeyError, TypeError, ValueError):
            continue
        if not lines:
            continue
        poly = np.asarray(lines[0], float)
        # The edge line is the longest north-south side of the outline.
        best, line_x = 0.0, float(poly[:, 0].min())
        for a, b in zip(poly, np.roll(poly, -1, axis=0), strict=True):
            if abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) > best:
                best, line_x = abs(a[1] - b[1]), float(a[0])
        side = 1 if poly[:, 0].mean() > line_x else -1
        words = LINE_WORDS.get(str(name), "edge line")
        out[str(name)] = Launch(str(name), poly, line_x, side, words)
    return out


def nearest_launch(areas: dict[str, Launch], x: float) -> str | None:
    """The launch area whose edge line is nearest x mm."""
    if not areas:
        return None
    return min(areas, key=lambda n: abs(areas[n].line_x - x))


def _wrap(a: float) -> float:
    """An angle in degrees in (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def facing_words(turn: float, line: str, side: int = 1) -> str:
    """Which way the robot faces, from ``turn``: degrees to the left of facing along the
    bottom wall, away from the launch area's edge line. ``side`` is the launch area's side
    of the line: in the right area the robot faces west along the wall, so a left turn
    faces it toward the wall."""
    t = _wrap(turn)
    base = int(_wrap(round(t / 90.0) * 90.0))
    off = int(round(_wrap(t - base)))
    names = {
        0: "Facing along the wall",
        90 * side: "Facing away from the wall",
        -90 * side: "Facing the wall",
        180: f"Facing the {line}",
    }
    if off == 0:
        return names[base]
    side = "left" if off > 0 else "right"
    if base == 0:
        return f"Turned {abs(off)}° {side}"
    return f"{names[base]}, turned {abs(off)}° {side}"


def _cm(mm: float) -> int:
    return int(math.floor(mm / 10.0 + 0.5))


@dataclass
class Measure:
    """Where the robot is in a launch area, in the words of the mission handouts."""

    area: str
    line: str
    wall_mm: float  # nearest edge to the bottom wall; below 0 is in the wall
    line_mm: float  # nearest edge to the edge line; below 0 is past it, out of the area
    turn: float  # degrees left of facing along the wall
    rulers: list[dict]
    side: int = 1  # the launch area's side of its edge line
    outside: str | None = None  # the warning when part of the robot is out of the area

    @property
    def wall_cm(self) -> int:
        return _cm(self.wall_mm)

    @property
    def line_cm(self) -> int:
        return _cm(self.line_mm)

    def text(self) -> str:
        """Such as "5 cm from the bottom wall, 10 cm from the red line"."""
        if self.wall_mm < -TOL_MM:
            wall = "in the bottom wall"
        elif self.wall_cm == 0:
            wall = "against the bottom wall"
        else:
            wall = f"{self.wall_cm} cm from the bottom wall"
        if self.line_mm < -TOL_MM:
            line = f"{max(1, -self.line_cm)} cm past the {self.line}"
        elif self.line_cm == 0:
            line = f"on the {self.line}"
        else:
            line = f"{self.line_cm} cm from the {self.line}"
        return f"{wall}, {line}"

    def message(self) -> dict:
        t = _wrap(self.turn)
        return {
            "area": self.area,
            "line": self.line,
            "wall_cm": self.wall_cm,
            "line_cm": self.line_cm,
            "wall_mm": round(self.wall_mm, 1),
            "line_mm": round(self.line_mm, 1),
            "turn": int(round(t)),
            "facing": facing_words(t, self.line, self.side),
            "text": self.text(),
            "rulers": self.rulers,
            "outside": self.outside,
        }


def measure(robot: RobotShape, walls, launch: Launch, start, ref, names=None) -> Measure:
    """The robot's distances from the bottom wall and the launch area's edge line, measured
    from its nearest edge (attachments included, as the handouts measure them), the way it
    faces, the two rulers and a warning when part of it is out of the launch area."""
    from robotbench.studio import field as fieldmod

    polys = robot.placed(start)
    pts = np.concatenate(polys) if polys else np.zeros((1, 2))
    y0 = float(walls[1])
    i = int(np.argmin(pts[:, 1]))
    wall_mm = float(pts[i, 1] - y0)
    px, py = (float(v) for v in pts[i])
    if launch.side > 0:
        j = int(np.argmin(pts[:, 0]))
        line_mm = float(pts[j, 0] - launch.line_x)
    else:
        j = int(np.argmax(pts[:, 0]))
        line_mm = float(launch.line_x - pts[j, 0])
    qx, qy = (float(v) for v in pts[j])
    heading = fieldmod.mat_from_start(start, ref)["heading"]
    turn = _wrap(heading - launch.along)
    rulers = [
        {
            "what": "wall",
            "from": [round(px, 1), round(py, 1)],
            "to": [round(px, 1), y0],
            "cm": _cm(wall_mm),
        },
        {
            "what": "line",
            "from": [round(qx, 1), round(qy, 1)],
            "to": [launch.line_x, round(qy, 1)],
            "cm": _cm(line_mm),
        },
    ]
    m = Measure(launch.name, launch.line, wall_mm, line_mm, turn, rulers, launch.side)
    m.outside = _outside(robot, polys, launch, y0, turn, names or {}, line_mm)
    return m


def _outside(robot, polys, launch: Launch, y0, turn, names, line_mm) -> str | None:
    """The warning for a robot partly out of its launch area: past the edge line, or past
    the curved line. A part in the wall gets the wall message instead."""
    from robotbench.environment import geometry as geo

    def who(owner: str, back: bool) -> str:
        if owner == "attachment":
            return names.get("attachment") or "The attachment"
        return "The back of the robot" if back else "The robot"

    if line_mm < -TOL_MM:
        owner = "robot"
        for poly, o in zip(polys, robot.owner, strict=True):
            if launch.side > 0:
                far = poly[:, 0].min() - launch.line_x
            else:
                far = launch.line_x - poly[:, 0].max()
            if far < -TOL_MM and o == "attachment" and far <= line_mm + TOL_MM:
                owner = o
        back = owner == "robot" and abs(_wrap(turn)) < 45
        return (
            f"{who(owner, back)} is {_cm_up(-line_mm)} cm past the {launch.line}. "
            "Move it back into the launch area."
        )
    area = [tuple(p) for p in launch.poly]
    worst, owner = 0.0, "robot"
    if not polys:
        return None
    allp = np.concatenate(polys).copy()
    which = np.repeat(np.arange(len(polys)), [len(p) for p in polys])
    # Leave out what the wall message or the line message covers.
    allp[:, 1] = np.maximum(allp[:, 1], max(y0, float(launch.poly[:, 1].min())))
    if launch.side > 0:
        allp[:, 0] = np.maximum(allp[:, 0], launch.line_x)
    else:
        allp[:, 0] = np.minimum(allp[:, 0], launch.line_x)
    # Points well inside the area can't be outside it; only the rest go through the exact
    # test. This keeps a key press in Move robot quick for a 250-part robot.
    out = ~_well_inside(allp, launch.poly)
    for k in np.unique(which[out]):
        o = robot.owner[int(k)]
        p = allp[out & (which == k)]
        d = geo.outside_by([tuple(q) for q in p], area)
        if d > worst:
            worst, owner = d, o
    if worst <= TOL_MM:
        return None
    return (
        f"{who(owner, False)} is {_cm_up(worst)} cm past the curved line of the launch area. "
        "Move it back toward the corner."
    )


def _well_inside(pts: np.ndarray, poly: np.ndarray, margin: float = 0.01) -> np.ndarray:
    """For each point (n, 2), True when it's inside the polygon (even-odd rule) and more
    than ``margin`` mm from every edge."""
    a = np.asarray(poly, float)
    b = np.roll(a, -1, axis=0)
    x, y = pts[:, 0:1], pts[:, 1:2]
    ay, by = a[:, 1][None], b[:, 1][None]
    ax, bx = a[:, 0][None], b[:, 0][None]
    crosses = (ay > y) != (by > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xs = ax + (y - ay) * (bx - ax) / (by - ay)
    inside = (np.sum(crosses & (x < xs), axis=1) % 2) == 1
    e = b - a
    ll = np.maximum((e**2).sum(1), 1e-12)[None]
    t = np.clip(((x - ax) * e[:, 0][None] + (y - ay) * e[:, 1][None]) / ll, 0.0, 1.0)
    d = np.hypot(ax + t * e[:, 0][None] - x, ay + t * e[:, 1][None] - y).min(axis=1)
    return inside & (d > margin)


def moved_to(m: Measure, launch: Launch, mat_pose: dict, wall_cm=None, line_cm=None) -> dict:
    """The mat pose (point between the wheels) that puts the robot's nearest edge
    ``wall_cm`` from the bottom wall and ``line_cm`` from the edge line. A distance that is
    None stays as it is, and so does the heading."""
    x, y = float(mat_pose["x"]), float(mat_pose["y"])
    if wall_cm is not None:
        y += float(wall_cm) * 10.0 - m.wall_mm
    if line_cm is not None:
        x += launch.side * (float(line_cm) * 10.0 - m.line_mm)
    return {"x": round(x, 2), "y": round(y, 2), "heading": float(mat_pose["heading"])}


def turned_to(
    robot: RobotShape, walls, launch: Launch, start, ref, turn: float
) -> tuple[float, float, float]:
    """The mat pose for facing ``turn`` degrees left of along the wall, with the robot's
    nearest edges kept at the same distances from the bottom wall and the edge line."""
    from robotbench.studio import field as fieldmod

    before = measure(robot, walls, launch, start, ref)
    mp = fieldmod.mat_from_start(start, ref)
    h = (launch.along + float(turn)) % 360.0
    s = fieldmod.start_from_mat(mp["x"], mp["y"], h, ref)
    after = measure(robot, walls, launch, s, ref)
    to = moved_to(
        after,
        launch,
        {"x": mp["x"], "y": mp["y"], "heading": h},
        wall_cm=before.wall_mm / 10.0,
        line_cm=before.line_mm / 10.0,
    )
    return to["x"], to["y"], to["heading"]
