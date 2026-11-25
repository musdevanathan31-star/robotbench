"""Areas on the mat and oriented boxes, with the inside tests the rules and scoring use.

Mat coordinates are millimeters with the origin at the mat's bottom left corner (the home
side), x along the long edge to the right, y toward the top wall and z up. Headings are
degrees counterclockwise from +x.

Rule 23 of the BIOGLOW rulebook says the lines and the space above an area count as in, so
every test here treats a point on an area's outline as inside, and ignores height.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal

import numpy as np

Relation = Literal["completely", "partly", "outside"]
EPS = 1e-6

Point = tuple[float, float]


def rotation_z(deg: float) -> np.ndarray:
    """3x3 rotation about the vertical axis."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Box:
    """An oriented box: a center, half sizes along the box's own axes, and a rotation.

    The rotation's columns are the box's x, y and z axes in mat coordinates.
    """

    center: tuple[float, float, float]
    half: tuple[float, float, float]
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    name: str = ""

    @staticmethod
    def flat(
        x: float,
        y: float,
        w: float,
        d: float,
        h: float,
        heading: float = 0.0,
        z0: float = 0.0,
        name: str = "",
    ) -> Box:
        """A box standing on height z0, w long along its heading, d wide and h tall."""
        return Box((x, y, z0 + h / 2), (w / 2, d / 2, h / 2), rotation_z(heading), name)

    def corners(self) -> np.ndarray:
        """The 8 corners in mat coordinates, shape (8, 3)."""
        signs = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)
        local = signs * np.asarray(self.half, float)
        return local @ np.asarray(self.rotation, float).T + np.asarray(self.center, float)

    def footprint(self) -> list[Point]:
        """The outline seen from above, as a convex polygon counterclockwise."""
        return convex_hull([(float(p[0]), float(p[1])) for p in self.corners()])

    def top(self) -> float:
        return float(self.corners()[:, 2].max())

    def bottom(self) -> float:
        return float(self.corners()[:, 2].min())

    def moved(self, x: float, y: float, heading: float, z: float = 0.0) -> Box:
        """This box carried by a pose (x, y, heading, z) of the frame it was given in."""
        r = rotation_z(heading)
        c = r @ np.asarray(self.center, float) + np.array([x, y, z])
        return Box(
            tuple(float(v) for v in c), self.half, r @ np.asarray(self.rotation, float), self.name
        )


def points_box(points: np.ndarray, name: str = "") -> Box:
    """The axis-aligned box around an (n, 3) array of points."""
    lo, hi = points.min(0), points.max(0)
    return Box(
        tuple(float(v) for v in (lo + hi) / 2),
        tuple(float(v) for v in (hi - lo) / 2),
        np.eye(3),
        name,
    )


def convex_hull(points: list[Point]) -> list[Point]:
    """Andrew's monotone chain, counterclockwise, without repeated points."""
    pts = sorted(set((round(x, 9), round(y, 9)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[Point] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[Point] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _edges(poly: list[Point]):
    n = len(poly)
    for i in range(n):
        yield poly[i], poly[(i + 1) % n]


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - (a[0] + t * ax), p[1] - (a[1] + t * ay))


def boundary_distance(p: Point, poly: list[Point]) -> float:
    return min(_seg_dist(p, a, b) for a, b in _edges(poly))


def contains(poly: list[Point], p: Point, tol: float = 1e-6) -> bool:
    """Whether p is inside poly or on its outline (within tol mm)."""
    if boundary_distance(p, poly) <= tol:
        return True
    inside = False
    x, y = p
    for (x1, y1), (x2, y2) in _edges(poly):
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if xc > x:
                inside = not inside
    return inside


def strictly_inside(poly: list[Point], p: Point, tol: float = 1e-6) -> bool:
    return contains(poly, p, 0.0) and boundary_distance(p, poly) > tol


def _orient(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _proper_cross(a: Point, b: Point, c: Point, d: Point) -> bool:
    """Segments ab and cd cross at one point inside both, not at an end or along a line."""
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    return o1 * o2 < -EPS and o3 * o4 < -EPS


def _touch(a: Point, b: Point, c: Point, d: Point) -> bool:
    if _proper_cross(a, b, c, d):
        return True
    return (
        min(_seg_dist(c, a, b), _seg_dist(d, a, b), _seg_dist(a, c, d), _seg_dist(b, c, d)) <= 1e-6
    )


def relation(shape: list[Point], area: list[Point]) -> Relation:
    """Whether a shape seen from above is completely in an area, partly in it, or outside.

    Both are simple polygons. Touching the outline counts as in.
    """
    inside = [contains(area, p) for p in shape]
    crossing = any(_proper_cross(a, b, c, d) for a, b in _edges(shape) for c, d in _edges(area))
    poke = any(strictly_inside(shape, q) for q in area) if len(shape) >= 3 else False
    if all(inside) and not crossing and not poke:
        return "completely"
    if (
        any(inside)
        or poke
        or any(_touch(a, b, c, d) for a, b in _edges(shape) for c, d in _edges(area))
    ):
        return "partly"
    if len(shape) >= 3 and any(contains(shape, q) for q in area):
        return "partly"
    return "outside"


def outside_by(shape: list[Point], area: list[Point]) -> float:
    """How far the shape reaches outside the area, in mm. 0 when it's completely in."""
    worst = 0.0
    for p in shape:
        if not contains(area, p):
            worst = max(worst, boundary_distance(p, area))
    return worst


def arc_polygon(
    cx: float, cy: float, r: float, start_deg: float, end_deg: float, segments: int = 24
) -> list[Point]:
    """A pie slice: the center, then points along the arc from start to end."""
    pts: list[Point] = [(cx, cy)]
    for i in range(segments + 1):
        a = math.radians(start_deg + (end_deg - start_deg) * i / segments)
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def polygon_area(poly: list[Point]) -> float:
    return 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in _edges(poly))


def is_simple(poly: list[Point]) -> bool:
    """No two edges that aren't neighbors touch."""
    edges = list(_edges(poly))
    n = len(edges)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            if _touch(*edges[i], *edges[j]):
                return False
    return True
