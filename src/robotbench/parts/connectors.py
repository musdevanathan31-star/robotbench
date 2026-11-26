"""Connectors: named attachment points on parts, built from snap cylinders.

A connector has a kind, a center, an axis, a reference direction perpendicular to the axis,
and a length along the axis. Male connectors (pins, axles) run from end A at
``start = center - axis * length / 2`` to end B. A station ``s`` on a male connector is the
point ``start + axis * 20 * s``, so station 0 is end A and stations count in studs.

Female holes keep the axis direction LDCad gives them. The side a hole's axis points
toward is its positive side.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from robotbench.parts.snap import Cylinder

STUD = 20.0  # LDU per stud

PIN_HOLE = "pin_hole"
AXLE_HOLE = "axle_hole"
PIN = "pin"
AXLE = "axle"
STUD_KIND = "stud"
GEAR = "gear"
BALL = "ball"
SOCKET = "socket"
RIM = "rim"  # the seat on a wheel hub that a tire fits over
TIRE = "tire"  # the inside of a tire
ANTISTUD = "antistud"  # a stud receptacle on the underside of a brick, plate, tile or slope
STUD_DEPTH = 4.0  # LDU a stud reaches into an antistud

FEMALE_KINDS = frozenset({PIN_HOLE, AXLE_HOLE})
MALE_KINDS = frozenset({PIN, AXLE, STUD_KIND})


@dataclass
class Connector:
    name: str
    kind: str
    center: np.ndarray  # part coordinates, LDU
    axis: np.ndarray  # unit vector
    ref: np.ndarray  # unit vector perpendicular to axis
    length: float
    slide: bool = False
    body: str = "main"
    aliases: list[str] = field(default_factory=list)
    radius: float = 0.0  # pitch radius for gear teeth
    outward: bool = False  # axis points out of the part; keep its sign
    teeth: int = 0
    gear_type: str = ""

    @property
    def gender(self) -> str:
        if self.kind in FEMALE_KINDS or self.kind in (SOCKET, TIRE, ANTISTUD):
            return "F"
        if self.kind in MALE_KINDS or self.kind in (BALL, RIM):
            return "M"
        return "-"

    @property
    def start(self) -> np.ndarray:
        return self.center - self.axis * self.length / 2

    @property
    def end(self) -> np.ndarray:
        return self.center + self.axis * self.length / 2

    @property
    def studs(self) -> float:
        return self.length / STUD

    def point(self, station: float) -> np.ndarray:
        return self.start + self.axis * STUD * station

    def frame(self, station: float | None = None) -> np.ndarray:
        """4x4 frame with columns ref, axis x ref, axis and the origin at the center or station."""
        m = np.eye(4)
        x, a = self.ref, self.axis
        # axis x ref, written out: np.cross costs about ten times as much on 3-vectors, and
        # placement calls this tens of thousands of times.
        y = (a[1] * x[2] - a[2] * x[1], a[2] * x[0] - a[0] * x[2], a[0] * x[1] - a[1] * x[0])
        m[:3, 0], m[:3, 1], m[:3, 2] = x, y, a
        m[:3, 3] = self.center if station is None else self.point(station)
        return m

    def to_dict(self) -> dict:
        d = {
            "name": self.name,
            "kind": self.kind,
            "center": [round(float(v), 3) for v in self.center],
            "axis": [round(float(v), 4) for v in self.axis],
            "length": round(float(self.length), 3),
        }
        if self.body != "main":
            d["body"] = self.body
        if self.aliases:
            d["aliases"] = list(self.aliases)
        if self.kind == GEAR:
            d["teeth"] = self.teeth
            d["gear_type"] = self.gear_type
            d["radius"] = round(float(self.radius), 4)
        return d


# --- cylinders to segments -------------------------------------------------------------


def _section_type(shape: str, radius: float) -> str:
    s = shape.upper()
    if s == "A":
        return "axle"
    if s in ("_L", "L_"):
        return "pin"
    if s == "R":
        if radius <= 6.6:
            return "pin"
        return "collar"
    return "other"


def _runs(c: Cylinder) -> list[list]:
    """Contiguous runs [type, t0, t1] along the cylinder, measured from its start."""
    runs: list[list] = []
    t = 0.0
    for s in c.sections:
        kind = _section_type(s.shape, s.radius)
        if runs and runs[-1][0] == kind:
            runs[-1][2] = t + s.length
        else:
            runs.append([kind, t, t + s.length])
        t += s.length
    return runs


def _snap10(x: float) -> float:
    r = round(x / 10) * 10
    return r if abs(r - x) <= 2.5 else x


def male_segments(c: Cylinder) -> list[tuple[str, float, float]]:
    """Split a male cylinder into (kind, t0, t1) pieces: pins in 1-stud chunks, axles whole."""
    runs = _runs(c)
    tip = runs[-1] if runs else None
    if (
        tip is not None
        and tip[0] == "pin"
        and tip[2] - tip[1] <= 6.5
        and 5.5 <= c.sections[-1].radius <= 6.5
        and all(r[0] == "collar" for r in runs[:-1])
    ):
        # A stud, alone or standing on a collar (the rim of a round plate or tile).
        return [(STUD_KIND, tip[1], tip[2])]
    # Give each collar to its neighbors: split it in the middle, or absorb it at an end.
    merged: list[list] = []
    for i, (kind, t0, t1) in enumerate(runs):
        if kind != "collar":
            merged.append([kind, t0, t1])
            continue
        prev_ok = i > 0 and runs[i - 1][0] in ("pin", "axle")
        next_ok = i + 1 < len(runs) and runs[i + 1][0] in ("pin", "axle")
        mid = _snap10((t0 + t1) / 2)
        if prev_ok and next_ok:
            merged[-1][2] = mid
            runs[i + 1][1] = mid
        elif prev_ok:
            merged[-1][2] = t1
        elif next_ok:
            runs[i + 1][1] = t0
    out: list[tuple[str, float, float]] = []
    total = c.length
    for kind, t0, t1 in merged:
        if kind == "pin":
            if total <= 6.5:
                out.append((STUD_KIND, t0, t1))
                continue
            n = max(1, round((t1 - t0) / STUD))
            step = (t1 - t0) / n
            out.extend((PIN, t0 + k * step, t0 + (k + 1) * step) for k in range(n))
        elif kind == "axle":
            out.append((AXLE, t0, t1))
    return out


def female_kind(c: Cylinder) -> str | None:
    shapes = {s.shape.upper() for s in c.sections}
    if "A" in shapes:
        return AXLE_HOLE
    radii = [s.radius for s in c.sections if s.shape.upper() == "R"]
    if not radii or shapes - {"R", "_L", "L_"}:
        return None
    if min(radii) < 5.5:
        return None  # bar holders and similar small holes
    if min(radii) > 7.0 and c.length <= 8:
        return None  # antistud
    if c.length < 8:
        return None
    return PIN_HOLE


def antistud_seat(c: Cylinder) -> tuple[np.ndarray, np.ndarray] | None:
    """Seat center and inward axis if c is a stud receptacle, else None.

    LDCad marks the underside of bricks, plates, tiles and slopes with female cylinders of
    stud radius (round or square, 6 LDU) closed at one end. A stud enters at the open end and
    reaches STUD_DEPTH in, so the seat is that first stretch, and its axis points into the
    part. Technic pin holes are open at both ends and are left alone.
    """
    if c.gender != "F" or c.caps not in ("one", "a", "b") or not c.sections:
        return None
    if c.length > 24.5 or c.length < 3.5:
        return None
    for s in c.sections:
        if s.shape.upper() not in ("R", "S") or not 5.5 <= s.radius <= 6.5:
            return None
    d = c.direction / np.linalg.norm(c.direction)
    if c.caps == "a":  # closed at the start, open at the far end
        opening, inward = c.start + d * c.length, -d
    else:
        opening, inward = c.start, d
    return opening + inward * STUD_DEPTH / 2, inward


def _perpendicular(axis: np.ndarray, hint: np.ndarray) -> np.ndarray:
    r = hint - axis * float(hint @ axis)
    n = np.linalg.norm(r)
    if n < 1e-6:
        r = np.cross(axis, [1.0, 0, 0])
        if np.linalg.norm(r) < 1e-6:
            r = np.cross(axis, [0, 1.0, 0])
        n = np.linalg.norm(r)
    return r / n


def from_cylinders(cyls: list[Cylinder], body: str = "main") -> list[Connector]:
    """Unnamed connectors from snap cylinders, with duplicates and split halves merged."""
    out: list[Connector] = []
    # Longest cylinders first, so a whole pin wins over the half-pin primitives it repeats.
    cyls = sorted(cyls, key=lambda c: -c.length if c.gender == "M" else 0)
    for c in cyls:
        axis = c.direction / np.linalg.norm(c.direction)
        ref = _perpendicular(axis, c.frame[:3, 0])
        if c.sections and c.sections[0].shape.upper() == "SPH":
            kind = BALL if c.gender == "M" else SOCKET
            r = c.sections[0].radius
            out.append(Connector("", kind, c.start.copy(), axis, ref, 2 * r, False, body))
            continue
        seat = antistud_seat(c)
        if seat is not None:
            center, inward = seat
            ref = _perpendicular(inward, c.frame[:3, 0])
            out.append(Connector("", ANTISTUD, center, inward, ref, STUD_DEPTH, False, body))
            if female_kind(c) != PIN_HOLE:
                continue
            # A brick's deep stud receptacle was read as a pin hole before antistuds existed,
            # and models name it hole[i]. Keep that hole as well, unchanged, so their hole
            # numbers and stations still hold.
        if c.gender == "F":
            kind = female_kind(c)
            if kind is None:
                continue
            center = c.start + axis * c.length / 2
            length = c.length
            secs = c.sections
            if kind == PIN_HOLE and abs(length - STUD) > 0.5 and len(secs) > 1:
                # A blind hole with a countersink at its open end (connhol3 in motor and hub
                # walls): a pin's collar sits in the countersink, so the seat is one half-stud
                # in from the opening.
                outward = None
                if secs[-1].radius > 7 and secs[0].radius <= 6.6:
                    center = c.start + axis * (length - STUD / 2)
                    length = STUD
                    outward = axis
                elif secs[0].radius > 7 and secs[-1].radius <= 6.6:
                    center = c.start + axis * (STUD / 2)
                    length = STUD
                    outward = -axis
                if outward is not None:
                    out.append(
                        Connector(
                            "", kind, center, outward, ref, length, c.slide, body, outward=True
                        )
                    )
                    continue
            out.append(Connector("", kind, center, axis, ref, length, c.slide, body))
        else:
            for kind, t0, t1 in male_segments(c):
                center = c.start + axis * (t0 + t1) / 2
                out.append(Connector("", kind, center, axis, ref, t1 - t0, c.slide, body))
    _aim_balls(out)
    return split_long(merge(out))


def _aim_balls(conns: list[Connector]) -> None:
    """Point a towball's axis out along its stem, from the part's other connectors to the ball.

    A sphere has no axis of its own, but a ball joint first turns about the ball's axis when
    a part is placed through it, so this axis decides the plane a link swings in.
    """
    balls = [c for c in conns if c.kind == BALL]
    rest = [c for c in conns if c.kind not in (BALL, SOCKET)]
    if len(balls) != 1 or not rest:
        return
    ball = balls[0]
    v = ball.center - np.mean([c.center for c in rest], axis=0)
    n = float(np.linalg.norm(v))
    if n > 1.0:
        ball.axis = v / n
        ball.ref = _perpendicular(ball.axis, ball.ref)


def split_long(conns: list[Connector]) -> list[Connector]:
    """A hole longer than about a stud and a half is a row of holes that touch end to end
    (a pin joiner, an axle joiner, a panel edge). Split it into one-stud holes, so each end
    takes its own pin or axle."""
    out: list[Connector] = []
    for c in conns:
        n = round(c.length / STUD)
        if c.kind in FEMALE_KINDS and c.length > 1.5 * STUD and n >= 2:
            for k in range(n):
                center = c.start + c.axis * STUD * (k + 0.5)
                out.append(
                    Connector(
                        "",
                        c.kind,
                        center,
                        c.axis.copy(),
                        c.ref.copy(),
                        STUD,
                        c.slide,
                        c.body,
                        outward=c.outward,
                    )
                )
        else:
            out.append(c)
    return out


def merge(conns: list[Connector], tol: float = 0.6) -> list[Connector]:
    """Merge female connectors of one kind that sit on the same axis and touch or overlap.

    Male connectors stay separate, since a pin's halves are distinct connection points, but
    a male connector that repeats an earlier one in place and length is dropped.
    """
    out: list[Connector] = []
    for c in conns:
        if c.kind not in FEMALE_KINDS:
            dup = any(
                o.kind == c.kind
                and o.body == c.body
                and np.linalg.norm(o.center - c.center) <= tol
                and abs(float(o.axis @ c.axis)) > 0.999
                and abs(o.length - c.length) <= 2.5
                for o in out
            )
            if not dup:
                out.append(c)
            continue
        for o in out:
            if o.kind != c.kind or o.body != c.body or abs(float(o.axis @ c.axis)) < 0.999:
                continue
            d = c.center - o.center
            off = d - o.axis * float(d @ o.axis)
            if np.linalg.norm(off) > tol:
                continue
            a0, a1 = sorted(float((p - o.start) @ o.axis) for p in (c.start, c.end))
            lo, hi = min(0.0, a0), max(o.length, a1)
            if a0 > o.length + tol or a1 < -tol:
                continue  # same axis but apart, as in two separate holes on one line
            start = o.start + o.axis * lo
            o.length = hi - lo
            o.center = start + o.axis * o.length / 2
            o.slide = o.slide or c.slide
            break
        else:
            out.append(c)
    return out


# --- naming ---------------------------------------------------------------------------------


def _path_order(centers: np.ndarray, spacing: float = STUD, tol: float = 1.5) -> list[int] | None:
    """Order points along a chain where neighbors are one stud apart, or None if not a chain."""
    n = len(centers)
    if n < 3:
        return None
    d = np.linalg.norm(centers[:, None] - centers[None], axis=2)
    adj = np.abs(d - spacing) < tol
    deg = adj.sum(1)
    if deg.max() > 2 or (deg == 1).sum() != 2 or (deg == 0).any():
        return None
    return [int(i) for i in np.flatnonzero(deg == 1)]  # the two ends; walked by the caller


def order_points(centers: np.ndarray) -> list[int]:
    """Deterministic order: along a chain if the points form one, else by coordinate spread."""
    n = len(centers)
    if n == 0:
        return []
    spread = centers.max(0) - centers.min(0) if n > 1 else np.zeros(3)
    axes = list(np.argsort(-spread, kind="stable"))
    q = np.round(centers * 2) / 2

    def key(i: int):
        return tuple(q[i, a] for a in axes)

    ends = _path_order(centers)
    if ends is not None:
        d = np.linalg.norm(centers[:, None] - centers[None], axis=2)
        first = min(ends, key=key)
        order = [first]
        seen = {first}
        while len(order) < n:
            cur = order[-1]
            nxt = [j for j in np.argsort(d[cur]) if j not in seen and d[cur, j] > 1e-6]
            if not nxt:
                break
            order.append(int(nxt[0]))
            seen.add(int(nxt[0]))
        if len(order) == n:
            return order
    return sorted(range(n), key=key)


def assign_names(conns: list[Connector]) -> list[Connector]:
    """Name connectors by the fixed rules in PLAN.md.

    Female holes of both kinds share one sequence ``hole[1..n]``, ordered from end A. Male
    connectors are ``a``, ``b``, ``c`` for a pin with no axle, ``pin`` and ``axle`` for an
    axle-pin, ``axle`` for an axle, and ``pin[i]``, ``axle[i]``, ``stud[i]`` otherwise.
    """
    by_body: dict[str, list[Connector]] = {}
    for c in conns:
        by_body.setdefault(c.body, []).append(c)
    for body, items in by_body.items():
        prefix = "" if body == "main" else f"{body}_"
        holes = [c for c in items if c.kind in FEMALE_KINDS]
        if holes:
            order = order_points(np.array([c.center for c in holes]))
            for k, i in enumerate(order, 1):
                holes[i].name = f"{prefix}hole[{k}]"
            axle_holes = [c for c in holes if c.kind == AXLE_HOLE]
            if len(axle_holes) == 1:
                axle_holes[0].aliases.append(f"{prefix}axle_hole")
            if len(holes) == 1:
                holes[0].aliases.append(f"{prefix}hole")
        males = [c for c in items if c.kind in MALE_KINDS]
        pins = [c for c in males if c.kind == PIN]
        axles = [c for c in males if c.kind == AXLE]
        studs = [c for c in males if c.kind == STUD_KIND]
        if males:
            order = order_points(np.array([c.center for c in males]))
            males = [males[i] for i in order]
            pins = [c for c in males if c.kind == PIN]
            axles = [c for c in males if c.kind == AXLE]
        if len(pins) == 1:
            pins[0].name = prefix + "pin"
        elif pins and len(pins) <= 4 and _collinear(pins + axles):
            for c, letter in zip(pins, "abcd", strict=False):
                c.name = prefix + letter
        else:
            for k, c in enumerate(pins, 1):
                c.name = f"{prefix}pin[{k}]"
        if len(axles) == 1:
            axles[0].name = prefix + "axle"
        else:
            for k, c in enumerate(axles, 1):
                c.name = f"{prefix}axle[{k}]"
        for k, c in enumerate(studs, 1):
            c.name = f"{prefix}stud[{k}]"
        _name_antistuds([c for c in items if c.kind == ANTISTUD], studs, prefix)
        for kind in (BALL, SOCKET):
            group = [c for c in items if c.kind == kind and not c.name]
            if len(group) == 1:
                group[0].name = prefix + kind
            else:
                for k, c in enumerate(group, 1):
                    c.name = f"{prefix}{kind}[{k}]"
    return conns


def _name_antistuds(anti: list[Connector], studs: list[Connector], prefix: str) -> None:
    """antistud[i] lies right under stud[i] when the part has a stud over every antistud
    (a brick or plate). Otherwise (tiles, slopes, jumper plates) they count left to right,
    then front to back, in the part's LDraw axes."""
    if not anti:
        return

    def key(c: Connector) -> tuple[int, int]:
        return round(float(c.center[0]) / 10), round(float(c.center[2]) / 10)

    upright = all(abs(float(c.axis[1])) > 0.99 for c in anti + studs)
    stud_at = {key(c): c.name for c in studs}
    keys = [key(c) for c in anti]
    if studs and upright and len(set(keys)) == len(keys) and all(k in stud_at for k in keys):
        for c, k in zip(anti, keys, strict=True):
            c.name = stud_at[k].replace("stud[", "antistud[", 1)
        return
    order = sorted(anti, key=lambda c: (round(float(c.center[2]), 1), round(float(c.center[0]), 1)))
    for k, c in enumerate(order, 1):
        c.name = f"{prefix}antistud[{k}]"


def _collinear(cs: list[Connector]) -> bool:
    a = cs[0].axis
    for c in cs[1:]:
        if abs(float(c.axis @ a)) < 0.999:
            return False
        d = c.center - cs[0].center
        if np.linalg.norm(d - a * float(d @ a)) > 0.6:
            return False
    return True


# LDraw axes: -Y is up and -Z is the front, as seen in an LDraw editor's front view.
FACES = {
    (0, 1): "right",
    (0, -1): "left",
    (1, -1): "top",
    (1, 1): "bottom",
    (2, -1): "front",
    (2, 1): "back",
}


def name_by_face(conns: list[Connector], body: str = "main", mid: np.ndarray | None = None) -> None:
    """Rename a body's holes as ``<face>[i]`` by the face each hole opens onto.

    The face is the direction, in the part's LDraw axes, that the hole's axis points away
    from the body's center. Holes on one face are numbered row by row: by the in-plane axis
    with the larger spread first, from negative to positive.
    """
    holes = [c for c in conns if c.body == body and c.kind in FEMALE_KINDS]
    if not holes:
        return
    if mid is None:
        pts = np.array([c.center for c in holes])
        mid = (pts.min(0) + pts.max(0)) / 2
    groups: dict[str, list[Connector]] = {}
    for c in holes:
        out = c.axis if float((c.center - mid) @ c.axis) >= 0 else -c.axis
        c.axis = out
        c.outward = True
        a = int(np.argmax(np.abs(out)))
        face = FACES[(a, int(np.sign(out[a])))]
        groups.setdefault(face, []).append(c)
    for face, items in groups.items():
        p = np.array([c.center for c in items])
        a = int(np.argmax(np.abs(items[0].axis)))
        plane = [i for i in range(3) if i != a]
        spread = p.max(0) - p.min(0)
        plane.sort(key=lambda i: -spread[i])
        q = np.round(p * 2) / 2
        order = sorted(range(len(items)), key=lambda i: tuple(q[i, j] for j in plane))
        for k, i in enumerate(order, 1):
            items[i].name = f"{face}[{k}]"
