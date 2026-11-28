"""Word-block programs from a route drawn on the mat ("Draw a route" in the Program tab).

The student places the robot, picks a point on the robot to steer by (the reference point),
and clicks points on the mat. Each drawn point is where the reference point has to be when
the robot gets there. ``solve`` works out the legs of the wheel center that put it there, and
``to_text`` writes them as word blocks in the style of the BIOGLOW handout programs
(``examples/fll/bioglow/handouts/programs/m06.blocks``)::

    set movement motors to A+E
    set 1 motor rotation to 27.6 cm moved
    set movement speed to 10 %
    set yaw angle to 0
    start moving -100
    wait until <(abs of (yaw angle)) > 67>
    stop moving
    wait 0.3 seconds
    set movement speed to 40 %
    move forward for 49.5 cm

Frames and signs: positions are mat millimeters (x east, y north) and headings are degrees
counterclockwise from east, the way ``studio.preview`` reports them. The pose is the point
between the drive wheels (the wheel center) and the way the robot faces. The reference point
is ``(ahead, left)`` mm from the wheel center in the robot's own frame.

Each leg turns in place, then drives straight. The turn leaves the wheel center where it is
and swings the reference point on an arc, so the turn is chosen so that the straight drive
afterwards carries the reference point onto the target. With the target at distance r from
the wheel center and the reference point ``left`` mm to the side, the drive direction has to
be off the target direction by ``asin(left / r)``, and the drive is ``sqrt(r^2 - left^2) -
ahead`` mm (forward) or ``-sqrt(r^2 - left^2) - ahead`` mm (backward). A target closer to the
wheel center than ``|left|`` can't be reached by turning and driving straight.

When the student turns the ghost robot at a point, the leg ends with one more turn in place
to that facing. That turn moves the reference point too, so the leg is solved for the wheel
center position that puts the reference point on the target after the turn:
``target - ahead * forward(facing) - left * leftward(facing)``.

Rounding follows the SPIKE app and the interpreter: drives are written to 0.5 cm, the wheel
circumference to 0.1 cm, and the hub rounds each drive down to whole motor degrees. Gyro
turns are written to whole degrees. ``solve`` tracks where the robot really ends after that
rounding, so each next leg corrects the last one's error instead of adding to it.

Gyro turn signs and overshoot were measured on the flat drive preview (``studio.preview``)
with the BIOGLOW robot at 10 % speed: ``start moving 100`` turns clockwise (right) and ``start
moving -100`` counterclockwise (left), and the robot turns about 1.5 degrees past the yaw
the ``wait until`` block names, because the braking motors take a few ticks to stop. With
physics on the same robot turns 1.2 to 1.8 degrees past it. ``TURN_TABLE`` holds the
preview's measurements, and ``solve`` picks the written angle whose measured turn is closest
to the one it needs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

DRIVE_SPEED = 40  # percent, the handout programs' driving speed
TURN_SPEED = 10  # percent, the handout programs' gyro turn speed
TURN_WAIT_S = 0.3
MIN_TURN_DEG = 1.5  # turns smaller than this are left out
MIN_DRIVE_MM = 5.0  # drives shorter than this are left out
# Written yaw in "wait until <(abs of (yaw angle)) > A>" -> how far the robot really turns,
# degrees, measured on the flat drive preview at 10 % speed (see the module notes).
TURN_TABLE = (
    (0, 0.1),
    (1, 1.7),
    (2, 2.9),
    (5, 6.4),
    (10, 11.5),
    (20, 21.8),
    (45, 46.7),
    (90, 91.6),
    (120, 121.7),
    (179, 180.6),
)


@dataclass
class Arm:
    """An arm move at a point: ``degrees`` clockwise (below 0 is counterclockwise)."""

    port: str
    degrees: float
    speed: int = 30


@dataclass
class RoutePoint:
    """A drawn point: where the reference point goes, mat mm. ``back`` drives the leg that
    ends here backward. ``facing`` (degrees) turns the robot in place at the point."""

    x: float
    y: float
    back: bool = False
    facing: float | None = None
    arm: Arm | None = None


@dataclass
class Pose:
    """The wheel center (mat mm) and the way the robot faces (degrees)."""

    x: float
    y: float
    heading: float


@dataclass
class Drive:
    """The robot's drive setup: the movement motor ports (left first), the true wheel
    circumference in mm, and the reference point ``(ahead, left)`` mm from the wheel center."""

    left_port: str = "A"
    right_port: str = "E"
    circumference_mm: float = math.pi * 88.0
    offset: tuple[float, float] = (0.0, 0.0)

    @property
    def written_cm(self) -> float:
        """The circumference as the "set 1 motor rotation to X cm moved" block writes it."""
        return round(self.circumference_mm / 10.0, 1)


@dataclass
class Step:
    """One block group: ``kind`` "turn" (``deg`` written, ``left`` true for counterclockwise),
    "move" (``cm`` written, ``back``) or "arm"."""

    kind: str
    deg: int = 0
    left: bool = False
    cm: float = 0.0
    back: bool = False
    arm: Arm | None = None


@dataclass
class Leg:
    """What the robot does for one drawn point, and where it ends."""

    steps: list[Step] = field(default_factory=list)
    end: Pose | None = None  # the wheel center where the robot really ends (after rounding)
    turned_at: Pose | None = None  # the pose after the first turn, before the drive
    ref_end: tuple[float, float] = (0.0, 0.0)  # where the reference point ends
    miss_mm: float = 0.0  # the rounding miss: ref_end to the drawn point
    note: str = ""  # a message for the student about this point


@dataclass
class Plan:
    start: Pose
    drive: Drive
    legs: list[Leg]

    def center_path(self) -> list[tuple[float, float]]:
        """The wheel center's corners: the start and the end of each drive."""
        pts = [(self.start.x, self.start.y)]
        for leg in self.legs:
            pts.append((leg.end.x, leg.end.y))
        return pts


def wrap(a: float) -> float:
    """An angle in degrees, from -180 to 180."""
    return (a + 180.0) % 360.0 - 180.0


def ref_point(pose: Pose, offset: tuple[float, float]) -> tuple[float, float]:
    """Where the reference point is on the mat with the robot at ``pose``."""
    ahead, left = offset
    a = math.radians(pose.heading)
    c, s = math.cos(a), math.sin(a)
    return pose.x + ahead * c - left * s, pose.y + ahead * s + left * c


def turn_written(want: float) -> tuple[int, float]:
    """The yaw to write for a gyro turn of ``want`` degrees (positive), and the turn the
    robot really makes with it, from ``TURN_TABLE``."""
    best = None
    for a in range(0, 181):
        got = _turn_actual(a)
        if best is None or abs(got - want) < abs(best[1] - want):
            best = (a, got)
    return best


def _turn_actual(a: float) -> float:
    t = TURN_TABLE
    for (a0, g0), (a1, g1) in zip(t, t[1:], strict=False):
        if a <= a1:
            return g0 + (g1 - g0) * (a - a0) / (a1 - a0)
    (a0, g0), (a1, g1) = t[-2], t[-1]
    return g1 + (g1 - g0) * (a - a1) / (a1 - a0)


def _turn(pose: Pose, to_heading: float, steps: list[Step]) -> Pose:
    """Turn in place toward ``to_heading``; the pose the robot really ends at."""
    want = wrap(to_heading - pose.heading)
    if abs(want) < MIN_TURN_DEG:
        return pose
    deg, got = turn_written(abs(want))
    left = want > 0
    steps.append(Step("turn", deg=deg, left=left))
    return Pose(pose.x, pose.y, pose.heading + (got if left else -got))


def _drive(pose: Pose, mm: float, drive: Drive, steps: list[Step]) -> Pose:
    """Drive ``mm`` straight (below 0 is backward); the pose the robot really ends at."""
    cm = round(abs(mm) / 5.0) * 0.5
    if cm * 10.0 < MIN_DRIVE_MM:
        return pose
    back = mm < 0
    steps.append(Step("move", cm=cm, back=back))
    # The hub turns the motors whole degrees, rounded down.
    deg = int(cm / drive.written_cm * 360.0)
    real = deg * drive.circumference_mm / 360.0 * (-1 if back else 1)
    a = math.radians(pose.heading)
    return Pose(pose.x + real * math.cos(a), pose.y + real * math.sin(a), pose.heading)


def _aim(pose: Pose, tx: float, ty: float, offset: tuple[float, float], back: bool):
    """The heading and the drive (mm, below 0 backward) that carry the reference point at
    ``offset`` from ``pose``'s wheel center onto (tx, ty) by a turn in place and a straight
    drive. None if the target is too close to the robot's side to reach."""
    ahead, left = offset
    dx, dy = tx - pose.x, ty - pose.y
    r = math.hypot(dx, dy)
    if r < abs(left) - 1e-6:
        return None
    along = math.sqrt(max(r * r - left * left, 0.0))
    if back:
        along = -along
    heading = math.degrees(math.atan2(dy, dx) - math.atan2(left, along))
    return heading, along - ahead


def solve(start: Pose, points: list[RoutePoint], drive: Drive) -> Plan:
    """The legs that put the reference point on each drawn point in turn."""
    legs = []
    pose = start
    offset = drive.offset
    for i, p in enumerate(points, 1):
        leg = Leg()
        steps = leg.steps
        if p.facing is not None:
            # Aim the wheel center where the final turn leaves the reference point on target.
            wc = ref_point(Pose(0.0, 0.0, p.facing), offset)
            tx, ty, aim_off = p.x - wc[0], p.y - wc[1], (0.0, 0.0)
        else:
            tx, ty, aim_off = p.x, p.y, offset
        aim = _aim(pose, tx, ty, aim_off, p.back)
        if aim is None:
            leg.note = (
                f"Point {i} is too close to the side of the robot to reach by turning and "
                "driving straight. Move it farther from the robot."
            )
        elif math.hypot(tx - pose.x, ty - pose.y) >= MIN_DRIVE_MM:
            heading, _ = aim
            pose = _turn(pose, heading, steps)
            leg.turned_at = pose
            # Drive the distance that brings the reference point closest to the target from
            # the heading the robot really turned to.
            a = math.radians(pose.heading)
            along = (tx - pose.x) * math.cos(a) + (ty - pose.y) * math.sin(a)
            mm = along - aim_off[0]
            if (mm < 0) != p.back and abs(mm) >= MIN_DRIVE_MM:
                way = "back up" if mm < 0 else "drive forward"
                leg.note = (
                    f"Point {i} is too close to reach that way, so the robot will {way} "
                    f"{abs(round(mm / 5.0) * 0.5):g} cm there."
                )
            pose = _drive(pose, mm, drive, steps)
        if leg.turned_at is None:
            leg.turned_at = pose
        if p.facing is not None:
            pose = _turn(pose, p.facing, steps)
        if p.arm is not None:
            steps.append(Step("arm", arm=p.arm))
        leg.end = pose
        leg.ref_end = ref_point(pose, offset)
        leg.miss_mm = math.hypot(leg.ref_end[0] - p.x, leg.ref_end[1] - p.y)
        legs.append(leg)
    return Plan(start, drive, legs)


def _num(v: float) -> str:
    return f"{v:g}"


def to_text(plan: Plan) -> str:
    """The word-block text of a plan, for ``text.parse``."""
    d = plan.drive
    out = [
        "when program starts",
        f"  set movement motors to {d.left_port}+{d.right_port}",
        f"  set 1 motor rotation to {_num(d.written_cm)} cm moved",
    ]
    speed = None
    arm_speed: dict[str, int] = {}
    for leg in plan.legs:
        for s in leg.steps:
            if s.kind == "move":
                if speed != DRIVE_SPEED:
                    out.append(f"  set movement speed to {DRIVE_SPEED} %")
                    speed = DRIVE_SPEED
                out.append(f"  move {'back' if s.back else 'forward'} for {_num(s.cm)} cm")
            elif s.kind == "turn":
                if speed != TURN_SPEED:
                    out.append(f"  set movement speed to {TURN_SPEED} %")
                    speed = TURN_SPEED
                out += [
                    "  set yaw angle to 0",
                    f"  start moving {-100 if s.left else 100}",
                    f"  wait until <(abs of (yaw angle)) > {s.deg}>",
                    "  stop moving",
                    f"  wait {_num(TURN_WAIT_S)} seconds",
                ]
            elif s.kind == "arm" and s.arm is not None:
                a = s.arm
                sp = int(max(1, min(100, round(a.speed))))
                if arm_speed.get(a.port) != sp:
                    out.append(f"  {a.port} set speed to {sp} %")
                    arm_speed[a.port] = sp
                deg = int(round(abs(a.degrees)))
                way = "counterclockwise" if a.degrees < 0 else "clockwise"
                if deg:
                    out.append(f"  {a.port} run {way} for {deg} degrees")
    return "\n".join(out) + "\n"


def route_text(start: Pose, points: list[RoutePoint], drive: Drive) -> str:
    return to_text(solve(start, points, drive))
