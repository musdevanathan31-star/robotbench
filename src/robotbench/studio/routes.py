""" "Draw a route" on the server: the robot's drive setup for ``spike.blocks.route``, the plan
the Program tab draws while the student edits the route, and the check of a made program
against the flat drive preview.

The page sends the start (the robot's ``live.Start``), the reference point choice and the
drawn points. ``plan_message`` answers with the wheel center's route, a ghost outline of the
robot at each point, the reference point's offset and a note per point. ``check`` runs the
made program on the flat drive preview once per point, cut after that point's blocks, so the
miss at each point is where the reference point really is when the program gets there.
"""

from __future__ import annotations

import math

import numpy as np

from robotbench.spike.blocks import route as rt
from robotbench.studio import live, preview


def drive_ports(robot: live.Robot, geo: preview.DriveGeometry) -> tuple[str, str]:
    """The movement motor ports, left first, as ``preview.DriveGeometry`` orders them."""
    ports = (
        ((robot.asm.document.electronics or {}).get("ports") or {}) if robot.asm.document else {}
    )
    by_part = {str(iid): p for p, iid in ports.items()}
    return by_part.get(geo.left, "A"), by_part.get(geo.right, "E")


def _axes(geo: preview.DriveGeometry):
    a = math.radians(geo.forward)
    fwd = np.array([math.cos(a), math.sin(a)])
    return fwd, np.array([-fwd[1], fwd[0]])


def offset_of(geo: preview.DriveGeometry, choice: str, spot=None) -> tuple[float, float]:
    """The reference point ``(ahead, left)`` mm from the wheel center: "middle", "front"
    (the front of the robot's outline, on its center line) or "spot" (``spot`` given as
    ``[ahead, left]`` by the page)."""
    if choice == "front":
        fwd, _ = _axes(geo)
        ahead = float(np.max((geo.hull - np.array(geo.point)) @ fwd))
        return round(ahead, 1), 0.0
    if choice == "spot" and spot is not None and len(spot) == 2:
        return round(float(spot[0]), 1), round(float(spot[1]), 1)
    return 0.0, 0.0


def start_pose(geo: preview.DriveGeometry, start: live.Start) -> rt.Pose:
    """The wheel center and facing on the mat with the robot at ``start``."""
    w = preview.DriveWorld(geo, start)
    x, y = w.mid()
    return rt.Pose(x, y, w.heading())


def outline_at(geo: preview.DriveGeometry, pose: rt.Pose) -> list[list[float]]:
    """The robot's outline from above with its wheel center at ``pose``, mat mm."""
    a = math.radians(pose.heading - geo.forward)
    c, s = math.cos(a), math.sin(a)
    pts = (geo.hull - np.array(geo.point)) @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]
    return [[round(float(x), 1), round(float(y), 1)] for x, y in pts]


def points_from(msg_points) -> list[rt.RoutePoint]:
    """Drawn points from the page: ``{x, y, back, facing, arm: {port, degrees, speed}}``."""
    out = []
    for p in msg_points or []:
        arm = p.get("arm")
        a = None
        if arm and arm.get("port") and float(arm.get("degrees") or 0):
            a = rt.Arm(str(arm["port"]), float(arm["degrees"]), int(arm.get("speed") or 30))
        facing = p.get("facing")
        out.append(
            rt.RoutePoint(
                float(p["x"]),
                float(p["y"]),
                bool(p.get("back")),
                None if facing is None else float(facing),
                a,
            )
        )
    return out


def plan_for(robot, geo, start: live.Start, msg: dict) -> rt.Plan:
    drive = rt.Drive(
        *drive_ports(robot, geo),
        circumference_mm=2.0 * math.pi * geo.radius_mm,
        offset=offset_of(geo, str(msg.get("steer") or "middle"), msg.get("spot")),
    )
    return rt.solve(start_pose(geo, start), points_from(msg.get("points")), drive)


def plan_message(geo, plan: rt.Plan) -> dict:
    """What the page draws for a plan: the wheel center's route, the ghost robots, where the
    reference point ends at each point and the notes."""
    legs = []
    for leg in plan.legs:
        legs.append(
            {
                "center": [round(leg.end.x, 1), round(leg.end.y, 1)],
                "heading": round(leg.end.heading % 360.0, 1),
                "turned": [round(leg.turned_at.x, 1), round(leg.turned_at.y, 1)],
                "ghost": outline_at(geo, leg.end),
                "ref": [round(leg.ref_end[0], 1), round(leg.ref_end[1], 1)],
                "note": leg.note,
            }
        )
    s = plan.start
    return {
        "offset": list(plan.drive.offset),
        "ports": [plan.drive.left_port, plan.drive.right_port],
        "start": {"x": round(s.x, 1), "y": round(s.y, 1), "heading": round(s.heading % 360.0, 1)},
        "start_ref": [round(v, 1) for v in rt.ref_point(s, plan.drive.offset)],
        "legs": legs,
    }


def ref_path(points, headings, offset) -> list[list[float]]:
    """The reference point along a preview path of wheel centers and facings."""
    return [
        [round(v, 1) for v in rt.ref_point(rt.Pose(x, y, h), offset)]
        for (x, y), h in zip(points, headings, strict=True)
    ]


def check(
    robot, geo, start: live.Start, plan: rt.Plan, points: list[rt.RoutePoint], mat=None
) -> dict:
    """Run the made program on the flat drive preview. Returns the reference point's path
    (``ref_path``), and for each drawn point where the reference point is once the program
    has done that point's blocks (``ends``) and how far that is from the drawn point in mm
    (``misses``). A point the preview couldn't check has None."""
    from robotbench.spike.blocks import text
    from robotbench.spike.editor import to_blockly

    def run(legs):
        part = rt.Plan(plan.start, plan.drive, legs)
        ws = to_blockly(text.parse(rt.to_text(part)))
        return preview.path(robot, geo, live.Program("route.llsp3", "blocks", "", ws), start, mat)

    full = run(plan.legs)
    ends, misses = [], []
    for i, p in enumerate(points[: len(plan.legs)]):
        out = full if i == len(plan.legs) - 1 else run(plan.legs[: i + 1])
        if out.get("busy") or not out.get("points"):
            ends.append(None)
            misses.append(None)
            continue
        x, y = out["points"][-1]
        rx, ry = rt.ref_point(rt.Pose(x, y, out["end_heading"]), plan.drive.offset)
        ends.append([round(rx, 1), round(ry, 1)])
        misses.append(round(math.hypot(rx - p.x, ry - p.y), 1))
    path = []
    if full.get("points") and full.get("headings"):
        path = ref_path(full["points"], full["headings"], plan.drive.offset)
    return {
        "ref_path": path,
        "center_path": full.get("points") or [],
        "ends": ends,
        "misses": misses,
    }
