"""Line-following run: a driving base with a downward color sensor on the oval mat.

``run`` places the robot with its color sensor on the inner edge of the oval's left side,
facing along it, runs a program on the virtual hub with MuJoCo dynamics, and records where
the sensor's floor point goes. ``line_distance`` measures how far a point is from the middle
of the line, so a test can check that the robot stayed on it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# The oval drawn by world.line_mat on a 1200 x 900 mm mat centered on the origin: a rounded
# rectangle 150 mm in from every edge, corner radius 250 mm, line 20 mm wide drawn inward.
MAT_MM = (1200.0, 900.0)
LINE_MM = 20.0


def line_distance(x: float, y: float) -> float:
    """Distance (m) from a floor point to the middle of the oval line."""
    w, h = MAT_MM[0] / 2 - 150 - LINE_MM / 2, MAT_MM[1] / 2 - 150 - LINE_MM / 2
    r = 250.0 - LINE_MM / 2
    px, py = abs(x * 1000), abs(y * 1000)
    qx, qy = px - (w - r), py - (h - r)
    d = math.hypot(qx, qy) - r if qx > 0 and qy > 0 else max(px - w, py - h)
    return abs(d) / 1000.0


@dataclass
class Run:
    times: np.ndarray
    track: np.ndarray  # (N, 2) sensor floor points, m
    hub: object

    def worst(self, after: float = 1.0) -> float:
        k = self.times >= after
        return max(line_distance(x, y) for x, y in self.track[k])

    def distance_travelled(self) -> float:
        return float(np.linalg.norm(np.diff(self.track, axis=0), axis=1).sum())


def run(
    model: str | Path,
    program: str,
    seconds: float = 12.0,
    mat: str | Path | None = None,
    realism=None,
) -> Run:
    from robotbench.physics.world import Environment, Mat, MujocoWorld, floor_track, line_mat, place
    from robotbench.spike.hub import VirtualHub
    from robotbench.spike.runner import run_program
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    if mat is None:
        import tempfile

        mat = line_mat(Path(tempfile.mkdtemp()) / "oval.png", MAT_MM, LINE_MM)
    asm = load(model)
    mech = run_checks(asm, collisions=False)
    env = Environment(Mat.load(mat, MAT_MM))
    world = MujocoWorld(mech, free=True, environment=env, realism=realism)
    hub = VirtualHub(asm, world, env)
    sensor = next(s.part_id for s in hub.sensors.values() if s.kind == "color")
    # Find which way the robot drives forward, then face that way down the left side.
    probe = _forward(world)
    heading = math.degrees(math.atan2(-1.0, 0.0) - math.atan2(probe[1], probe[0]))
    inner = -(MAT_MM[0] / 2 - 150 - LINE_MM) / 1000
    place(world, inner, 0.15, heading, sensor)
    world._x0 = world._poses_mj() if False else world._x0  # keep poses relative to placement
    times, track = [], []
    original = hub.tick

    def tick():
        original()
        times.append(hub.time)
        track.append(floor_track(world, sensor))

    hub.tick = tick
    run_program(program, hub, seconds=seconds, settle=0.0)
    return Run(np.array(times), np.array(track), hub)


def _forward(world) -> np.ndarray:
    """Floor direction (x, y) the robot moves when both wheels turn forward, from geometry:
    the drive wheels' axis crossed with up."""
    axes = []
    for inst in world.asm.instances.values():
        if inst.part.kind == "wheel" and inst.matrix is not None:
            bb = world.asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
            a = np.zeros(3)
            a[int(np.argmin(bb[1] - bb[0]))] = 1.0
            from robotbench.physics.world import TO_MJ

            axes.append(TO_MJ @ (inst.matrix[:3, :3] @ a))
    if not axes:
        return np.array([0.0, 1.0])
    ax = axes[0]
    fwd = np.cross(ax, [0, 0, 1.0])[:2]
    return fwd / (np.linalg.norm(fwd) or 1.0)
