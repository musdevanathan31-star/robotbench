"""The Try tab: turn a motor through the kinematic simulation and send the moved parts.

A ``TryRun`` belongs to one placement. It keeps the mechanism's body poses between button
presses, so "+90" twice turns the motor 180 degrees, and "Reset" puts every body back where
placement put it.
"""

from __future__ import annotations

import numpy as np

from robotbench.export.gltf import gltf_matrix

FPS = 30
DEFAULT_SPEED = 180.0  # deg/s
MAX_RUN = 60.0  # seconds a "Run" lasts without "Stop"


class TryRun:
    def __init__(self, asm):
        from robotbench.solve.kinematics import KinematicWorld
        from robotbench.solve.mechanism import analyze
        from robotbench.tdl.check import _motors

        self.asm = asm
        self.mech = getattr(asm, "_studio_mech", None) or analyze(asm)
        self.motor_ids = [m for m in _motors(asm) if m in self._drives()]
        self.world = KinematicWorld(self.mech, self.motor_ids)
        self.angle = {m: 0.0 for m in self.motor_ids}
        self._sent: dict[str, list[float]] = {}

    def _drives(self):
        from robotbench.solve.kinematics import _drive_joints

        return _drive_joints(self.mech)

    def can_turn(self, motor: str) -> bool:
        from robotbench.tdl.check import _motor_can_turn

        return _motor_can_turn(self.mech, motor)

    def reset(self) -> dict[str, list[float]]:
        self.world.poses = np.repeat(np.eye(4)[None], self.world.n, axis=0)
        self.angle = {m: 0.0 for m in self.motor_ids}
        return self.changed()

    def step(self, motor: str, speed: float, dt: float) -> dict[str, list[float]]:
        self.world.step(dt, {motor: speed})
        self.angle[motor] = self.angle.get(motor, 0.0) + speed * dt
        return self.changed()

    def matrices(self) -> dict[str, list[float]]:
        out = {}
        for inst in self.asm.placed():
            if inst.hidden:
                continue
            for body in inst.part.bodies:
                iid = inst.id if body.name == "main" else f"{inst.id}.{body.name}"
                if (inst.id, body.name) in self.mech.group_of:
                    m = self.world.body_pose(inst.id, body.name)
                else:
                    m = inst.matrix @ body.matrix
                out[iid] = [round(float(v), 6) for v in gltf_matrix(m).T.ravel()]
        return out

    def changed(self) -> dict[str, list[float]]:
        now = self.matrices()
        moved = {k: v for k, v in now.items() if self._sent.get(k) != v}
        self._sent = now
        return moved

    def frames(self, motor: str, degrees: float | None, speed: float):
        """Steps of 1/30 s: yields the moved matrices of each frame. ``degrees`` None runs
        until MAX_RUN."""
        speed = abs(float(speed) or DEFAULT_SPEED)
        if degrees is not None and degrees < 0:
            speed = -speed
        total = abs(degrees) / abs(speed) if degrees is not None else MAX_RUN
        n = max(1, int(round(total * FPS)))
        dt = total / n
        if not self._sent:
            self._sent = self.matrices()
        for _ in range(n):
            yield self.step(motor, speed, dt)
