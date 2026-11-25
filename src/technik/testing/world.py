"""The adapter between the test runner and the physics.

The runner asks this module for a world with a set of drawn random values, and everything
that depends on what the physics can do lives here. Today that is the MuJoCo world in
``technik.physics.world``, which supports three of the twelve changes:

- Start position a bit off: the robot is placed with the drawn offset.
- Dusty wheels: ``Realism.tire_mu`` is scaled for every tire.
- Wobbly gears: ``Realism.backlash_mm`` is set for every gear mesh.

The other changes are drawn and recorded but have no effect, and the report lists them as
waiting for physics. A field that is an FLL environment folder gives its mat image and mat
size, and ``checks.score`` scores the run with ``technik.environment.scoring``. The mission
models aren't in the world yet. ``physics.field.FieldWorld`` (SIM-38) adds them, and
``build`` is the one place to switch over to it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SUPPORTED = frozenset({"start_position", "dusty_wheels", "wobbly_gears"})
NORMAL_TIRE_MU = 0.85  # Realism().tire_mu, soft rubber on a dry hard floor
CASTER_MU = 0.1

_cache: dict = {}


def supported() -> frozenset[str]:
    """Keys of the random changes the current physics applies."""
    return SUPPORTED


@dataclass
class Built:
    hub: object
    world: object
    env: object
    applied: list[str] = field(default_factory=list)
    waiting: list[str] = field(default_factory=list)
    hub_part: str | None = None


def _mechanism(model: Path):
    key = ("model", str(model), model.stat().st_mtime_ns)
    if key not in _cache:
        from technik.tdl.assemble import load
        from technik.tdl.check import run_checks

        asm = load(model)
        mech = run_checks(asm, collisions=False)
        if mech is None:
            raise RuntimeError(f"{model.name} has errors, so it can't be simulated.")
        _cache[key] = (asm, mech)
    return _cache[key]


def _mat(path: Path, size_mm: tuple[float, float]):
    key = ("mat", str(path), path.stat().st_mtime_ns, size_mm)
    if key not in _cache:
        from technik.physics.world import Mat

        _cache[key] = Mat.load(path, size_mm)
    return _cache[key]


def _environment_mat(spec) -> Path | None:
    """The mat image of an FLL environment field, with the test's mat size set to the
    environment's printed mat size so start positions use the environment's coordinates.

    The robot drives on the mat alone: mission models aren't in the MuJoCo world until the
    physics FieldWorld (SIM-38) is used here, so the score is the field as set up.
    """
    from technik.environment.load import load
    from technik.environment.scoring import environment_folder

    folder = environment_folder(spec.field)
    if folder is None:
        raise RuntimeError(f"The field {spec.field} isn't a mat image or an environment folder.")
    mat = load(folder).env.mat
    spec.mat_size_mm = (float(mat.size_mm[0]), float(mat.size_mm[1]))
    return folder / mat.image if mat.image else None


def build(spec, drawn: dict) -> Built:
    """A hub and world for one run of a test, with the drawn values the physics supports."""
    from technik.physics.world import Environment, MujocoWorld, Realism
    from technik.spike.hub import VirtualHub

    mat_path = spec.field
    if spec.field is not None and not spec.field_is_mat:
        mat_path = _environment_mat(spec)
    asm, mech = _mechanism(spec.model)
    env = Environment(_mat(mat_path, spec.mat_size_mm) if mat_path else None)
    grip = drawn.get("dusty_wheels", {}).get("grip", 1.0)
    backlash = drawn.get("wobbly_gears", {}).get("backlash_mm", 0.0)
    realism = Realism(backlash_mm=backlash, tire_mu=NORMAL_TIRE_MU * grip, caster_mu=CASTER_MU)
    world = MujocoWorld(mech, free=True, environment=env, realism=realism)
    hub = VirtualHub(asm, world, env)
    applied = [k for k in drawn if k in SUPPORTED]
    waiting = [k for k in drawn if k not in SUPPORTED]
    hubs = [i.id for i in asm.placed() if i.part.kind == "hub"]
    return Built(hub, world, env, applied, waiting, hubs[0] if hubs else None)


# --- placing the robot and reading where it is -------------------------------------------


def drive_motors(asm, mech) -> list[str]:
    """Part ids of the motors that turn a wheel, in port order. In SPIKE builds the first
    one is the robot's left motor, the first port of its movement pair."""
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    wheel_groups = {
        mech.group_of[(i.id, "main")]
        for i in asm.placed()
        if i.part.kind == "wheel" and (i.id, "main") in mech.group_of
    }
    out = []
    for port in sorted(ports):
        iid = str(ports[port])
        inst = asm.instances.get(iid)
        if inst is None or inst.part.kind != "motor":
            continue
        if mech.group_of.get((iid, "output")) in wheel_groups:
            out.append(iid)
    return out


def forward(world) -> np.ndarray:
    """Floor direction (x, y), in the model's own frame, the robot drives when its movement
    pair moves forward.

    The robot is driven for 0.4 s in a separate world with the SPIKE movement-pair signs
    (left motor at -300 deg/s, right motor at +300 deg/s) and the direction it moved is
    kept per model. A robot without two drive motors falls back to the first wheel's axis
    crossed with up, the rule in ``physics.linefollow._forward``, which can point backward.
    """
    key = ("forward", id(world.mech))
    if key not in _cache:
        _cache[key] = _probe_forward(world)
    return _cache[key]


def _probe_forward(world) -> np.ndarray:
    from technik.physics.world import IDEAL, MujocoWorld

    motors = drive_motors(world.asm, world.mech)
    if len(motors) >= 2:
        probe = MujocoWorld(world.mech, free=True, environment=None, realism=IDEAL)
        x0 = np.array(probe.data.qpos[0:2], float)
        left, right = motors[0], motors[1]
        t, v = 0.0, 300.0
        for _ in range(40):
            t += 0.01
            probe.step(0.01, {left: (-v * t, -v), right: (v * t, v)})
        moved = np.array(probe.data.qpos[0:2], float) - x0
        n = np.linalg.norm(moved)
        if n > 0.005:
            return moved / n
    return _axis_forward(world)


def _axis_forward(world) -> np.ndarray:
    from technik.physics.world import TO_MJ

    for inst in world.asm.instances.values():
        if inst.part.kind == "wheel" and inst.matrix is not None:
            bb = world.asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
            a = np.zeros(3)
            a[int(np.argmin(bb[1] - bb[0]))] = 1.0
            ax = TO_MJ @ (inst.matrix[:3, :3] @ a)
            f = np.cross(ax, [0, 0, 1.0])[:2]
            n = np.linalg.norm(f)
            if n > 1e-9:
                return f / n
    return np.array([0.0, 1.0])


def ref_point(world, part: str | None) -> np.ndarray:
    """The point that the start position places, in MuJoCo meters (x, y).

    For a sensor that looks down, its spot on the floor. For any other part, the center of
    its bounding box seen from above.
    """
    from technik.physics.world import _mj

    if part is None:
        return np.array(world.data.qpos[0:2], float)
    inst = world.asm.instances[part]
    if inst.part.kind == "sensor":
        pos, fwd = world.sensor_ray(part)
        if fwd[2] < -0.5:
            return (pos + fwd * (pos[2] / -fwd[2]))[:2]
    m = world.body_pose(part)
    bb = world.asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox
    c = m[:3, :3] @ ((bb[0] + bb[1]) / 2) + m[:3, 3]
    return _mj(c)[:2]


def mat_to_world(spec, x_mm: float, y_mm: float) -> tuple[float, float]:
    """Mat millimeters from the bottom-left corner to world meters (mat centered on 0)."""
    w, h = spec.mat_size_mm
    return (x_mm - w / 2) / 1000.0, (y_mm - h / 2) / 1000.0


def world_to_mat(spec, x: float, y: float) -> tuple[float, float]:
    w, h = spec.mat_size_mm
    return x * 1000.0 + w / 2, y * 1000.0 + h / 2


def place(built: Built, spec, x_mm: float, y_mm: float, heading_deg: float) -> None:
    """Turn the robot so it faces heading_deg on the mat and put its reference point at
    (x_mm, y_mm)."""
    import mujoco

    world = built.world
    d, m = world.data, world.model
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(m, d)
    f = forward(world)
    yaw = math.radians(heading_deg) - math.atan2(f[1], f[0])
    d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    mujoco.mj_forward(m, d)
    p = ref_point(world, spec.start.point or built.hub_part)
    tx, ty = mat_to_world(spec, x_mm, y_mm)
    d.qpos[0] += tx - p[0]
    d.qpos[1] += ty - p[1]
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)


def pose(built: Built, spec) -> dict:
    """Where the robot is now: its reference point in mat mm and its heading."""
    world = built.world
    p = ref_point(world, spec.start.point or built.hub_part)
    x, y = world_to_mat(spec, float(p[0]), float(p[1]))
    g = world.mech.ground
    b = world.model.body(f"b{g}").id
    r = world.data.xmat[b].reshape(3, 3) @ world._x0[g][:3, :3].T
    f = forward(world)  # in the model's own frame
    d = r @ np.array([f[0], f[1], 0.0])
    h = math.degrees(math.atan2(d[1], d[0]))
    return {"x_mm": round(x, 2), "y_mm": round(y, 2), "heading_deg": round(h, 2)}


def tilt_deg(built: Built) -> float:
    """How far the hub (or the robot's base) leans from upright, in degrees."""
    world = built.world
    g = (
        world.mech.group_of.get((built.hub_part, "main"), world.mech.ground)
        if built.hub_part
        else world.mech.ground
    )
    b = world.model.body(f"b{g}").id
    r = world.data.xmat[b].reshape(3, 3) @ world._x0[g][:3, :3].T
    return math.degrees(math.acos(max(-1.0, min(1.0, float(r[2, 2])))))
