"""The adapter between the test runner and the physics.

The runner asks this module for a world with a set of drawn random values, and everything
that depends on what the physics can do lives here.

A field that is a mat image gets the MuJoCo world in ``robotbench.physics.world``, which
supports three of the twelve changes:

- Start position a bit off: the robot is placed with the drawn offset.
- Dusty wheels: ``Realism.tire_mu`` is scaled for every tire.
- Wobbly gears: ``Realism.backlash_mm`` is set for every gear mesh.

A field that is an FLL environment folder gets ``robotbench.physics.field.FieldWorld``, with
the table walls, the mat and the mission models, and ``checks.score`` scores the run from
its field state. It supports those three and five more, which ``field_values`` turns into
FieldWorld's drawn values:

- Mission models moved a bit: each model's offset from its place on the mat.
- One wheel slips more: the tires on the drawn side lose the drawn fraction of their grip.
- Table not level: the gravity tilt and its direction.
- Low battery: the scale on every motor's stall torque and top speed.
- Worn tires: the scale on every wheel's radius.

The other changes are drawn and recorded but have no effect, and the report lists them as
waiting for physics.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SUPPORTED = frozenset({"start_position", "dusty_wheels", "wobbly_gears", "room_light"})
FIELD_SUPPORTED = SUPPORTED | {
    "mission_models",
    "one_wheel_slips",
    "table_not_level",
    "low_battery",
    "worn_tires",
}
NORMAL_TIRE_MU = 0.85  # Realism().tire_mu, soft rubber on a dry hard floor
CASTER_MU = 0.1

_cache: dict = {}


def supported(spec=None) -> frozenset[str]:
    """Keys of the random changes the physics applies to a test's field. Without a test,
    the changes that the mat-image world applies."""
    if spec is not None and is_environment(spec):
        return FIELD_SUPPORTED
    return SUPPORTED


def is_environment(spec) -> bool:
    return spec.field is not None and not spec.field_is_mat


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
        from robotbench.tdl.assemble import load
        from robotbench.tdl.check import run_checks

        asm = load(model)
        mech = run_checks(asm, collisions=False)
        if mech is None:
            raise RuntimeError(f"{model.name} has errors, so it can't be simulated.")
        _cache[key] = (asm, mech)
    return _cache[key]


def model_file(spec) -> Path:
    """The test's model with its attachments mounted, as one model file. The attachments
    hang on the robot by their mount statements, as in the Program tab
    (``studio.live.robot_with_attachments``)."""
    if not spec.attachments:
        return spec.model
    from robotbench.studio.live import robot_with_attachments

    mounts = list(spec.mounts) + [[]] * (len(spec.attachments) - len(spec.mounts))
    key = tuple((str(a), tuple(m)) for a, m in zip(spec.attachments, mounts, strict=True))
    return robot_with_attachments(spec.model, key, spec.model.parent)


def _mat(path: Path, size_mm: tuple[float, float]):
    key = ("mat", str(path), path.stat().st_mtime_ns, size_mm)
    if key not in _cache:
        from robotbench.physics.world import Mat

        _cache[key] = Mat.load(path, size_mm)
    return _cache[key]


def _environment_folder(spec) -> Path:
    """The test's environment folder. The test's mat size becomes the environment's printed
    mat size, so start positions use the environment's mat coordinates."""
    from robotbench.environment.load import load
    from robotbench.environment.scoring import environment_folder

    folder = environment_folder(spec.field)
    if folder is None:
        raise RuntimeError(f"The field {spec.field} isn't a mat image or an environment folder.")
    mat = load(folder).env.mat
    spec.mat_size_mm = (float(mat.size_mm[0]), float(mat.size_mm[1]))
    return folder


def _environment_key(folder: Path) -> tuple:
    files = [folder / "environment.yaml", *sorted((folder / "models").glob("*.tdl.yaml"))]
    return tuple((str(f), f.stat().st_mtime_ns) for f in files if f.exists())


def mission_models(spec) -> list[str]:
    """Names of the mission models in the test's field world, which Mission models moved a
    bit draws an offset for. Empty for a mat image."""
    if not is_environment(spec):
        return []
    from robotbench.environment.scoring import environment_folder

    folder = environment_folder(spec.field)
    if folder is None:
        return []
    key = ("models", _environment_key(folder))
    if key not in _cache:
        from robotbench.physics.field_env import load_field_environment

        _cache[key] = [p.name for p in load_field_environment(folder).models]
    return list(_cache[key])


def build(spec, drawn: dict, seed: int = 0) -> Built:
    """A hub and world for one run of a test, with the drawn values the physics supports.

    seed is the run's seed. It also seeds the sensor noise, so each run of a test gets its
    own noise and a replay gets the same noise again."""
    from robotbench.physics.world import Environment, MujocoWorld, Realism
    from robotbench.spike.hub import VirtualHub

    if is_environment(spec):
        return _build_field(spec, drawn, seed)
    asm, mech = _mechanism(model_file(spec))
    env = Environment(_mat(spec.field, spec.mat_size_mm) if spec.field else None)
    grip = drawn.get("dusty_wheels", {}).get("grip", 1.0)
    backlash = drawn.get("wobbly_gears", {}).get("backlash_mm", 0.0)
    light = drawn.get("room_light", {}).get("points", 0.0)
    realism = Realism(
        backlash_mm=backlash,
        tire_mu=NORMAL_TIRE_MU * grip,
        caster_mu=CASTER_MU,
        light_offset=light,
    )
    world = MujocoWorld(mech, free=True, environment=env, realism=realism)
    hub = VirtualHub(asm, world, env, seed=seed)
    applied = [k for k in drawn if k in SUPPORTED]
    waiting = [k for k in drawn if k not in SUPPORTED]
    hubs = [i.id for i in asm.placed() if i.part.kind == "hub"]
    return Built(hub, world, env, applied, waiting, hubs[0] if hubs else None)


def _build_field(spec, drawn: dict, seed: int = 0) -> Built:
    """A FieldWorld on the test's environment, reset with the drawn values.

    Building the world takes seconds for a small field and minutes for a full FLL field,
    so each worker process keeps one world for its robot and environment and resets it for
    every run. A reset puts every body back and applies the new values.
    """
    from robotbench.physics.field import FieldWorld, RandomChanges
    from robotbench.physics.world import Realism
    from robotbench.spike.hub import VirtualHub

    folder = _environment_folder(spec)
    model = model_file(spec)
    asm, mech = _mechanism(model)
    key = ("field", str(model), model.stat().st_mtime_ns, _environment_key(folder))
    if key not in _cache:
        for old in [k for k in _cache if k[0] == "field"]:
            del _cache[old]  # one field world per process
        realism = Realism(backlash_mm=0.0, tire_mu=NORMAL_TIRE_MU, caster_mu=CASTER_MU)
        _cache[key] = FieldWorld(mech, folder, realism=realism)
    world = _cache[key]
    world.reset(seed, RandomChanges(), values=field_values(world, drawn))
    hub = VirtualHub(asm, world, world.env, seed=seed)
    applied = [k for k in drawn if k in FIELD_SUPPORTED]
    waiting = [k for k in drawn if k not in FIELD_SUPPORTED]
    hubs = [i.id for i in asm.placed() if i.part.kind == "hub"]
    return Built(hub, world, world.env, applied, waiting, hubs[0] if hubs else None)


def field_values(world, drawn: dict) -> dict:
    """The test runner's drawn values as FieldWorld's drawn values (``FieldWorld.reset``).

    Start position a bit off isn't here, because ``place`` adds it to the start.
    """
    base = world.base
    tires = sorted(set(world._tires.values()))
    grip = drawn.get("dusty_wheels", {}).get("grip", 1.0)
    mu = {iid: base.tire(iid) * grip for iid in tires}
    slip = drawn.get("one_wheel_slips")
    if slip:
        for iid in side_tires(world, slip["side"]):
            mu[iid] *= 1.0 - slip["less"]
    out: dict = {"tire_mu": mu}
    gears = drawn.get("wobbly_gears")
    out["backlash_mm"] = [gears["backlash_mm"] if gears else 0.0] * len(world.mech.meshes)
    tilt = drawn.get("table_not_level")
    if tilt:
        out["tilt_deg"] = tilt["tilt_deg"]
        out["tilt_toward_deg"] = tilt["direction_deg"]
    battery = drawn.get("low_battery")
    if battery:
        out["motor_torque_scale"] = base.motor_torque_scale * battery["level"]
        out["motor_speed_scale"] = base.motor_speed_scale * battery["level"]
    worn = drawn.get("worn_tires")
    if worn:
        out["wheel_radius_scale"] = base.wheel_radius_scale * (1.0 - worn["smaller"])
    light = drawn.get("room_light")
    if light:
        out["light_offset"] = light["points"]
    moved = drawn.get("mission_models")
    if moved:
        out["model_offsets"] = {
            name: [o["x_mm"], o["y_mm"], o["heading_deg"]] for name, o in moved["models"].items()
        }
    return out


def side_tires(world, side: str) -> list[str]:
    """Tire instance ids on the robot's left or right side, facing its forward direction."""
    from robotbench.physics.world import _mj

    f = forward(world)
    c = world._owners[0].center[:2]
    out = []
    for iid in sorted(set(world._tires.values())):
        p = _mj(world.asm.instances[iid].matrix[:3, 3])[:2] - c
        left = f[0] * p[1] - f[1] * p[0] > 0
        if left == (side == "left"):
            out.append(iid)
    return out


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


def drive_wheels(asm, mech) -> list[str]:
    """Part ids of the wheels the two drive motors turn, left first. Their middle is the
    point a studio start position places (``studio.field.reference``)."""
    out = []
    for mid in drive_motors(asm, mech)[:2]:
        g = mech.group_of.get((mid, "output"))
        for inst in asm.placed():
            if inst.part.kind == "wheel" and mech.group_of.get((inst.id, "main")) == g:
                out.append(inst.id)
                break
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
    from robotbench.physics.world import IDEAL, MujocoWorld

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
    from robotbench.physics.world import TO_MJ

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
    from robotbench.physics.world import _mj

    if part is None:
        return np.array(world.data.qpos[0:2], float)
    if part == "wheels":
        wheels = drive_wheels(world.asm, world.mech)
        if len(wheels) == 2:
            return (ref_point(world, wheels[0]) + ref_point(world, wheels[1])) / 2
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
    """Mat millimeters from the bottom-left corner to world meters (mat centered on 0), for
    the mat-image world. A FieldWorld's world frame is the mat frame in meters."""
    w, h = spec.mat_size_mm
    return (x_mm - w / 2) / 1000.0, (y_mm - h / 2) / 1000.0


def world_to_mat(spec, x: float, y: float) -> tuple[float, float]:
    w, h = spec.mat_size_mm
    return x * 1000.0 + w / 2, y * 1000.0 + h / 2


def _is_field(world) -> bool:
    """A FieldWorld, whose world frame is the mat frame in meters."""
    return hasattr(world, "place_robot") and hasattr(world, "field")


def place(built: Built, spec, x_mm: float, y_mm: float, heading_deg: float) -> None:
    """Turn the robot so it faces heading_deg on the mat and put its reference point at
    (x_mm, y_mm)."""
    import mujoco

    world = built.world
    if _is_field(world):
        # place_robot sets the robot down on the mat at rest. It places the middle of the
        # footprint, so a second call moves it by the reference point's distance from
        # where it should be.
        f = forward(world)
        yaw = heading_deg - math.degrees(math.atan2(f[1], f[0]))
        world.place_robot((x_mm, y_mm, yaw))
        p = ref_point(world, spec.start.point or built.hub_part) * 1000
        world.place_robot((2 * x_mm - p[0], 2 * y_mm - p[1], yaw))
        return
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
    if _is_field(world):
        x, y = float(p[0]) * 1000, float(p[1]) * 1000
    else:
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
