"""The FLL field for the studio: the table, the mat, the areas and the mission models.

The field is read from an environment folder through ``robotbench.physics.field_env``, in the
format of ``examples/environments/bioglow-2026`` (older folders in the format of
``examples/fll/bioglow/field`` are still read): ``environment.yaml`` gives the table, the
mat, the launch and home areas and a pose ``at: [x, y, heading]`` for each mission model
file. The pose puts the model's TDL origin at (x, y) mm on the mat, with LDraw +X east, +Z
north and -Y up at heading 0, and
heading turning counterclockwise seen from above. Interchangeable models sit on docks.

Coordinates in the studio use the mat's south-west corner as the origin:

- mat millimeters: x east, y north;
- MuJoCo: the same in meters, z up, so the robot's start position is in mat coordinates;
- glTF in the browser: x east, y up, -z north, in meters.

Placing all 16 BIOGLOW models in one TDL file takes more than 25 minutes, while each model
alone takes 0.1 to 2 s. So each model file is placed on its own, in a separate process (the
solver keeps state between loads, and the robot's placement shouldn't see the field's), and
the pose from ``environment.yaml`` is applied afterward. The result, one mesh key and one
matrix per part body, is kept on disk under a hash of every file it was made from.
"""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

LDU_MM = 0.4
CACHE_FORMAT = 1
AREA_COLORS = {"launch-left": "#d81e28", "launch-right": "#1e5ac8"}


@dataclass
class FieldInfo:
    """What the studio reads from an environment folder."""

    folder: Path
    name: str
    inside_mm: tuple[float, float]
    surface_mm: tuple[float, float]
    wall_height_mm: float
    wall_thickness_mm: float
    mat_size_mm: tuple[float, float]
    mat_offset_mm: tuple[float, float]  # mat's south-west corner from the walls' inside one
    mat_image: Path | None
    areas: dict = field(default_factory=dict)  # name -> area spec from environment.yaml
    models: list = field(default_factory=list)  # (id, file, [x, y, heading])
    docks: dict = field(default_factory=dict)  # dock id -> model id, as the project chose
    # The folder robotbench.environment and FieldWorld read. For a folder in the older format
    # it's another folder, and its models replace the ones in this folder's environment.yaml,
    # so the field on screen is the field the physics simulates.
    physics: Path | None = None

    @property
    def walls_mm(self) -> tuple[float, float, float, float]:
        """Inside of the walls (x0, y0, x1, y1) in mat millimeters."""
        ox, oy = self.mat_offset_mm
        return (-ox, -oy, self.inside_mm[0] - ox, self.inside_mm[1] - oy)


def environment_file(path: str | Path) -> Path | None:
    p = Path(path)
    if p.is_dir():
        p = p / "environment.yaml"
    return p if p.is_file() else None


def _compose(dock: list[float], local: list[float]) -> list[float]:
    x, y, h = dock
    lx, ly, lh = local
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return [x + c * lx - s * ly, y + s * lx + c * ly, (h + lh) % 360]


# The dock choice of a team when the project doesn't name one. For BIOGLOW, the handouts and
# the team videos put M13 on the mine dock, M14 on the farm dock and M15 on the city dock.
# The environment's own defaults (city M14, farm M15) are the referee's starting choice.
SEASON_DOCKS = {"BIOGLOW 2026-27": {"mine": "m13", "farm": "m14", "city": "m15"}}

_PHYSICS: dict[tuple, Path | None] = {}


def _season(f: Path) -> str | None:
    from ruamel.yaml import YAML

    try:
        data = YAML(typ="safe").load(f.read_text(encoding="utf-8")) or {}
    except Exception:  # an unreadable file has no season
        return None
    s = data.get("season") if isinstance(data, dict) else None
    return str(s) if s else None


def _loads(folder: Path) -> bool:
    from robotbench.environment.load import load

    try:
        load(folder)
    except Exception:  # not in the robotbench.environment format
        return False
    return True


def physics_folder(path: str | Path) -> Path | None:
    """The environment folder FieldWorld and the scoring read for a project's environment.

    That's the folder itself when robotbench.environment can read it. The older format of
    ``examples/fll/bioglow/field`` can't be read that way, and its models and poses were
    merged into ``examples/environments/bioglow-2026``. So for a folder in the older format,
    this returns the folder in ``examples/environments`` with the same season, or None.
    """
    f = environment_file(path)
    if f is None:
        return None
    key = (str(f.resolve()), f.stat().st_mtime_ns)
    if key in _PHYSICS:
        return _PHYSICS[key]
    out = None
    if _loads(f.parent):
        out = f.parent
    else:
        from robotbench.studio.project import examples_dir

        season = _season(f)
        for cand in sorted((examples_dir() / "environments").glob("*/environment.yaml")):
            if season and _season(cand) == season and _loads(cand.parent):
                out = cand.parent
                break
    _PHYSICS[key] = out
    return out


def project_docks(settings: dict | None, folder: str | Path | None) -> dict | None:
    """The project's dock choice (dock id -> model id): ``docks`` in project.yaml, or the
    season's team choice in ``SEASON_DOCKS`` for a project made before that setting, or
    None."""
    docks = (settings or {}).get("docks")
    if isinstance(docks, dict) and docks:
        return {str(k): str(v) for k, v in docks.items()}
    f = environment_file(folder) if folder is not None else None
    season = _season(f) if f is not None else None
    return dict(SEASON_DOCKS[season]) if season in SEASON_DOCKS else None


def match_setup(physics: Path, docks: dict | None):
    """A ``MatchSetup`` with the environment's default variant and these docks over the
    environment's default docks."""
    from robotbench.environment.load import load
    from robotbench.environment.state import MatchSetup

    env = load(physics).env
    merged = env.default_docks() | {str(k): str(v) for k, v in (docks or {}).items()}
    return MatchSetup(docks=merged, variant=env.default_variant())


def physics_environment(physics: Path, docks: dict | None = None):
    """The ``physics.field_env.FieldEnvironment`` of a folder for these docks."""
    from robotbench.physics.field_env import load_field_environment

    return load_field_environment(physics, match_setup(physics, docks))


def read_field(path: str | Path, docks: dict | None = None) -> FieldInfo:
    """Read an environment folder or its environment.yaml.

    The folder is read with the shared loader (``robotbench.physics.field_env``), which checks
    it against the environment format. A folder in the older format of
    ``examples/fll/bioglow/field`` fails that check and is read by ``_read_field_legacy``.
    ``docks`` maps a dock id to the model the team puts on it (the project's ``docks``
    setting). Docks it doesn't name keep the environment's default.
    """
    from robotbench.environment.load import EnvironmentError_, load
    from robotbench.environment.state import MatchSetup
    from robotbench.physics.field_env import from_loaded

    f = environment_file(path)
    if f is None:
        raise FileNotFoundError(f"There's no environment.yaml in {path}.")
    docks = {str(k): str(v) for k, v in (docks or {}).items()}
    try:
        raw = load(f.parent)
    except EnvironmentError_:
        if _is_legacy(f):
            return _read_field_legacy(f, docks)
        raise
    chosen = {**raw.env.default_docks(), **docks}
    loaded = from_loaded(raw, MatchSetup(docks=chosen, variant=raw.env.default_variant()))
    env = loaded.env
    inside = tuple(float(v) for v in env.table.inside_mm)
    t = float(env.table.wall_thickness_mm)
    areas = {
        name: [list(map(float, pt)) for pt in a.points]
        for name, a in env.areas.items()
        if a.points is not None and a.kind in ("home", "launch")
    }
    return FieldInfo(
        folder=loaded.folder,
        name=str(loaded.name or loaded.folder.name),
        inside_mm=inside,
        surface_mm=(inside[0] + 2 * t, inside[1] + 2 * t),
        wall_height_mm=float(env.table.wall_height_mm),
        wall_thickness_mm=t,
        mat_size_mm=tuple(float(v) for v in env.mat.size_mm),
        mat_offset_mm=tuple(float(v) for v in env.mat_offset()),
        mat_image=loaded.mat_image,
        areas=areas,
        models=[(p.name, p.file, [float(v) for v in p.at]) for p in loaded.models],
        docks=docks,
        physics=loaded.folder,
    )


def _is_legacy(f: Path) -> bool:
    """True for an environment.yaml in the older format, which places docked models with
    ``interchangeable`` and ``dock_setup``."""
    from ruamel.yaml import YAML

    try:
        data = YAML(typ="safe").load(f.read_text(encoding="utf-8")) or {}
    except Exception:
        return False
    return isinstance(data, dict) and ("interchangeable" in data or "dock_setup" in data)


def _read_field_legacy(f: Path, docks: dict | None = None) -> FieldInfo:
    """Read an environment.yaml in the format of ``examples/fll/bioglow/field``."""
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load(f.read_text(encoding="utf-8")) or {}
    folder = f.parent
    table = data.get("table") or {}
    wall = table.get("wall") or {}
    mat = data.get("mat") or {}
    inside = tuple(float(v) for v in table.get("inside_mm", (2362, 1143)))
    t = float(wall.get("thickness_mm", table.get("wall_thickness_mm", 38)))
    surface = tuple(
        float(v) for v in table.get("surface_mm", (inside[0] + 2 * t, inside[1] + 2 * t))
    )
    mat_size = tuple(float(v) for v in mat.get("size_mm", inside))
    if "mat_offset_mm" in table:
        offset = tuple(float(v) for v in table["mat_offset_mm"])
    else:
        offset = ((inside[0] - mat_size[0]) / 2, 0.0)
    image = folder / mat["image"] if mat.get("image") else None
    if image is not None and not image.exists():
        image = None
    physics = physics_folder(folder)
    if physics is not None:
        # One entry per physical model from the folder FieldWorld reads, named its way.
        fe = physics_environment(physics, docks)
        models = [(p.name, p.file, [float(v) for v in p.at]) for p in fe.models]
    else:
        models = _legacy_models(data, folder, docks)
    return FieldInfo(
        folder=folder,
        name=str(data.get("season") or data.get("name") or folder.name),
        inside_mm=inside,
        surface_mm=surface,
        wall_height_mm=float(wall.get("height_mm", table.get("wall_height_mm", 64))),
        wall_thickness_mm=t,
        mat_size_mm=mat_size,
        mat_offset_mm=offset,
        mat_image=image,
        areas=dict(data.get("areas") or {}),
        models=models,
        docks=dict(docks or {}),
        physics=physics,
    )


def _legacy_models(data: dict, folder: Path, docks: dict | None) -> list:
    models = []
    for m in data.get("models") or []:
        mid = str(m.get("id") or m.get("name") or Path(m["file"]).name.split(".")[0])
        at = [float(v) for v in m["at"]] + [0.0] * (3 - len(m["at"]))
        models.append((mid, folder / m["file"], at[:3]))
    inter = {str(m["id"]): m for m in data.get("interchangeable") or []}
    sites = data.get("docks") or {}
    for site, mid in {**(data.get("dock_setup") or {}), **(docks or {})}.items():
        m = inter.get(str(mid))
        if m is None or site not in sites:
            continue
        pose = _compose([float(v) for v in sites[site]["at"]], [float(v) for v in m["on_dock"]])
        models.append((str(mid), folder / m["file"], pose))
    return models


def field_matrix(pose: list[float]) -> np.ndarray:
    """A model's LDraw frame to the field's LDraw frame (LDU, origin at the mat corner)."""
    x, y, h = pose
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    m = np.eye(4)
    m[:3, :3] = [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    m[:3, 3] = [x / LDU_MM, 0, y / LDU_MM]
    return m


# --- areas ---------------------------------------------------------------------------------


def _outlines(spec, mat_size: tuple[float, float]) -> list[list[list[float]]]:
    """Closed outlines (mm) for one area spec: quarter_circle, rect, union or a polygon."""
    if isinstance(spec, dict):
        if "union" in spec:
            return [o for part in spec["union"] for o in _outlines(part, mat_size)]
        if "quarter_circle" in spec:
            q = spec["quarter_circle"]
            cx, cy = (float(v) for v in q["center"])
            r = float(q["radius_mm"])
            # The quarter that lies on the mat.
            sx = 1.0 if cx < mat_size[0] / 2 else -1.0
            sy = 1.0 if cy < mat_size[1] / 2 else -1.0
            pts = [[cx, cy]]
            for i in range(33):
                a = math.pi / 2 * i / 32
                pts.append([cx + sx * r * math.cos(a), cy + sy * r * math.sin(a)])
            return [pts]
        if "rect" in spec:
            (x0, y0), (x1, y1) = spec["rect"]
            return [[[x0, y0], [x1, y0], [x1, y1], [x0, y1]]]
        if "polygon" in spec:
            return _outlines(spec["polygon"], mat_size)
        return []
    pts = np.asarray(spec, float).reshape(-1, 2)
    return [pts.tolist()] if len(pts) >= 3 else []


def area_outlines(info: FieldInfo) -> list[dict]:
    out = []
    for name, spec in info.areas.items():
        try:
            lines = _outlines(spec, info.mat_size_mm)
        except (KeyError, TypeError, ValueError):
            continue
        color = AREA_COLORS.get(name, "#59636e")
        out.append({"name": name, "color": color, "lines": lines})
    return out


# --- mission model instances ---------------------------------------------------------------


def cache_key(info: FieldInfo) -> str:
    """A hash of everything the instances are made from."""
    from robotbench.parts.catalog import catalog_path

    h = hashlib.sha1(f"studio-field {CACHE_FORMAT}".encode())
    files = [environment_file(info.folder)] + sorted({p for _, p, _ in info.models})
    files.append(catalog_path())
    for p in files:
        h.update(str(p.name).encode())
        try:
            h.update(Path(p).read_bytes())
        except OSError:
            h.update(b"missing")
    for mid, _, pose in info.models:
        h.update(json.dumps([mid, pose]).encode())
    return h.hexdigest()[:20]


def cache_file(info: FieldInfo) -> Path:
    from robotbench.paths import cache_root

    return cache_root() / "studio-fields" / f"{cache_key(info)}.json"


def model_instances(info: FieldInfo, catalog=None) -> tuple[list[dict], list[dict]]:
    """Place each model file alone and move it to its pose. Returns the instances
    ``{id, model, part, ldraw, color, mesh, m}`` and one ``{id, parts, errors, seconds}``
    per model."""
    from robotbench.export.gltf import gltf_matrix
    from robotbench.ldraw.colors import ColorTable, lookup
    from robotbench.studio.meshes import mesh_key
    from robotbench.tdl.assemble import load

    if catalog is None:
        from robotbench.parts.catalog import default_catalog

        catalog = default_catalog()
    table = ColorTable(catalog.library.ldconfig)
    instances, report = [], []
    for mid, path, pose in info.models:
        t0 = time.perf_counter()
        asm = load(path, catalog)
        fm = field_matrix(pose)
        placed = asm.placed()
        for inst in placed:
            if inst.hidden:
                continue
            for body in inst.part.bodies:
                color = inst.color
                if body.color is not None:
                    color = lookup(table, body.color) or color
                m = gltf_matrix(fm @ inst.matrix @ body.matrix)
                bid = inst.id if body.name == "main" else f"{inst.id}.{body.name}"
                instances.append(
                    {
                        "id": f"{mid}/{bid}",
                        "model": mid,
                        "part": inst.part.name,
                        "ldraw": body.ldraw,
                        "color": int(color),
                        "mesh": mesh_key(body.ldraw, color),
                        "m": [round(float(v), 6) for v in m.T.ravel()],
                    }
                )
        errors = sum(d.severity == "error" for d in asm.diagnostics)
        seconds = round(time.perf_counter() - t0, 2)
        report.append({"id": mid, "parts": len(placed), "errors": errors, "seconds": seconds})
    return instances, report


def _build_in_subprocess(folder: Path, out: Path, docks: dict | None = None) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".part")
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "robotbench.studio.field",
            str(folder),
            str(tmp),
            json.dumps(docks or {}),
        ],
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0 or not tmp.exists():
        tail = (proc.stderr or proc.stdout or "").strip().splitlines()[-1:] or ["no output"]
        raise RuntimeError(f"The field models couldn't be placed: {tail[0]}")
    tmp.replace(out)


def load_instances(info: FieldInfo, subprocess_ok: bool = True, catalog=None) -> dict:
    """The model instances from the disk cache, or placed now and cached.
    Returns ``{instances, models, seconds, cached}``."""
    t0 = time.perf_counter()
    path = cache_file(info)
    cached = path.exists()
    if not cached:
        if subprocess_ok:
            _build_in_subprocess(info.folder, path, info.docks)
        else:
            instances, report = model_instances(info, catalog)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({"instances": instances, "models": report}), "utf-8")
    data = json.loads(path.read_text(encoding="utf-8"))
    data["seconds"] = round(time.perf_counter() - t0, 2)
    data["cached"] = cached
    return data


def scene(
    folder: str | Path,
    meshes=None,
    subprocess_ok: bool = True,
    catalog=None,
    docks: dict | None = None,
) -> dict:
    """The ``field`` message for the page, without its type. See docs/build/shell.md."""
    info = read_field(folder, docks)
    data = load_instances(info, subprocess_ok=subprocess_ok, catalog=catalog)
    instances = []
    for i in data["instances"]:
        if meshes is not None:
            meshes.register(i["ldraw"], i["color"])
        instances.append({k: i[k] for k in ("id", "model", "part", "mesh", "m")})
    return {
        "name": info.name,
        "folder": str(info.folder),
        "table": {
            "inside_mm": list(info.inside_mm),
            "surface_mm": list(info.surface_mm),
            "wall_height_mm": info.wall_height_mm,
            "wall_thickness_mm": info.wall_thickness_mm,
            "mat_offset_mm": list(info.mat_offset_mm),
        },
        "mat": {"size_mm": list(info.mat_size_mm), "image": info.mat_image is not None},
        "areas": area_outlines(info),
        "instances": instances,
        "models": data["models"],
        "seconds": data["seconds"],
        "cached": data["cached"],
        "physics": str(info.physics) if info.physics else None,
        "docks": info.docks,
    }


_BUILD_LOCK = threading.Lock()


def studio_scene(folder: str | Path, meshes, docks: dict | None = None) -> dict:
    """``scene`` for the studio server: one build at a time in the process, then the part
    meshes are written in a background thread so the browser's requests find them."""
    with _BUILD_LOCK:
        msg = scene(folder, meshes, docks=docks)
    keys = {i["mesh"] for i in msg["instances"]}
    threading.Thread(target=meshes.warm, args=(keys,), name="field-meshes", daemon=True).start()
    return msg


def physics_mat(info: FieldInfo):
    """The mat image as a ``physics.world.Mat`` in MuJoCo coordinates: the mat's south-west
    corner at the origin, so the image's top-left corner is at (0, mat height)."""
    if info.mat_image is None:
        return None
    from dataclasses import replace

    from robotbench.physics.world import Mat

    mat = Mat.load(info.mat_image, info.mat_size_mm)
    return replace(mat, origin_mm=(0.0, info.mat_size_mm[1]))


# --- start positions in mat coordinates ----------------------------------------------------


@dataclass
class Reference:
    """Where a robot's start point is as placed in its model file: ``point`` in MuJoCo mm
    (midway between the drive wheels) and ``forward`` the heading in degrees it drives
    toward when its movement pair moves forward."""

    point: tuple[float, float] = (0.0, 0.0)
    forward: float = 0.0


def reference(asm, mech) -> Reference:
    """The midpoint of the drive wheels and the forward heading. The first drive motor in
    port order is the left one, as in SPIKE movement pairs (``testing.world.drive_motors``),
    so forward points away from the right wheel's side: forward = (left - right) x up."""
    from robotbench.physics.world import LDU, TO_MJ
    from robotbench.testing.world import drive_motors

    motors = drive_motors(asm, mech)
    wheels = []
    for mid in motors[:2]:
        g = mech.group_of.get((mid, "output"))
        for inst in asm.placed():
            if inst.part.kind == "wheel" and mech.group_of.get((inst.id, "main")) == g:
                bb = np.array(asm.catalog.meshes.get(inst.part.bodies[0].ldraw).bbox, float)
                c = inst.matrix[:3, :3] @ ((bb[0] + bb[1]) / 2) + inst.matrix[:3, 3]
                wheels.append(TO_MJ @ c * LDU * 1000)
                break
    if len(wheels) < 2:
        return Reference()
    left, right = wheels[0][:2], wheels[1][:2]
    mid = (left + right) / 2
    side = left - right
    fwd = math.degrees(math.atan2(-side[0], side[1]))
    return Reference((float(mid[0]), float(mid[1])), fwd)


def start_from_mat(x: float, y: float, heading: float, ref: Reference):
    """The ``live.Start`` that puts the robot's reference point at (x, y) mm facing heading."""
    from robotbench.studio.live import Start

    h = heading - ref.forward
    a = math.radians(h)
    px, py = ref.point
    tx = x - (math.cos(a) * px - math.sin(a) * py)
    ty = y - (math.sin(a) * px + math.cos(a) * py)
    return Start(round(tx, 2), round(ty, 2), round(h, 3))


def mat_from_start(start, ref: Reference) -> dict:
    a = math.radians(start.heading)
    px, py = ref.point
    x = start.x + math.cos(a) * px - math.sin(a) * py
    y = start.y + math.sin(a) * px + math.cos(a) * py
    return {
        "x": round(x, 1),
        "y": round(y, 1),
        "heading": round((start.heading + ref.forward) % 360, 1),
    }


def _main() -> None:
    folder, out = Path(sys.argv[1]), Path(sys.argv[2])
    docks = json.loads(sys.argv[3]) if len(sys.argv) > 3 else None
    info = read_field(folder, docks)
    instances, report = model_instances(info)
    out.write_text(json.dumps({"instances": instances, "models": report}), encoding="utf-8")


if __name__ == "__main__":
    _main()
