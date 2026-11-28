"""The parts of an FLL environment that FieldWorld builds, read through robotbench.environment.

``robotbench.environment.load.load`` reads and checks ``environment.yaml``. This module turns
the loaded environment into what the simulation needs: the table, the mat, the outline
areas and one placement per mission model that is transcribed and placed. The format is in
the "FLL environments" section of ``docs/virtual-environment.md`` and in
``docs/build/environment.md``.

Every position is in mat coordinates, in millimeters: the origin is the mat's bottom-left
corner, x runs along the mat's long side and y runs away from the bottom wall.

A model's ``at: [x, y, heading]`` puts the origin of the model's TDL file at (x, y) on the
mat and turns the model heading degrees counterclockwise, seen from above. At heading 0 the
model's LDraw +X points along +x, LDraw +Z along +y and LDraw -Y up. The model is lowered
or raised so its lowest point rests on the mat. This is the convention of the BIOGLOW field
in ``examples/environments/bioglow-2026`` and of ``robotbench.environment.field.start_state``.

A model on a dock takes its dock's pose, and a variant can move a model, as
``robotbench.environment.field.model_pose`` decides for the match setup. Model entries that
name the same file at the same pose are one physical model: ``FieldWorld`` builds it once,
and each entry names its own bodies and joints in it. BIOGLOW uses this for M06 and M07,
which share one model.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.environment.load import Loaded, load
from robotbench.environment.state import MatchSetup

WELDED = ("dual-lock", "fixed", "taped", "dock")  # mounts that hold a model to the mat


@dataclass
class Placement:
    """One mission model or game piece on the field.

    ``name`` is the id of the first model entry that uses it, and ``ids`` lists every
    entry built from it. ``mount`` is the entry's mount: "loose" is a free body, and every
    other mount is held to the mat. ``joints`` lists the part ids the entries' ``joints``
    name, the parts that move.
    """

    name: str
    file: Path
    at: tuple[float, float, float]  # x mm, y mm, heading deg
    mount: str = "dual-lock"
    ids: list[str] = field(default_factory=list)
    joints: list[str] = field(default_factory=list)


@dataclass
class FieldEnvironment:
    loaded: Loaded
    setup: MatchSetup
    inside_mm: tuple[float, float]  # inside of the border walls
    wall_height_mm: float
    wall_thickness_mm: float
    mat_size_mm: tuple[float, float]
    mat_offset_mm: tuple[float, float]  # mat's bottom-left corner from the walls' inside one
    mat_image: Path | None
    areas: dict[str, np.ndarray]  # name -> (N, 2) outline, mm; areas fixed to models excluded
    models: list[Placement]
    # The environment folder's physics.yaml, as read: per model id, collision shapes,
    # Dual Lock and dock holds, joint settings and springs. See ``read_physics``.
    physics: dict = field(default_factory=dict)

    def model_physics(self, model_id: str) -> dict:
        """The physics.yaml settings of one model entry, or an empty map."""
        return dict((self.physics.get("models") or {}).get(model_id) or {})

    def duallock(self, model_ids) -> tuple[float, list[tuple[float, float, str]]]:
        """The Dual Lock squares under a placement's models: the square side in mm, and
        each square's center (X, Z in LDU, in the model's own LDraw frame) with the part it
        sits under, from physics.yaml's ``duallock``. Empty when none are listed."""
        table = self.physics.get("duallock") or {}
        side, squares = 0.0, []
        for mid in model_ids:
            entry = table.get(mid) or {}
            for s in entry.get("squares") or []:
                x, z = s["at"]
                squares.append((float(x), float(z), str(s.get("on", ""))))
            side = max(side, float(entry.get("side_mm", 0.0) or 0.0))
        return side, squares

    @property
    def folder(self) -> Path:
        return self.loaded.folder

    @property
    def env(self):
        """The environment as ``robotbench.environment.schema.Environment``."""
        return self.loaded.env

    @property
    def name(self) -> str:
        return self.loaded.env.season

    @property
    def walls_mm(self) -> tuple[float, float, float, float]:
        """The inside of the border walls (x0, y0, x1, y1) in mat coordinates."""
        ox, oy = self.mat_offset_mm
        return (-ox, -oy, self.inside_mm[0] - ox, self.inside_mm[1] - oy)

    def placement_of(self, model_id: str) -> Placement | None:
        """The placement a model entry is built from, or None if it isn't on the field."""
        return next((p for p in self.models if model_id in p.ids), None)

    def loose_parts(self, placement: Placement) -> dict[str, list[str]]:
        """The loose bodies of one placement that physics.yaml's ``loose_bodies`` names, each
        with the part ids its entry in environment.yaml's ``bodies`` lists. A loose model
        has none, because it is a free body already, and a body that lists no parts yet is
        left out. environment.yaml is read at the time of the call."""
        if placement.mount == "loose":
            return {}
        out = {}
        for full in self.loose_settings():
            mid, _, bname = full.partition(".")
            if mid not in placement.ids:
                continue
            entry = self.env.model(mid)
            parts = list((entry.bodies or {}).get(bname) or []) if entry is not None else []
            if parts:
                out[full] = [str(p) for p in parts]
        return out

    def loose_settings(self) -> dict[str, dict]:
        """physics.yaml's ``loose_bodies`` as "<model>.<body>" -> settings. ``grip`` is the
        grip's ``force_n`` and ``torque_nm`` (empty for the defaults), or None for a body
        that isn't gripped. A grip's ``out``, a direction in the model's LDraw frame, makes
        it let go only when pulled that way past ``force_n``, as a ring slid onto a bar
        comes off only toward the bar's free end. A grip's ``on`` names the part whose body
        it holds the loose body to, instead of the body it rests on. ``pivot`` is
        "<part>.<connector>" of a part of the same model outside the body, which the body
        hangs from on a ball joint at the connector's center, or {"at": that, "axis": "hole"
        or [x, y, z]} for a hinge about the connector's axis or a direction in the model's
        LDraw frame, or None."""
        out = {}
        for item in self.physics.get("loose_bodies") or []:
            conf = dict(item) if isinstance(item, dict) else {"body": item}
            full = str(conf.get("body", ""))
            mid, dot, bname = full.partition(".")
            if not dot or not mid or not bname:
                raise ValueError(
                    f"physics.yaml: loose_bodies entry '{item}' should name a body as "
                    "'<model>.<body>', such as m02.seed-1."
                )
            grip = conf.get("grip", {})
            if grip in (None, False, "none"):
                grip = None
            elif not isinstance(grip, dict):
                raise ValueError(
                    f"physics.yaml: the grip of loose body '{full}' should be none or a map "
                    "with force_n and torque_nm."
                )
            pivot = conf.get("pivot")
            at = pivot.get("at") if isinstance(pivot, dict) else pivot
            if pivot is not None and (not isinstance(at, str) or "." not in at):
                raise ValueError(
                    f"physics.yaml: the pivot of loose body '{full}' should name a part's "
                    "connector as '<part>.<connector>', such as beam_5_5.hole[1]."
                )
            if isinstance(pivot, dict):
                axis = pivot.get("axis")
                if axis is not None and axis != "hole" and len(list(axis)) != 3:
                    raise ValueError(
                        f"physics.yaml: the pivot axis of loose body '{full}' should be hole "
                        "or a direction [x, y, z] in the model's LDraw frame."
                    )
                pivot = {"at": at, "axis": axis}
            out[full] = {"grip": grip, "pivot": pivot}
        return out


def from_loaded(loaded: Loaded, setup: MatchSetup | None = None) -> FieldEnvironment:
    """The field of a loaded environment for one match setup (docks and variant)."""
    from robotbench.environment.field import model_pose

    env = loaded.env
    setup = setup or MatchSetup(docks=env.default_docks(), variant=env.default_variant())
    image = loaded.path(env.mat.image) if env.mat.image else None
    if image is not None and not image.exists():
        image = None  # the mat image is supplied by the user and may be missing
    areas = {
        name: np.asarray(a.points, float).reshape(-1, 2)
        for name, a in env.areas.items()
        if a.points is not None
    }
    variant = next((v for v in env.variants if v.id == setup.variant), None)
    models: list[Placement] = []
    for m in env.models:
        f = loaded.path(m.file)
        pose = model_pose(loaded, m, setup)
        if not m.transcribed or pose is None or not f.exists():
            continue
        mount = m.mount
        for ch in variant.changes if variant else []:
            if ch.model == m.id and ch.mount is not None:
                mount = ch.mount
        at = (float(pose[0]), float(pose[1]), float(pose[2]))
        same = next(
            (p for p in models if p.file.resolve() == f.resolve() and np.allclose(p.at, at)), None
        )
        moving = [str(pid).strip().lstrip("-").strip() for pid in m.joints.values() if pid]
        if same is not None:
            same.ids.append(m.id)
            same.joints += moving
            continue
        models.append(Placement(m.id, f, at, mount, [m.id], moving))
    return FieldEnvironment(
        loaded=loaded,
        setup=setup,
        inside_mm=tuple(float(v) for v in env.table.inside_mm),
        wall_height_mm=float(env.table.wall_height_mm),
        wall_thickness_mm=float(env.table.wall_thickness_mm),
        mat_size_mm=tuple(float(v) for v in env.mat.size_mm),
        mat_offset_mm=env.mat_offset(),
        mat_image=image,
        areas=areas,
        models=models,
        physics=read_physics(loaded.folder),
    )


PHYSICS_FILE = "physics.yaml"


def read_physics(folder: Path) -> dict:
    """The environment folder's ``physics.yaml``, or an empty map when it has none.

    environment.yaml describes the game and its format is fixed, so the simulation's
    settings for the models live next to it in ``physics.yaml``::

        models:
          lever:                         # a model id from environment.yaml
            collision:                   # shapes, as physics.collision.read_collision
              parts: {arm: split}
            hold: {force_n: 15, torque_nm: 0.5}   # Dual Lock or dock release limits
            joints:                      # by joint name from environment.yaml
              arm:
                range: [0, 95]           # degrees for a hinge, mm for a slide
                damping: 0.002           # N m s per radian (N s per m for a slide)
                friction: 0.002          # N m (N for a slide)
                spring: {stiffness: 0.01, rest: 0}    # N m per radian, rest in degrees
                detent: {at: [0, 90], torque: 0.05, width: 10}
                touch: [stop_beam]       # parts its moving part collides with, its parent too
            springs:                     # rubber bands as springs (SIM-10)
              band: {from: post.hole[1], to: arm.hole[5], stiffness: 50, rest_mm: 40}
            release: {part: lever_pin}   # a dock's release lever
            riders: [pin_1, pin_2]       # parts welded to the part they're joined to
            slides:                      # slide joints no TDL connector gives
              collar: {part: collar_beam, on: trunk_beam, axis: [0, -1, 0]}   # LDraw axis
        duallock:                        # Dual Lock squares under a held model
          lever:
            side_mm: 17
            squares: [{at: [-40, 0], on: base}, {at: [40, 0], on: base}]   # X, Z in LDU
        loose_bodies:                    # bodies of held models that come away on their own
          - m02.seed-1                   # "<model id>.<body name>" from environment.yaml
          - {body: m02.seed-2, grip: {force_n: 1.0, torque_nm: 0.02}}
          - {body: m02.seed-3, grip: {force_n: 1.0, out: [0, -0.51, -0.86]}}   # LDraw
          - {body: m04.leaf-1, grip: none}

    A loose body is a body of a model held by Dual Lock, a dock, tape or a fixed mount
    that sits on the model without being fastened, such as a seed on a stalk. FieldWorld
    makes it a free body of its own from the parts environment.yaml's ``bodies`` lists for
    it (``FieldWorld.loose_bodies``). A grip holds it where it sits until a push passes
    the grip's force or torque, as a friction pin or a stud holds a piece
    (``physics.fieldmodels``). ``grip: none`` leaves a piece that lies on its model, such
    as a leaf in a nest, to rest by its weight alone.

    Every key is optional. ``physics.field`` documents what each setting does.
    """
    f = Path(folder) / PHYSICS_FILE
    if not f.exists():
        return {}
    from robotbench.physics.collision import read_yaml_text

    data = read_yaml_text(f.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{f} should hold a map with a 'models' key.")
    return data


def load_field_environment(path: str | Path, setup: MatchSetup | None = None) -> FieldEnvironment:
    """Read an environment folder, or its environment.yaml file."""
    path = Path(path)
    if path.is_file():
        path = path.parent
    return from_loaded(load(path), setup)
