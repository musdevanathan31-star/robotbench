"""Live runs: a program runs on the virtual hub in a thread while the browser plays it.

``LiveRun`` loads the robot, builds the world (MuJoCo with physics on, the kinematic model
with physics off), and runs a word-block or Python program on a ``VirtualHub``. The hub's
tick is wrapped, so between ticks the run can pause, step, stop, wait for the browser's
playback, and record a frame. Frames are kept 30 times per simulated second, and every
tick while stepping. Each frame holds one pose per rigid body in glTF axes, the hub's port
values, the running blocks or Python line, and new output lines.

The run never waits for real time. It runs ahead of the browser's playback by at most
``LEAD_FAST`` seconds times the playback speed, or ``LEAD_SLOW`` when it runs slower than
the playback, and with no limit at "As fast as possible". So the browser plays at the
chosen speed when the simulation is fast, and plays back what was simulated when it's slow.

A wall-clock watchdog stops a program whose simulated time hasn't moved for
``WATCHDOG_S`` seconds: a Python loop with no wait in it never lets the hub tick. It
raises an exception in the run's thread, which Python delivers between bytecodes.

The world goes through ``RunWorld``, so the physics session's ``FieldWorld`` (SIM-38 in
docs/simulator-requirements.md) can replace ``MujocoWorld`` here without changes to the
rest of the run.
"""

from __future__ import annotations

import contextlib
import ctypes
import json
import math
import re
import sys
import threading
import time
import traceback
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from robotbench.export.gltf import C4, C4_INV, gltf_matrix

TICK = 0.01
FRAME_EVERY = 1 / 30
LEAD_FAST = 0.5  # simulated seconds ahead of playback, at 1x, when the run keeps up
LEAD_SLOW = 2.5  # the same when it doesn't, so the browser can hold 2 s of frames
WATCHDOG_S = 3.0
STOP_GRACE_S = 0.5
TIP_DEG = 60.0
LINE_MAT_MM = (1200.0, 900.0)
LINE_MM = 20.0

NO_WAIT = (
    "The program ran for 3 seconds without letting the robot's time move forward. "
    "A loop with no wait in it does this. Add a wait of 10 ms inside the loop."
)

# The stand-in SPIKE modules and the hub's "current hub" are global to the process, so one
# program runs at a time.
RUN_LOCK = threading.Lock()


class RunStopped(BaseException):
    """Raised in the run's thread to end the program. A BaseException, so a student's
    ``except Exception`` doesn't catch it."""


class NoWaitLoop(BaseException):
    """Raised in the run's thread by the watchdog."""


@dataclass
class Settings:
    physics: bool = True
    seconds: float = 30.0
    mat: str = "plain"  # plain, line-oval, or field for the project's environment mat
    random_changes: bool = False
    speed: float = 1.0  # playback speed, 0 for as fast as possible
    seed: int | None = None  # the random changes' seed; None draws one for the run

    @staticmethod
    def from_dict(d: dict | None) -> Settings:
        d = d or {}
        s = Settings()
        s.physics = bool(d.get("physics", s.physics))
        s.seconds = max(0.5, min(600.0, float(d.get("seconds", s.seconds) or s.seconds)))
        s.mat = d.get("mat") if d.get("mat") in ("line-oval", "field") else "plain"
        s.random_changes = bool(d.get("random_changes", False))
        s.speed = max(0.0, float(d.get("speed", s.speed) or 0.0))
        if d.get("seed") not in (None, ""):
            s.seed = int(d["seed"])
        return s

    def conditions(self) -> str:
        return "Random changes on" if self.random_changes else "No random changes"


def field_changes(on: bool):
    """The FieldWorld random changes for the Run settings' "Random changes" switch: every
    change FieldWorld has, at its "A little" setting from ``testing.changes``."""
    from robotbench.physics.field import RandomChanges
    from robotbench.testing.changes import A_LITTLE, BY_KEY

    if not on:
        return RandomChanges()

    def n(key: str) -> dict:
        return BY_KEY[key].numbers[A_LITTLE]

    lo, hi = n("wobbly_gears")["backlash_mm"]
    return RandomChanges(
        start_xy_mm=n("start_position")["distance_mm"],
        start_heading_deg=n("start_position")["heading_deg"],
        model_xy_mm=n("mission_models")["distance_mm"],
        model_heading_deg=n("mission_models")["heading_deg"],
        tire_grip=n("dusty_wheels")["grip"],
        one_tire_loss=n("one_wheel_slips")["less"],
        tilt_deg=n("table_not_level")["tilt_deg"],
        motor_scale=n("low_battery")["level"],
        backlash_mm=(lo, hi),
        wheel_radius_scale=1.0 - n("worn_tires")["smaller"],
    )


@dataclass
class Start:
    """Where the robot starts: its placed position turned by ``heading`` degrees about the
    vertical, then moved ``x``, ``y`` mm on the mat."""

    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0

    @staticmethod
    def from_dict(d: dict | None) -> Start:
        d = d or {}
        return Start(
            float(d.get("x", 0) or 0), float(d.get("y", 0) or 0), float(d.get("heading", 0) or 0)
        )

    def mj(self) -> np.ndarray:
        """The move as a 4x4 in MuJoCo axes (meters, z up)."""
        a = math.radians(self.heading)
        m = np.eye(4)
        m[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
        m[0, 3], m[1, 3] = self.x / 1000.0, self.y / 1000.0
        return m

    def ldraw(self) -> np.ndarray:
        from robotbench.physics.world import LDU, TO_MJ

        c = np.eye(4)
        c[:3, :3] = TO_MJ * LDU
        return np.linalg.inv(c) @ self.mj() @ c


# --- the robot and its world ---------------------------------------------------------------


@dataclass
class Robot:
    """The placed robot, its mechanism and what the browser needs to draw it."""

    asm: object
    mech: object
    instances: list[dict]  # {id, part, mesh, group, m}
    floor_y: float  # lowest point of the placed robot, glTF meters
    problems: int  # error diagnostics
    # The attachments mounted for the run, as (file, mount statements), and a key that
    # changes when the robot's files or the attachments change.
    attachments: tuple = ()
    key: tuple = ()
    # How far the attachments reach below the robot's own lowest point, in mm. The run sets
    # the robot on its lowest point, so an attachment that hangs lower lifts the wheels.
    hangs_below_mm: float = 0.0
    # The free bodies the run puts on the field with the robot: team equipment and team
    # pieces (``Extra``), each placed where it stands against the robot at the start.
    extras: tuple = ()


@dataclass(frozen=True)
class TeamPiece:
    """A team piece a start position carries, from its ``pieces`` list in positions.yaml:
    ``{slot: keystone-species, file: pieces/keystone-species.tdl.yaml}``. The slot is the
    environment's ``team_pieces`` id. ``on`` names the robot part the piece rests on, such
    as "reach". Without it, the run finds the part right under the piece."""

    slot: str
    on: str = ""


@dataclass(frozen=True)
class Extra:
    """A free body a run puts on the field next to the robot.

    Team equipment is an attachment with ``mount: []`` in positions.yaml and no ``mount:``
    in its file, such as M03's push frame: the robot pushes it and leaves it at a model.
    A team piece is a ``TeamPiece``. Both files use the robot file's axes, so a file's
    origin goes where the robot file's origin is at the start, and the body starts where
    the file draws it against the robot.
    """

    name: str  # the FieldWorld body: the attachment's name, or "piece:<slot>"
    kind: str  # "equipment" or "team-piece"
    file: str  # absolute path of the TDL file
    on: str = ""  # the robot part whose start pose the body follows; "" for the robot


def attachment_key(attachments, pieces=None) -> tuple:
    """A hashable form of a start position's ``attachments`` and ``pieces`` lists. Each
    attachment is (file, mount statements), or (file, None) for one with ``mount: []``,
    which the robot pushes but doesn't carry. Each team piece is (file, ``TeamPiece``)."""
    out = []
    for a in attachments or []:
        if isinstance(a, str):
            a = {"file": a}
        file = str(a.get("file") or "")
        if "mount" in a and a["mount"] is not None and not a["mount"]:
            out.append((file, None))
        else:
            out.append((file, tuple(str(s) for s in a.get("mount") or [])))
    for p in pieces or []:
        if not isinstance(p, dict) or not p.get("file") or not p.get("slot"):
            continue
        out.append((str(p["file"]), TeamPiece(str(p["slot"]), str(p.get("on") or ""))))
    return tuple(out)


_END = re.compile(r"(?<![\w/.])([\w/-]+)\.([ab])\b")
_INSERT = re.compile(r"\{\s*insert:\s*([\w/-]+)\.([ab])\b")


def pushed_through(robot_text: str, statements) -> str:
    """The robot's TDL text with each pin an attachment hooks onto by an end the robot
    already uses pushed through to its other end.

    The Advanced Driving Base's two red front pins go into the magenta frame by end b, so
    end a sticks out of the front (LEGO's driving base step 11). The lift arm's frame goes
    on end b once the pins are pushed in from the front (Lift Arm step 22), so a mount
    statement on ``front_frame_pin_1.b`` means the robot inserts that pin by end a, from
    the other side of the hole. Pins the statements don't name stay as they are."""
    wanted = {m.groups() for s in statements for m in _END.finditer(str(s))
              if not re.match(r"(ATT|att\d+)(/|$)", m.group(1))}
    if not wanted:
        return robot_text
    out = []
    for line in robot_text.splitlines(keepends=True):
        m = _INSERT.search(line)
        if m and m.groups() in wanted:
            pin, end = m.groups()
            other = "a" if end == "b" else "b"
            line = line[: m.start(1)] + f"{pin}.{other}" + line[m.end(2) :]
            if re.search(r",\s*side:\s*\"?-\"?", line):
                line = re.sub(r",\s*side:\s*\"?-\"?", "", line, count=1)
            else:
                line = re.sub(r",\s*side:\s*\"?\+\"?", "", line, count=1)
                line = re.sub(r"(into:\s*[^,}]+)", r'\1, side: "-"', line, count=1)
        out.append(line)
    return "".join(out)


def _resolve(file: str, root: Path) -> Path:
    p = Path(file)
    return (p if p.is_absolute() else Path(root) / p).resolve()


def split_attachments(attachments: tuple, root: Path) -> tuple[tuple, list[tuple]]:
    """``attachment_key`` entries split into those mounted on the robot, as (file, mount
    statements) for ``fit_text``, and the free bodies, as (name, kind, file, TeamPiece or
    None). An attachment with ``mount: []`` whose file has its own ``mount:`` block is
    mounted with it, as ``fit_text`` mounts every attachment."""
    from robotbench.studio.tdltext import mount_statements

    mounted, free = [], []
    for file, mounts in attachments:
        if isinstance(mounts, TeamPiece):
            free.append((f"piece:{mounts.slot}", "team-piece", str(_resolve(file, root)), mounts))
            continue
        if mounts is None:
            try:
                own = mount_statements(_resolve(file, root).read_text(encoding="utf-8"))
            except OSError:
                own = []
            if not own:
                name = Path(file).name.removesuffix(".tdl.yaml")
                free.append((name, "equipment", str(_resolve(file, root)), None))
                continue
            mounts = ()
        mounted.append((file, tuple(mounts)))
    return tuple(mounted), free


def fit_text(robot_path: Path, attachments: tuple, root: Path) -> str:
    """The robot with the attachments mounted, as one TDL file that can live anywhere.

    Each attachment is imported as ``att1``, ``att2`` and so on, placed with ``use``, and
    held by its mount statements from positions.yaml, where ``ATT`` names the attachment.
    The robot's own imports become absolute paths. This is what
    ``examples/fll/bioglow/handouts/make_handouts.py`` does to render a robot with its
    attachments.
    """
    # TDL statements such as "{insert: a.b, into: c.hole[6]}" aren't plain YAML, so the file
    # is edited as text: the imports block and the end of the connect block.
    lines = Path(robot_path).read_text(encoding="utf-8").splitlines()
    base = Path(robot_path).resolve().parent

    def block(key: str) -> tuple[int, int] | None:
        """(line of "key:", line after the block's last line), for a top-level key."""
        start = next((i for i, ln in enumerate(lines) if ln.rstrip() == f"{key}:"), None)
        if start is None:
            return None
        end = start + 1
        last = start + 1
        while end < len(lines) and (not lines[end].strip() or lines[end][:1] in " \t#-"):
            if lines[end].strip() and not lines[end].lstrip().startswith("#"):
                last = end + 1
            end += 1
        return start, last

    imp = block("imports")
    if imp is None:
        at = next((i for i, ln in enumerate(lines) if ln.startswith("parts:")), len(lines))
        lines[at:at] = ["imports:"]
        imp = (at, at + 1)
    for i in range(imp[0] + 1, imp[1]):
        m = re.match(r"^(\s+[\w.-]+):\s*(\S.*?)\s*$", lines[i])
        if m and not m.group(2).startswith("#"):
            p = Path(m.group(2).strip("'\""))
            lines[i] = f"{m.group(1)}: {(p if p.is_absolute() else base / p).as_posix()}"
    new_imports, statements = [], []
    for k, (file, mounts) in enumerate(attachments, 1):
        alias = f"att{k}"
        p = Path(file)
        p = (p if p.is_absolute() else Path(root) / p).resolve()
        # The attachment file's own mount (written by Put on robot in the Build tab) wins
        # over a mount saved with the start position or copied into a test, so the
        # Program, Match and Tests runs all use the attachment the way the student last
        # put it on. A file without one uses the start position's mount.
        from robotbench.studio.tdltext import mount_statements

        try:
            own = mount_statements(p.read_text(encoding="utf-8"))
        except OSError:
            own = []
        mounts = own or list(mounts)
        new_imports.append(f"  {alias}: {p.as_posix()}")
        statements.append(f"  - {{use: {alias}, as: {alias}}}")
        statements += [f"  - {re.sub(r'\bATT\b', alias, s)}" for s in mounts]
    lines[imp[0] + 1 : imp[0] + 1] = new_imports
    # A lift arm on the red front pins needs them pushed in first (``pushed_through``).
    lines = pushed_through("\n".join(lines), statements).split("\n")
    con = block("connect")
    if con is None:
        lines += ["connect:"] + statements
    else:
        lines[con[1] : con[1]] = statements
    return "\n".join(lines) + "\n"


def robot_with_attachments(robot_path: Path, attachments: tuple, root: Path) -> Path:
    """``fit_text`` written to the cache, named by its hash, for ``load_robot``."""
    import hashlib

    from robotbench.paths import cache_root

    text = fit_text(robot_path, attachments, root)
    h = hashlib.sha1(text.encode()).hexdigest()[:16]
    p = cache_root() / "studio-runs" / f"robot-{h}.tdl.yaml"
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding="utf-8")
    return p


def body_low(catalog, ldraw: str, m) -> float | None:
    """The lowest point of one part body, in glTF meters (+Y up), where ``m`` is the
    body's glTF matrix. None when the body has no mesh."""
    try:
        bb = np.array(catalog.meshes.get(ldraw).bbox, float)
    except Exception:
        return None
    corners = np.array([[x, y, z, 1.0] for x in bb[:, 0] for y in bb[:, 1] for z in bb[:, 2]])
    # m acts on glTF points, so the LDU corners go to glTF meters first.
    return float((m @ C4 @ corners.T)[1].min())


def lowest_point(asm, catalog, ids=None) -> float | None:
    """The lowest point of the placed parts (only those in ``ids`` when given), in glTF
    meters (+Y up), measured the way ``load_robot`` measures the robot's floor. None when
    no part has a mesh."""
    lowest = math.inf
    for inst in asm.placed():
        if inst.hidden or (ids is not None and inst.id not in ids):
            continue
        for body in inst.part.bodies:
            y = body_low(catalog, body.ldraw, gltf_matrix(inst.matrix @ body.matrix))
            if y is not None:
                lowest = min(lowest, y)
    return lowest if math.isfinite(lowest) else None


def load_robot(path: Path, catalog, meshes, attachments: tuple = (), root: Path | None = None):
    """The robot from its TDL file, with ``attachments`` (``attachment_key`` form) mounted.
    ``root`` is the project folder the attachment files are relative to. The assembly and
    mechanism come from the analyzed-model cache (``tdl.cache.load_analyzed``) when the
    robot and its attachment files haven't changed since the last load."""
    from robotbench.ldraw.colors import ColorTable, lookup
    from robotbench.studio.scene import PLACE_LOCK
    from robotbench.tdl.cache import load_analyzed

    root = root or Path(path).parent
    mounted, free = split_attachments(tuple(attachments), root)
    if mounted:
        path = robot_with_attachments(path, mounted, root)
    with PLACE_LOCK:
        asm, mech = load_analyzed(path, catalog, collisions=False)
    if mech is None:
        raise RuntimeError("The robot has no parts placed, so there's nothing to run.")
    table = ColorTable(catalog.library.ldconfig)
    instances = []
    lowest = math.inf
    lowest_own = math.inf  # the robot's own parts, not the attachments' (att1/, att2/ ...)
    for inst in asm.placed():
        if inst.hidden:
            continue
        for body in inst.part.bodies:
            color = inst.color
            if body.color is not None:
                color = lookup(table, body.color) or color
            world = inst.matrix @ body.matrix
            m = gltf_matrix(world)
            instances.append(
                {
                    "id": inst.id if body.name == "main" else f"{inst.id}.{body.name}",
                    "part": inst.part.name,
                    "mesh": meshes.register(body.ldraw, color) if meshes else "",
                    "group": mech.group_of.get((inst.id, body.name), 0),
                    "m": _flat(m),
                }
            )
            y = body_low(catalog, body.ldraw, m)
            if y is None:  # a part with no mesh adds nothing to the floor height
                continue
            lowest = min(lowest, y)
            if not re.match(r"att\d+/", str(inst.id)):
                lowest_own = min(lowest_own, y)
    problems = sum(d.severity == "error" for d in asm.diagnostics)
    floor = 0.0 if not math.isfinite(lowest) else lowest
    below = 0.0
    if mounted and math.isfinite(lowest_own) and math.isfinite(lowest):
        below = max(0.0, (lowest_own - lowest) * 1000.0)
    extras = []
    for name, kind, file, piece in free:
        on = ""
        if piece is not None:
            on = piece.on or resting_part(asm, catalog, file)
        extras.append(Extra(name, kind, file, on))
    return Robot(
        asm,
        mech,
        instances,
        floor,
        problems,
        tuple(attachments),
        hangs_below_mm=below,
        extras=tuple(extras),
    )


def part_box(catalog, inst) -> np.ndarray | None:
    """The placed part's box in its model's LDraw axes (LDU), as [min xyz, max xyz]."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for body in inst.part.bodies:
        try:
            bb = np.array(catalog.meshes.get(body.ldraw).bbox, float)
        except Exception:
            continue
        corners = np.array([[x, y, z, 1.0] for x in bb[:, 0] for y in bb[:, 1] for z in bb[:, 2]])
        w = (inst.matrix @ body.matrix @ corners.T)[:3]
        lo, hi = np.minimum(lo, w.min(1)), np.maximum(hi, w.max(1))
    return np.array([lo, hi]) if np.isfinite(lo).all() else None


def resting_part(robot_asm, catalog, piece_file: str) -> str:
    """The id of the robot part a team piece rests on at the start: of the parts under the
    piece's footprint whose top is no more than 1 mm above the piece's bottom, the highest.
    "" when no part is under it, and the piece then follows the robot's main body."""
    from robotbench.studio.scene import PLACE_LOCK
    from robotbench.tdl.cache import load_analyzed

    with PLACE_LOCK:
        pasm, _ = load_analyzed(Path(piece_file), catalog, collisions=False)
    boxes = [b for i in pasm.placed() if not i.hidden and (b := part_box(catalog, i)) is not None]
    if not boxes:
        return ""
    lo = np.min([b[0] for b in boxes], axis=0)
    hi = np.max([b[1] for b in boxes], axis=0)
    bottom = hi[1]  # LDraw -y is up, so the piece's bottom is its largest y
    best, best_gap = "", math.inf
    for inst in robot_asm.placed():
        if inst.hidden:
            continue
        b = part_box(catalog, inst)
        if b is None:
            continue
        if b[1][0] <= lo[0] or b[0][0] >= hi[0] or b[1][2] <= lo[2] or b[0][2] >= hi[2]:
            continue
        gap = b[0][1] - bottom  # the part's top below the piece's bottom, in LDU
        if gap >= -2.5 and gap < best_gap:
            best, best_gap = str(inst.id), gap
    return best


# Where the free bodies of a field wait for a run that carries them: west of the mat's left
# wall, one every 400 mm from 200 mm north of the bottom wall.
PARK_WEST_MM = 400.0
PARK_FIRST_MM = 200.0
PARK_STEP_MM = 400.0


def extras_union(*groups) -> tuple:
    """The ``Extra`` items of every group, each once, in a fixed order."""
    out = {}
    for group in groups:
        for e in group or ():
            out.setdefault(e.name, e)
    return tuple(out[k] for k in sorted(out))


def position_extras(root: Path, positions: list[dict]) -> tuple:
    """The equipment and team pieces of every start position, as ``Extra`` items without
    the part each rests on: enough to build a field that has them all."""
    out = []
    for pos in positions or []:
        key = attachment_key(pos.get("attachments"), pos.get("pieces"))
        for name, kind, file, _piece in split_attachments(key, root)[1]:
            out.append(Extra(name, kind, file))
    return extras_union(out)


def line_mat_path() -> Path:
    from robotbench.paths import cache_root
    from robotbench.physics.world import line_mat

    p = cache_root() / "studio-mats" / "line-oval.png"
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        line_mat(p, LINE_MAT_MM, LINE_MM)
    return p


class FieldSim:
    """A ``physics.field.FieldWorld`` for live runs: the robot with its attachments on the
    project's field. Building one takes 30 to 60 s for BIOGLOW, so the Program tab keeps it
    and ``RunWorld`` resets it before each run.

    It also works out what the page needs to move the field's mission models: one entry
    per rigid body ("field group") of every model, and the transform from the pose the
    page drew the model at (``studio.field.field_matrix`` of the model's ``at``) to the
    body's pose now.
    """

    def __init__(self, robot: Robot, environment, mat=None, extras=()):
        from robotbench.physics.world import IDEAL
        from robotbench.studio.field import field_matrix
        from robotbench.studio.scene import PLACE_LOCK

        self.robot = robot
        # Every free body any run on this field can carry: the robot's own and ``extras``,
        # the ones of the project's other start positions. Each waits off the mat, west of
        # the left wall, until a run that carries it puts it next to the robot.
        self.extras = extras_union(robot.extras, extras)
        equipment, pieces = {}, {}
        x0, y0 = environment.walls_mm[0], environment.walls_mm[1]
        for k, e in enumerate(self.extras):
            park = (x0 - PARK_WEST_MM, y0 + PARK_FIRST_MM + PARK_STEP_MM * k, 0.0)
            if e.kind == "team-piece":
                pieces[e.name.removeprefix("piece:")] = (e.file, park)
            else:
                equipment[e.name] = (e.file, park)
        self.environment = environment  # physics.field_env.FieldEnvironment
        # The docks and variant every Program run resets to. A match resets with its own
        # and leaves these alone, so the next Program run puts the project's back.
        self.docks: dict | None = None
        self.variant: str | None = None
        # The physics folder may have no mat image while the project's field does.
        own_mat = mat if environment.mat_image is None else None
        t0 = time.perf_counter()
        with PLACE_LOCK:
            self.world = _fast_world_class(field=True)(
                robot.mech,
                environment,
                realism=IDEAL,
                mat=own_mat,
                equipment=equipment or None,
                team_pieces=pieces or None,
            )
        self.build_seconds = time.perf_counter() - t0
        self.world.forget_poses()
        # "M07 Humongous Fungus" for each model entry, for the event lines.
        self.labels = {m.id: model_label(m) for m in environment.env.models}
        slots = {s.id: s.name for s in getattr(environment.env, "team_pieces", None) or []}
        for e in self.extras:
            self.labels[e.name] = extra_label(e, slots)
        # Field groups: (owner index, owner name, group, MuJoCo body id), and per owner the
        # inverse of the matrix the page drew it with.
        self.groups: list[tuple[int, str, int, int]] = []
        self.owners: list[dict] = []
        for oi, o in enumerate(self.world.field_models(), 1):
            counts: dict[int, int] = {}
            parts: dict[str, int] = {}
            for inst in o.asm.placed():
                if inst.hidden:
                    continue
                for body in inst.part.bodies:
                    g = o.mech.group_of.get((inst.id, body.name), o.mech.ground)
                    bid = inst.id if body.name == "main" else f"{inst.id}.{body.name}"
                    parts[bid] = g
                    counts[g] = counts.get(g, 0) + 1
            first = len(self.groups)
            index = {}
            for g, b in sorted(o.bodies.items()):
                index[g] = len(self.groups)
                self.groups.append((oi, o.name, g, b))
            main = max(counts, key=counts.get) if counts else o.mech.ground
            self.owners.append(
                {
                    "model": o.name,
                    "first": first,
                    "end": len(self.groups),
                    "main": index.get(main, first),
                    "parts": {
                        bid: index[g] for bid, g in parts.items() if g != main and g in index
                    },
                    "drawn_inv": np.linalg.inv(field_matrix(list(o.at))),
                }
            )
        self._drawn_inv = np.array(
            [self.owners[oi - 1]["drawn_inv"] for oi, *_ in self.groups]
        ).reshape(-1, 4, 4)
        # For each field group, the main group of its model, and the main groups.
        self._main_of = np.array([self.owners[oi - 1]["main"] for oi, *_ in self.groups], int)
        self._mains = np.array([o["main"] for o in self.owners], int)

    def use_robot(self, robot: Robot, pose: tuple[float, float, float] | None = None) -> None:
        """Put another robot (other attachments) on the field without building it again.
        The field keeps its state (``FieldWorld.place_robot`` with attachments)."""
        from robotbench.studio.scene import PLACE_LOCK

        w = self.world
        if robot is self.robot and pose is None:
            return
        pose = pose or getattr(w, "start", None) or (0.0, 0.0, 0.0)
        with PLACE_LOCK:
            w.place_robot(pose, attachments=None if robot is self.robot else robot.mech)
        w.forget_poses()
        self.robot = robot

    def has_extras(self, extras) -> bool:
        """Whether every one of these free bodies is on this field."""
        have = {(e.name, e.file) for e in self.extras}
        return all((e.name, e.file) in have for e in extras)

    def place_extras(self, robot: Robot | None = None) -> None:
        """Put the robot's equipment and team pieces where they stand against it now, at
        rest, as their start poses. A file uses the robot file's axes, so its origin goes
        where the robot file's origin is now, turned with the robot part it follows. A
        piece of equipment is set down on the mat there. A team piece keeps its height,
        0.2 mm above the part it rests on, so it starts resting on the attachment."""
        import mujoco

        from robotbench.physics.world import LDU, TO_MJ

        robot = robot or self.robot
        if not robot.extras:
            return
        w = self.world
        w.forget_poses()
        poses = np.array(w.poses)
        c = np.eye(4)
        c[:3, :3] = TO_MJ * LDU
        ci = np.linalg.inv(c)
        owners = {o.name: o for o in w.field_models()}
        for e in robot.extras:
            o = owners.get(e.name)
            if o is None:
                raise RuntimeError(f"{e.name} isn't on the field. Build the field again.")
            g = robot.mech.group_of.get((e.on, "main"), robot.mech.ground) if e.on else None
            if g is None:
                g = robot.mech.ground
            # The file's origin frame in MuJoCo world axes: poses[g] maps the robot as built
            # (LDraw, LDU) to where that body is now.
            t = c @ poses[g] @ ci
            yaw = math.degrees(math.atan2(t[1, 0], t[0, 0]))
            w.move_body(e.name, (t[0, 3] * 1000.0, t[1, 3] * 1000.0, yaw))
            if e.kind != "team-piece":
                continue
            m, d = w.model, w.data
            j = m.joint(f"{o.prefix}root").id
            qa, da = int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j])
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, np.ascontiguousarray(t[:3, :3]).ravel())
            d.qpos[qa : qa + 3] = t[:3, 3] + [0.0, 0.0, 0.0002]
            d.qpos[qa + 3 : qa + 7] = quat
            d.qvel[da : da + 6] = 0.0
            mujoco.mj_forward(m, d)
            for b in o.bodies.values():
                w.start_xpos[b] = d.xpos[b]
                w.start_xmat[b] = d.xmat[b]
        w.forget_poses()

    def robot_center(self) -> np.ndarray:
        """The robot's footprint middle as built, in MuJoCo meters: FieldWorld puts it at
        the (x, y) of a pose."""
        return self.world.robot_center()

    def pose_for(self, start: Start) -> tuple[float, float, float]:
        """The FieldWorld pose (footprint middle, heading) for a ``Start``, which moves the
        robot's model origin."""
        return self.world.origin_pose(start.x, start.y, start.heading)

    def field_message(self) -> dict:
        """What the page needs to map its field instances to field groups."""
        return {
            "models": [
                {"model": o["model"], "main": o["main"], "parts": o["parts"]} for o in self.owners
            ],
            "groups": len(self.groups),
        }

    def field_poses(self) -> np.ndarray:
        """For each field group, the glTF transform from the drawn pose to the pose now.
        ``FieldWorld.field_bodies`` lists the groups in the order of ``self.groups``."""
        return C4 @ self.world.field_body_poses() @ self._drawn_inv @ C4_INV

    def frame_entries(self) -> tuple[dict, dict]:
        """``f`` (model index -> matrix for every body of the model) and ``fg`` (field group
        -> matrix, for bodies that moved apart from their model's main body), leaving out
        the ones still where the page drew them."""
        if not len(self.groups):
            return {}, {}
        poses = self.field_poses()
        flat = np.round(poses.transpose(0, 2, 1).reshape(len(poses), 16), 5)
        eye = np.eye(4).T.ravel()
        moved = np.abs(flat[self._mains] - eye).max(axis=1) > 2e-5
        apart = np.abs(flat - flat[self._main_of]).max(axis=1) > 2e-5
        f = {str(k): flat[self._mains[k]].tolist() for k in np.flatnonzero(moved)}
        fg = {str(g): flat[g].tolist() for g in np.flatnonzero(apart)}
        return f, fg

    def event_line(self, e, ports: dict | None = None, t0: float = 0.0) -> str | None:
        """A FieldWorld event as a short line for the score box and Output
        (``event_line``). The robot touching its own equipment or team piece gives no
        line: it pushes the one and carries the other."""
        extras = getattr(self, "extras", ())  # a stand-in FieldSim may have none
        if extras:
            get = e.get if isinstance(e, dict) else lambda k, d=None: getattr(e, k, d)
            if str(get("kind", "contact")) in ("contact", "stuck", "snag"):
                what = get("model") or get("hit")
                if not what:
                    bodies = [str(b) for b in get("bodies", ()) or ()]
                    what = next((b for b in bodies if not b.startswith("robot")), "")
                if re.split(r"[./]", str(what or ""))[0] in {x.name for x in extras}:
                    return None
        return event_line(e, self.labels, ports, t0)


def extra_label(e: Extra, slots: dict[str, str] | None = None) -> str:
    """How an event line names a piece of equipment ("the M03 flip the rock attachment")
    or a team piece ("your keystone species")."""
    if e.kind == "team-piece":
        slot = e.name.removeprefix("piece:")
        name = (slots or {}).get(slot) or slot.replace("-", " ")
        return f"your {name[:1].lower() + name[1:]}"
    words = Path(e.file).name.removesuffix(".tdl.yaml").replace("-", " ").replace("_", " ")
    words = re.sub(r"^m(\d+)\b", lambda m: f"M{m.group(1)}", words)
    return f"the {words} attachment"


def model_label(model, name: str | None = None) -> str:
    """How an event line names a field model: "M07 Humongous Fungus" for a mission model,
    "the mine dock" for a model whose name has no mission number."""
    text = str(name or getattr(model, "name", "") or getattr(model, "id", ""))
    if re.match(r"M\d", text):
        return text
    return "the " + text[:1].lower() + text[1:] if text else ""


EVENT_KINDS = ("contact", "stuck", "tip", "tipped", "wheel-lift", "snag", "release", "latch")


def event_parts(e, labels: dict[str, str], t0: float = 0.0) -> dict:
    """A FieldWorld event's kind, its time from the run's start (``t0`` is the field time
    the run started at) and the label of what it touched, such as "M07 Humongous Fungus",
    "the wall", or "" for the mat."""
    get = e.get if isinstance(e, dict) else lambda k, d=None: getattr(e, k, d)
    kind = str(get("kind", "contact"))
    t = max(0.0, float(get("time_s", get("time", 0.0)) or 0.0) - t0)
    what = get("model") or get("hit")
    if not what and kind in ("release", "latch"):
        what = get("key") or get("joint")
    if not what:
        bodies = [str(b) for b in get("bodies", ()) or () if not str(b).startswith("robot")]
        what = bodies[0] if bodies else ""
    what = re.split(r"[./]", str(what))[0] if what else ""
    if what in ("", "field", "mat"):
        label = ""
    elif what.startswith("wall"):
        label = "the wall"
    else:
        label = labels.get(what) or labels.get(what.lower()) or what
    out = {"kind": "tip" if kind == "tipped" else kind, "t": t, "label": label}
    if kind == "contact":
        end = get("end_s")
        out["end"] = round(max(t, float(end) - t0), 3) if end is not None else t
        out["part"] = str(get("robot_part") or "")
        if what.startswith("wall"):
            out["wall"] = what
    return out


# Which wall a wall contact names, as the launch area numbers say it.
WALL_NAMES = {
    "wall_bottom": "the bottom wall",
    "wall_top": "the top wall",
    "wall_left": "the left wall",
    "wall_right": "the right wall",
}
SLIDE_MIN_MM = 20.0  # the robot moved this far along the wall while it touched it
HIT_MIN_MM = 15.0  # a wall contact is a hit when the robot drove this far toward the wall
SLIDE_GAP_S = 0.5  # wall contacts closer than this make one slide
SLIDE_PAD_S = 0.25  # the robot's move is measured this long before and after a contact


def _robot_xy(frames: list[dict], t: float) -> tuple[float, float] | None:
    """The robot's place on the mat (mm) in the frame at or before ``t``: the first rigid
    body's origin, which is enough to tell how far it moved."""
    best = None
    for f in frames:
        if f["t"] > t + 1e-6:
            break
        best = f
    if best is None and frames:
        best = frames[0]
    if best is None or not best.get("g"):
        return None
    g = best["g"][0]
    return float(g[12]) * 1000.0, -float(g[14]) * 1000.0


def _nearest_wall(xy: tuple[float, float] | None, walls_mm) -> str | None:
    """The wall nearest the robot, from the inside edges of the walls (x0, y0, x1, y1 mm)."""
    if xy is None or not walls_mm:
        return None
    x0, y0, x1, y1 = (float(v) for v in walls_mm)
    gaps = {
        "wall_bottom": xy[1] - y0,
        "wall_top": y1 - xy[1],
        "wall_left": xy[0] - x0,
        "wall_right": x1 - xy[0],
    }
    return min(gaps, key=gaps.get)


def sort_walls(
    log: list[dict], frames: list[dict], attachment: str = "The attachment", walls_mm=None
) -> list[dict]:
    """The event log with its wall contacts sorted out. Only a contact made while the robot
    drove toward the wall (``HIT_MIN_MM`` or more) is a hit. Every other wall contact is
    the robot or an attachment resting on or sliding along the wall, which the M01 push bar
    is built to do. Those of the same part on the same wall, less than ``SLIDE_GAP_S``
    apart, become one ``slide`` item, "The push bar slid along the bottom wall from 0.4 to
    5.8 s.", which is never a cause in "What went wrong". A robot that stops against a wall
    is reported by FieldWorld's stuck event."""
    out: list[dict] = []
    slides: list[dict] = []
    for e in log:
        if e.get("kind") != "contact" or not e.get("wall"):
            out.append(e)
            continue
        # How far the robot moved around the contact. A wall contact comes and goes many
        # times a second as a bar slides, so the window reaches a little past each end.
        a = _robot_xy(frames, e["t"] - SLIDE_PAD_S)
        b = _robot_xy(frames, e.get("end", e["t"]) + SLIDE_PAD_S)
        # FieldWorld names every wall "wall", so the side is the one nearest the robot.
        side = e["wall"] if e["wall"] in WALL_NAMES else _nearest_wall(a, walls_mm)
        wall = WALL_NAMES.get(side or "", "the wall")
        toward = along = 0.0
        if a is not None and b is not None:
            dx, dy = b[0] - a[0], b[1] - a[1]
            toward, along = {
                "wall_bottom": (-dy, abs(dx)),
                "wall_top": (dy, abs(dx)),
                "wall_left": (-dx, abs(dy)),
                "wall_right": (dx, abs(dy)),
            }.get(side or "", (0.0, math.hypot(dx, dy)))
        if toward >= HIT_MIN_MM and toward > along:
            line = str(e.get("line") or "").replace("the wall", wall)
            out.append({**e, "label": wall, "line": line})
            continue
        who = attachment if re.match(r"att\d*[./]", e.get("part") or "") else "The robot"
        slides.append(
            {"who": who, "wall": wall, "t": e["t"], "end": e.get("end", e["t"]), "along": along}
        )
    merged: list[dict] = []
    for s in sorted(slides, key=lambda x: x["t"]):
        last = next((m for m in reversed(merged) if m["who"] == s["who"] and m["wall"] == s["wall"]), None)
        if last is not None and s["t"] - last["end"] < SLIDE_GAP_S:
            last["end"] = max(last["end"], s["end"])
            last["along"] = max(last["along"], s["along"])
        else:
            merged.append(dict(s))
    for m in merged:
        long = m["end"] - m["t"] >= 0.15
        if m["along"] >= SLIDE_MIN_MM and long:
            line = f"{m['who']} slid along {m['wall']} from {m['t']:.1f} to {m['end']:.1f} s."
        elif long:
            line = f"{m['who']} touched {m['wall']} from {m['t']:.1f} to {m['end']:.1f} s."
        else:
            line = f"{m['who']} touched {m['wall']} at {m['t']:.1f} s."
        out.append({"kind": "slide", "t": round(m["t"], 2), "label": m["wall"], "line": line})
    out.sort(key=lambda x: float(x.get("t") or 0.0))
    return out


# Event kinds that repeat during a run and are grouped into one line, such as "Hit M01 Drone
# Survey 14 times, 1.3 to 6.4 s". The other kinds happen once or name a moment of their own.
GROUPED_KINDS = ("contact", "wheel-lift", "snag")


def group_events(log: list[dict]) -> list[list]:
    """The run's event lines with each repeated hit once, in the order they first happened.

    ``log`` holds ``{t, kind, label, line}`` items (``LiveRun.event_log``). Repeats of a
    contact, a wheel lift or a snag with the same words become one line with the count and
    the first and last time, such as "Hit M01 Drone Survey 14 times, 1.3 to 6.4 s". Returns
    ``[t, line]`` pairs sorted by the first time."""
    groups: dict[tuple, list[dict]] = {}
    order: list[tuple] = []
    for e in log:
        head = re.sub(r" (at|from) [\d.]+ s$", "", str(e.get("line") or ""))
        key = (e.get("kind"), head) if e.get("kind") in GROUPED_KINDS else ("one", len(order))
        if key not in groups:
            groups[key] = []
            order.append(key)
        groups[key].append(e)
    out = []
    for key in order:
        items = sorted(groups[key], key=lambda x: float(x.get("t") or 0.0))
        first = items[0]
        t0, t1 = float(first.get("t") or 0.0), float(items[-1].get("t") or 0.0)
        if len(items) == 1:
            out.append([round(t0, 2), first["line"]])
            continue
        head = key[1].replace("Started touching", "Touched", 1)
        out.append([round(t0, 2), f"{head} {len(items)} times, {t0:.1f} to {t1:.1f} s"])
    out.sort(key=lambda x: x[0])
    return out


def event_line(e, labels: dict[str, str], ports: dict | None = None, t0: float = 0.0) -> str | None:
    """A FieldWorld event (a dict, or a ``FieldEvent``) as a short line, such as "Hit M07
    Humongous Fungus at 12.4 s", "Stuck against the wall from 18.0 s", "Tipped over at
    9.1 s" or "M03 Flip the Rock came loose at 6.2 s". ``labels`` maps model ids to
    ``model_label`` names, and ``ports`` maps motor part ids to hub ports. ``t0`` is the
    field time the run started at, which the line's time counts from. Condition and home
    events give None."""
    get = e.get if isinstance(e, dict) else lambda k, d=None: getattr(e, k, d)
    kind = str(get("kind", "contact"))
    if kind not in EVENT_KINDS:
        return None
    p = event_parts(e, labels, t0)
    t, label = p["t"], p["label"]
    if kind == "contact":
        if t < 0.05:
            # Touching from the start, such as a robot placed against the wall.
            return f"Started touching {label or 'a mission model'}"
        return f"Hit {label or 'a mission model'} at {t:.1f} s"
    if kind == "stuck":
        return f"Stuck against {label} from {t:.1f} s" if label else f"Stuck from {t:.1f} s"
    if kind in ("tip", "tipped"):
        return f"Tipped over at {t:.1f} s"
    if kind == "wheel-lift":
        return f"A wheel came off the mat at {t:.1f} s"
    if kind == "snag":
        motor = get("motor") or ""
        port = (ports or {}).get(motor)
        who = f"Motor {port}" if port else "A motor"
        if label and label != "the wall":
            return f"{who} caught on {label} at {t:.1f} s"
        return f"{who} held back at {t:.1f} s"
    if kind == "release":
        return f"{label[:1].upper() + label[1:] or 'A model'} came loose at {t:.1f} s"
    if kind == "latch":
        return f"{label[:1].upper() + label[1:] or 'A model'} latch opened at {t:.1f} s"
    return None


class RunWorld:
    """The world a run steps: MuJoCo or the kinematic model, behind one interface.

    ``hub_world`` is what ``VirtualHub`` steps. ``poses()`` gives one pose per rigid body in
    LDraw axes with the start move included, the same frame ``MujocoWorld.poses`` uses.

    With a ``FieldSim`` and physics on, the hub world is its FieldWorld: it's reset with
    ``seed`` and the run's random changes, and the robot is set down at the start.
    """

    def __init__(
        self,
        robot: Robot,
        settings: Settings,
        start: Start,
        field_mat=None,
        field: FieldSim | None = None,
        seed: int = 0,
    ):
        from robotbench.physics.world import IDEAL, Environment, Mat, Realism

        self.robot = robot
        self.start = start
        self.environment = None
        self.dynamic = settings.physics
        self.field = field if settings.physics else None
        self.seed = int(seed)
        self.drawn: dict | None = None
        self.events: list = []  # FieldWorld events of the whole run, for the scoring
        self.event_t0 = 0.0  # the field time the run starts at
        if self.field is not None:
            w = self.field.world
            changes = field_changes(settings.random_changes)
            if w.env.mat is None and field_mat is not None:
                w.set_mat(field_mat)
            self.drawn = w.reset(
                self.seed,
                changes,
                start=self.field.pose_for(start),
                docks=self.field.docks,
                variant=self.field.variant,
            )
            self.field.place_extras(robot)
            w.forget_poses()  # the reset moved every body at the same data.time
            w.events()  # nothing from before the run
            self.hub_world = w
            self.environment = w.env
            self._extra = np.eye(4)
        elif settings.physics:
            from robotbench.studio.scene import PLACE_LOCK

            mat = None
            if settings.mat == "line-oval":
                mat = Mat.load(line_mat_path(), LINE_MAT_MM)
            elif settings.mat == "field":
                mat = field_mat
            self.environment = Environment(mat)
            realism = Realism() if settings.random_changes else IDEAL
            with PLACE_LOCK:
                self.hub_world = _fast_world_class()(
                    robot.mech, free=True, environment=self.environment, realism=realism
                )
            self._move_mujoco(start)
            self.hub_world.forget_poses()
            self._extra = np.eye(4)
        else:
            from robotbench.solve.kinematics import KinematicWorld

            self.hub_world = KinematicWorld(robot.mech)
            lift = np.eye(4)
            lift[1, 3] = -robot.floor_y / C4[1, 1]  # glTF y up is LDraw -y
            self._extra = start.ldraw() @ lift

    def _move_mujoco(self, start: Start) -> None:
        import mujoco

        w = self.hub_world
        d, m = w.data, w.model
        s = start.mj()
        d.qpos[0:3] = s[:3, :3] @ d.qpos[0:3] + s[:3, 3]
        a = math.radians(start.heading)
        qh = np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)])
        q = np.array(d.qpos[3:7])
        d.qpos[3:7] = _quat_mul(qh, q)
        mujoco.mj_forward(m, d)

    def field_state(self):
        """The field state for scoring when the hub world is a ``physics.field.FieldWorld``,
        or None, which makes ``scoring.score_run`` score the field as set up."""
        get = getattr(self.hub_world, "field_state", None)
        return get() if callable(get) else None

    def take_events(self, flush: bool = False) -> list:
        """FieldWorld's events since the last call. They're also kept for the scoring,
        because ``FieldWorld.events`` gives each event once. ``flush`` logs the contacts
        still going on, for the end of a run."""
        if getattr(self, "field", None) is None:
            return []
        new = self.field.world.events(flush=flush)
        self.events += new
        return new

    def field_events(self) -> list:
        """Every event of the run as ``FieldEvent`` items, for ``scoring.score_run``."""
        if getattr(self, "field", None) is None:  # also a RunWorld made without __init__
            get = getattr(self.hub_world, "field_events", None)
            return get() if callable(get) else []
        from robotbench.physics.fieldstate import field_events

        self.take_events()
        return field_events(self.events)

    def raw_poses(self) -> np.ndarray:
        """Body poses as the hub world gives them, for the .glb."""
        return np.array(self.hub_world.poses)

    def poses(self, raw: np.ndarray | None = None) -> np.ndarray:
        p = self.raw_poses() if raw is None else raw
        return self._extra @ p

    def tilt_deg(self, poses: np.ndarray) -> float:
        """How far the hub's up direction has turned from vertical, in degrees."""
        if not self.dynamic or self._hub_group is None:
            return 0.0
        up = poses[self._hub_group][:3, :3] @ np.array([0.0, -1.0, 0.0])
        return math.degrees(math.acos(max(-1.0, min(1.0, -float(up[1])))))

    @property
    def _hub_group(self) -> int | None:
        mech = self.robot.mech
        for iid, inst in mech.asm.instances.items():
            if inst.part.kind == "hub" and (iid, "main") in mech.group_of:
                return mech.group_of[(iid, "main")]
        return None


_FAST_WORLD: dict = {}


def _fast_world_class(field: bool = False):
    """``MujocoWorld``, or ``FieldWorld`` with ``field``, with its robot's body poses
    computed once per physics step and with numpy on all bodies at once. The hub, the
    sensors and the frame recording each ask for the poses, and ``MujocoWorld.poses``
    inverts one matrix per body on every call."""
    if field in _FAST_WORLD:
        return _FAST_WORLD[field]
    from robotbench.physics.world import LDU, TO_MJ, MujocoWorld

    if field:
        from robotbench.physics.field import FieldWorld as base
    else:
        base = MujocoWorld

    class FastPosesWorld(base):
        def forget_poses(self) -> None:
            self._pose_key = None
            ids = [self.body_id(g) for g in range(self.n)]
            self._ids = np.array(ids)
            c = np.eye(4)
            c[:3, :3] = TO_MJ * LDU
            self._c, self._ci = c, np.linalg.inv(c)
            self._x0_inv = np.linalg.inv(self._x0)

        def _poses_mj(self) -> np.ndarray:
            ids = getattr(self, "_ids", None)
            if ids is None:
                return super()._poses_mj()
            out = np.zeros((self.n, 4, 4))
            out[:, :3, :3] = self.data.xmat[ids].reshape(-1, 3, 3)
            out[:, :3, 3] = self.data.xpos[ids]
            out[:, 3, 3] = 1.0
            return out

        @property
        def poses(self) -> np.ndarray:
            if getattr(self, "_ids", None) is None:
                return MujocoWorld.poses.fget(self)
            key = float(self.data.time)
            if self._pose_key != key:
                self._pose_cache = self._ci @ self._poses_mj() @ self._x0_inv @ self._c
                self._pose_key = key
            return self._pose_cache

    _FAST_WORLD[field] = FastPosesWorld
    return FastPosesWorld


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def _flat(m: np.ndarray, nd: int = 6) -> list[float]:
    return [round(float(v), nd) for v in m.T.ravel()]


def line_start(robot: Robot, port: str | None = None) -> Start:
    """A start on the line oval: the color sensor's floor point on the inner edge of the
    oval's left side, 150 mm above the middle, facing down the side, as in
    ``physics.linefollow.run``."""
    from types import SimpleNamespace

    from robotbench.physics.linefollow import _forward
    from robotbench.physics.world import LDU, TO_MJ

    asm = robot.asm
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    sensor = None
    for p, iid in ports.items():
        inst = asm.instances.get(str(iid))
        if inst is not None and inst.part.name == "spike-color-sensor" and (port in (None, p)):
            sensor = inst
            break
    fwd = _forward(SimpleNamespace(asm=asm))
    heading = math.degrees(math.atan2(-1.0, 0.0) - math.atan2(fwd[1], fwd[0]))
    if sensor is None:
        point = np.zeros(2)
    else:
        bb = asm.catalog.meshes.get(sensor.part.bodies[0].ldraw).bbox
        face = np.array([(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, bb[0][2]])
        m = sensor.matrix @ sensor.part.body("main").matrix
        point = (TO_MJ @ (m[:3, :3] @ face + m[:3, 3]) * LDU)[:2]
    a = math.radians(heading)
    r = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    inner = -(LINE_MAT_MM[0] / 2 - 150 - LINE_MM) / 1000
    t = np.array([inner, 0.15]) - r @ point
    return Start(
        float(round(t[0] * 1000, 1)), float(round(t[1] * 1000, 1)), float(round(heading, 2))
    )


# --- controls shared between the server and the run's thread --------------------------------


class Control:
    def __init__(self, speed: float):
        self.cond = threading.Condition()
        self.paused = False
        self.stop = False
        self.stop_at: float | None = None
        self.stop_time = 0.0
        self.step_ticks = 0
        self.step_block = False
        self.played = 0.0
        self.speed = speed
        self.waiting = False  # the run's thread is blocked between ticks
        self.throttled = False  # the run reached its lead since the server last looked
        self.rate = 0.0  # simulated seconds per wall second, set by the run

    @property
    def lead(self) -> float:
        fast = self.rate >= 1.1 * max(self.speed, 1e-9)
        return (LEAD_FAST if fast else LEAD_SLOW) * max(1.0, self.speed)

    def allowed(self, t: float) -> bool:
        if self.step_ticks > 0 or self.step_block:
            return True
        if self.paused:
            return False
        if self.speed <= 0:
            return True
        if t >= self.played + self.lead:
            self.throttled = True
            return False
        return True

    def take_throttled(self) -> bool:
        with self.cond:
            was, self.throttled = self.throttled, False
            return was or self.waiting

    def before_tick(self, t: float) -> None:
        with self.cond:
            self.waiting = True
            try:
                while not self.stop and not self.allowed(t):
                    self.cond.wait(0.1)
            finally:
                self.waiting = False
            if self.stop:
                raise RunStopped
            if self.step_ticks > 0:
                self.step_ticks -= 1

    def update(self, **kw) -> None:
        with self.cond:
            for k, v in kw.items():
                setattr(self, k, v)
            self.cond.notify_all()


# --- the run -----------------------------------------------------------------------------------


@dataclass
class Program:
    name: str
    kind: str  # python or blocks
    text: str = ""
    workspace: dict | None = None


@dataclass
class Result:
    reason: str = ""  # finished, time-limit, stopped, error, no-wait
    message: str = ""
    line: int | None = None
    block: str | None = None
    traceback: str = ""
    seconds: float = 0.0
    wall: float = 0.0


@dataclass
class LiveRun:
    robot: Robot
    program: Program
    settings: Settings
    start: Start
    run_id: int = 0
    frames: list[dict] = field(default_factory=list)
    poses: list[np.ndarray] = field(default_factory=list)  # LDraw, per frame, for the .glb
    result: Result | None = None
    started_wall: float = 0.0
    sim_wall: float = 0.0  # wall seconds spent running, not waiting, for the speed
    state: str = "preparing"  # preparing, running, done
    # The environment's name and the run's score, set by the Program tab after the run ends.
    environment: str | None = None
    score: dict | None = None
    # The environment's mat as a physics.world.Mat, used when settings.mat is "field".
    field_mat: object = None
    # The FieldSim for a project with an environment, used when physics is on, or a
    # function that gets it, called in the run's thread because a build takes a minute.
    field_sim: FieldSim | None = None
    field_source: object = None
    preparing: str = ""  # what the run is waiting for while it prepares
    # What the Program tab knows about the run that the run itself doesn't: the start
    # position's name, its attachments and where it stands in the launch area. It goes in
    # run_started and result.json, so "What changed" can compare two runs.
    meta: dict = field(default_factory=dict)
    # The causes "What went wrong" found after the run (``preview.went_wrong``).
    went_wrong: list = field(default_factory=list)

    def __post_init__(self):
        self.ctl = Control(self.settings.speed)
        self.lock = threading.Lock()
        self.hub = None
        self.world: RunWorld | None = None
        self.thread: threading.Thread | None = None
        # Every FieldWorld event line of the run with its kind, time and model label, for
        # the grouped list in Output and for "What went wrong".
        self.event_log: list[dict] = []
        self._goals: dict[str, tuple[int, float]] = {}  # port -> (command token, goal angle)
        self._out: list[list] = []
        self._pending_events: list = []  # events taken at the end of the run, for _frame
        self._seen_lines: set[str] = set()  # contact and wheel-lift lines already shown
        self._events_seen = 0
        self._last_light = None
        self._last_tick_wall = 0.0
        self._in_tick = False
        self._next_frame = 0.0
        self._blocks: list[str] = []
        self._step_from: list[str] | None = None
        self.interp = None
        self.tipped_at: float | None = None
        self.buttons: set[str] = set()
        seed = self.settings.seed
        self.seed = int(seed) if seed is not None else int(np.random.default_rng().integers(2**31))

    # control from the server -------------------------------------------------------------

    def begin(self) -> None:
        self.started_wall = time.perf_counter()
        self.thread = threading.Thread(
            target=self._main, name=f"live-run-{self.run_id}", daemon=True
        )
        self.thread.start()
        threading.Thread(target=self._watchdog, name="live-run-watchdog", daemon=True).start()

    def pause(self) -> None:
        self.ctl.update(paused=True)

    def resume(self) -> None:
        self.ctl.update(paused=False, step_ticks=0, step_block=False)

    def step(self, until_block: bool = False) -> None:
        if until_block:
            self._step_from = list(self._blocks)
            self.ctl.update(paused=True, step_block=True)
        else:
            self.ctl.update(paused=True, step_ticks=self.ctl.step_ticks + 1)

    def stop(self, at: float | None = None) -> None:
        self.ctl.update(stop=True, stop_at=at, stop_time=time.perf_counter())

    def played(self, t: float) -> None:
        self.ctl.update(played=float(t))

    def set_speed(self, speed: float) -> None:
        self.ctl.update(speed=float(speed))

    def press_button(self, name: str, down: bool) -> None:
        if down:
            self.buttons.add(name)
        else:
            self.buttons.discard(name)
        if self.hub is not None:
            self.hub.buttons = set(self.buttons)
        if name == "center" and down and self.state == "running":
            self._app_line("The center button stopped the program.")
            self.stop()

    def press_force(self, port: str, down: bool) -> None:
        hub = self.hub
        if hub is not None and port in hub.sensors:
            hub.sensors[port].forced = 50 if down else None  # 5 N

    def take_frames(self, since: int) -> list[dict]:
        with self.lock:
            return self.frames[since:]

    @property
    def sim_time(self) -> float:
        return self.hub.time if self.hub is not None else 0.0

    def rate(self) -> float:
        """Simulated seconds per wall second, not counting time spent waiting for the
        browser. It includes the program, the world step and the frame recording."""
        return self.sim_time / self.sim_wall if self.sim_wall > 0 else 0.0

    # the run's thread --------------------------------------------------------------------

    def _main(self) -> None:
        res = Result()
        try:
            with RUN_LOCK:
                self._prepare()
                self._start_arm()
                self.state = "running"
                self._last_tick_wall = time.perf_counter()
                self._frame(force=True)
                try:
                    self._run_program(res)
                finally:
                    self.state = "ending"
        except RunStopped:
            res.reason = "stopped"
        except NoWaitLoop:
            res.reason = "no-wait"
            res.message = NO_WAIT
            res.line = self._no_wait_line
        except Exception as e:  # report every failure to the browser
            res.reason = res.reason or "error"
            if not res.message:
                res.message = f"The run failed: {e}"
            traceback.print_exc()
        if self.ctl.stop and res.reason in ("", "finished", "time-limit"):
            res.reason = "stopped"
        if res.reason == "stopped" and self.ctl.stop_at is not None:
            with self.lock:
                keep = [f for f in self.frames if f["t"] <= self.ctl.stop_at + 1e-9]
                self.poses = self.poses[: len(keep)]
                self.frames = keep or self.frames[:1]
        res.seconds = self.frames[-1]["t"] if self.frames else 0.0
        res.wall = time.perf_counter() - self.started_wall
        if res.reason == "time-limit":
            self._app_line(f"Stopped at the time limit, {self.settings.seconds:g} s")
            self._frame(force=True, final=True)
        if res.reason != "stopped":
            self._last_events()
        with self.lock:
            frames = list(self.frames)
        walls_mm = None
        with contextlib.suppress(Exception):
            walls_mm = self.world.field.environment.walls_mm
        self.event_log = sort_walls(
            self.event_log, frames, self.meta.get("attachment_name") or "The attachment", walls_mm
        )
        self.result = res
        self.state = "done"

    _no_wait_line: int | None = None

    def _last_events(self) -> None:
        """Contacts still going on when the run ends, logged as if they ended now, in one
        more frame at the end."""
        world = self.world
        if world is None or getattr(world, "field", None) is None or not self.frames:
            return
        try:
            new = world.take_events(flush=True)
        except Exception:  # the events are a convenience; the run's result stands
            return
        if any(world.field.event_line(e) for e in new):
            self._pending_events = new
            self._frame(force=True, final=True)

    def _prepare(self) -> None:
        from robotbench.spike.hub import VirtualHub

        if self.field_sim is None and callable(self.field_source):
            self.preparing = "Building the field. The first run on a field takes about a minute."
            self.field_sim = self.field_source()
            self.preparing = ""
        self.world = self.make_world()
        hub = VirtualHub(self.robot.asm, self.world.hub_world, self.world.environment)
        hub.time_limit = self.settings.seconds
        hub.frame_every = 1e9  # this run records its own frames
        hub._next_frame = 1e9
        hub.buttons = set()
        self.hub = hub
        original = hub.tick

        released = [time.perf_counter()]

        def tick():
            # The watchdog only counts time spent in the program, outside this function,
            # because one tick of a large kinematic model can take seconds.
            self._in_tick = True
            try:
                self.sim_wall += time.perf_counter() - released[0]
                if self.sim_wall > 0:
                    self.ctl.rate = hub.time / self.sim_wall
                self.ctl.before_tick(hub.time)
                released[0] = time.perf_counter()
                original()
                self._after_tick()
            finally:
                self._last_tick_wall = time.perf_counter()
                self._in_tick = False

        hub.tick = tick

    def _start_arm(self) -> None:
        """Turn the arm to the start position's arm_start before the program starts and zero
        its motor (``missionrun.start_arm``). What it did goes in ``meta["arm"]``."""
        if self.meta.get("arm_start") is None:
            return
        from robotbench.studio.missionrun import start_arm

        try:
            done = start_arm(self)
        except Exception as e:  # the run goes ahead with the arm where the file puts it
            traceback.print_exc()
            done = {"error": str(e)}
        if done is not None:
            self.meta["arm"] = done

    def make_world(self) -> RunWorld:
        """The world the run steps. A match launch overrides this to keep the field as the
        last launch left it."""
        return RunWorld(
            self.robot,
            self.settings,
            self.start,
            self.field_mat,
            field=self.field_sim if self.settings.mat == "field" else None,
            seed=self.seed,
        )

    def _after_tick(self) -> None:
        hub = self.hub
        stepping = self.ctl.step_ticks > 0 or self.ctl.step_block or self.ctl.paused
        if self.interp is not None:
            self._blocks = self._running_blocks()
            if (
                self.ctl.step_block
                and self._step_from is not None
                and self._blocks != self._step_from
            ):
                self.ctl.update(step_block=False)
        if hub.time >= self._next_frame - 1e-9 or stepping:
            self._frame()

    def _run_program(self, res: Result) -> None:
        hub = self.hub
        p = self.program
        hub.activate()
        if p.kind == "python":
            self._run_python(p.text, res)
        else:
            self._run_blocks(res)
        if not res.reason:
            limit = any(e for _, e in hub.trace.events if e == "time limit reached")
            res.reason = "time-limit" if limit else "finished"
        if res.reason in ("finished", "time-limit") and not self.ctl.stop:
            # Let the motors slow down after the program ends, as on the real hub.
            for m in hub.motors.values():
                if m.mode in ("run", "duty"):
                    m.stop()
            for _ in range(30):
                hub.tick()
        self._frame(force=True)

    def _run_python(self, source: str, res: Result) -> None:
        from robotbench.spike.runner import STUB_MODULES, STUBS

        filename = self.program.name or "program.py"
        try:
            code = compile(source, filename, "exec")
        except SyntaxError as e:
            res.reason = "error"
            res.line = e.lineno
            res.message = f"Line {e.lineno}, {(e.msg or 'syntax error').lower()}"
            return
        saved = {m: sys.modules.pop(m) for m in STUB_MODULES if m in sys.modules}
        sys.path.insert(0, str(STUBS))
        try:
            exec(code, {"__name__": "__main__", "__file__": filename, "print": self._print})
        except SystemExit:
            pass
        except (RunStopped, NoWaitLoop):
            raise
        except Exception as e:
            res.reason = "error"
            res.message, res.line, res.traceback = _python_error(e, filename)
            self._out_line(res.traceback or res.message, "error")
        finally:
            sys.path.remove(str(STUBS))
            for m in STUB_MODULES:
                sys.modules.pop(m, None)
            sys.modules.update(saved)

    def _run_blocks(self, res: Result) -> None:
        from robotbench.spike.blocks.interp import BlockError, Interpreter
        from robotbench.spike.editor import from_blockly

        prog = from_blockly(self.program.workspace or {})
        run = self

        class Live(Interpreter):
            current: dict = {}

            def _step(self, t):
                # Interpreter._step keeps the thread itself in _cur, so the key for
                # current goes in its own attribute.
                self._cur_key = id(t)
                super()._step(t)

            def _block(self, b, where):
                if b.id:
                    self.current[getattr(self, "_cur_key", 0)] = b.id
                yield from super()._block(b, where)

            def _block_print(self, text):
                run._print(text)

        it = Live(prog, self.hub)
        it.current = {}
        self.interp = it
        try:
            it.run(self.settings.seconds)
        except BlockError as e:
            res.reason = "error"
            res.block = e.block.id or None
            res.message = _friendly(str(e))
            self._out_line(res.message, "error")
        except OSError as e:
            res.reason = "error"
            res.message = _friendly(str(e))
            self._out_line(res.message, "error")

    def _running_blocks(self) -> list[str]:
        it = self.interp
        live = {id(t) for t in it.threads}
        return sorted({b for k, b in it.current.items() if k in live})

    def _python_line(self) -> int | None:
        """The program line the run is on: the innermost frame of the program file, in the
        call stack or in a coroutine the hub's scheduler holds."""
        name = self.program.name
        f = sys._getframe(1)
        while f is not None:
            if f.f_code.co_filename == name:
                return f.f_lineno
            if f.f_code.co_name == "run" and "tasks" in f.f_locals:
                for coro, _wait in f.f_locals["tasks"]:
                    line = None
                    c = coro
                    while c is not None and hasattr(c, "cr_frame"):
                        fr = c.cr_frame
                        if fr is not None and fr.f_code.co_filename == name:
                            line = fr.f_lineno
                        c = getattr(c, "cr_await", None)
                    if line is not None:
                        return line
            f = f.f_back
        return None

    # frames ------------------------------------------------------------------------------

    def _frame(self, force: bool = False, final: bool = False) -> None:
        hub, world = self.hub, self.world
        if hub is None or world is None:
            return
        if self.frames and not force and abs(self.frames[-1]["t"] - hub.time) < 1e-9:
            return
        if self.frames and force and not final and abs(self.frames[-1]["t"] - hub.time) < 1e-9:
            return
        raw = world.raw_poses()
        poses = world.poses(raw)
        # On a field, FieldWorld's tip event reports a tip.
        if world.field is None and self.tipped_at is None and world.tilt_deg(poses) > TIP_DEG:
            self.tipped_at = hub.time
            self._app_line(f"Robot tipped over at {hub.time:.1f} s")
            self.event_log.append(
                {"t": round(hub.time, 2), "kind": "tip", "label": "", "line": f"Tipped over at {hub.time:.1f} s"}
            )
        g = np.round((C4 @ poses @ C4_INV).transpose(0, 2, 1).reshape(len(poses), 16), 5).tolist()
        frame = {"t": round(hub.time, 4), "g": g, "ports": self._ports()}
        if world.field is not None:
            frame["f"], fg = world.field.frame_entries()
            if fg:
                frame["fg"] = fg
            new, self._pending_events = self._pending_events + world.take_events(), []
            for e in new:
                if e.get("kind") == "tip" and self.tipped_at is None:
                    self.tipped_at = float(e.get("time_s", hub.time))
                line = world.field.event_line(e, self._motor_ports(), world.event_t0)
                if not line:
                    continue
                parts = event_parts(e, world.field.labels, world.event_t0)
                self.event_log.append({**parts, "t": round(parts["t"], 2), "line": line})
                # A wall contact may be a planned slide along the wall (the M01 push bar),
                # which only the frames after it can tell. The end of the run sorts them out
                # (``sort_walls``), so none shows as a hit while the run plays.
                if parts.get("wall"):
                    continue
                # Output and the score box show the first hit of each model and the first
                # wheel lift as it happens. The end of the run sends every event grouped
                # ("Hit M01 Drone Survey 14 times, 1.3 to 6.4 s", ``group_events``).
                if e.get("kind") in GROUPED_KINDS:
                    seen = re.sub(r" at [\d.]+ s$", "", line)
                    if seen in self._seen_lines:
                        continue
                    self._seen_lines.add(seen)
                self._out_line(line, "event")
                frame.setdefault("ev", []).append([round(hub.time, 2), line])
        if self.interp is not None:
            frame["blocks"] = list(self._blocks)
        elif self.program.kind == "python" and self.state == "running":
            frame["line"] = self._python_line()
        if hub.light != self._last_light:
            frame["light"] = [list(r) for r in hub.light]
            self._last_light = [list(r) for r in hub.light]
        events = hub.trace.events[self._events_seen :]
        self._events_seen = len(hub.trace.events)
        for _t, e in events:
            m = re.match(r"(?:light_matrix\.write|write) (.*)", e)
            if m:
                frame["write"] = m.group(1)
        if self._out:
            frame["out"] = self._out
            self._out = []
        with self.lock:
            self.frames.append(frame)
            self.poses.append(raw if world.dynamic else poses)
        self._next_frame = (math.floor(hub.time / FRAME_EVERY + 1e-6) + 1) * FRAME_EVERY

    def _motor_ports(self) -> dict[str, str]:
        """Motor part id -> hub port, to name a snagged motor by its port."""
        return {m.part_id: p for p, m in self.hub.motors.items()}

    def _ports(self) -> dict:
        hub = self.hub
        out = {}
        for p, m in hub.motors.items():
            speed = m.measured_speed if m.measured_speed is not None else m.velocity
            out[p] = {
                "kind": "motor",
                "angle": round(m.encoder, 1),
                "speed": round(speed),
                "abs": m.absolute,
                # Where the program wants the motor now (the hub's motion profile), and the
                # angle a "run for degrees" or "go to position" command ends at. "What went
                # wrong" compares them with the angle the motor reached.
                "ref": round(m.position, 1),
            }
            # A finished goal command leaves the motor stopped with the same token, so the
            # goal stays in the frames until the program gives the motor its next command.
            if m.mode == "goal":
                self._goals[p] = (m.token, m.goal)
            tok_goal = self._goals.get(p)
            if tok_goal is not None and tok_goal[0] == m.token:
                out[p]["goal"] = round(tok_goal[1], 1)
        for p, s in hub.sensors.items():
            d = {"kind": s.kind}
            try:
                if s.kind == "color":
                    d["color"] = hub.read(p, "color")
                    d["reflection"] = hub.read(p, "reflection")
                elif s.kind == "distance":
                    d["distance"] = hub.read(p, "distance")
                elif s.kind == "force":
                    d["force"] = hub.read(p, "force")
            except Exception:  # a sensor the world can't read shows no value
                pass
            out[p] = d
        return out

    def _print(self, *args, sep=" ", end="\n", **_kw) -> None:
        self._out_line(sep.join(str(a) for a in args), "print")

    def _out_line(self, text: str, kind: str) -> None:
        t = round(self.hub.time, 2) if self.hub is not None else 0.0
        self._out.append([t, text, kind])

    def _app_line(self, text: str) -> None:
        self._out_line(text, "app")

    # watchdog ----------------------------------------------------------------------------

    def _watchdog(self) -> None:
        while self.state != "done":
            time.sleep(0.25)
            thread = self.thread
            if thread is None or not thread.is_alive() or self.state != "running":
                continue
            now = time.perf_counter()
            if self._in_tick:
                continue
            if self.ctl.stop and now - self.ctl.stop_time > STOP_GRACE_S:
                _raise_in(thread, RunStopped)
                self.ctl.stop_time = now + 5
            elif now - self._last_tick_wall > WATCHDOG_S:
                self._no_wait_line = _thread_line(thread, self.program.name)
                _raise_in(thread, NoWaitLoop)
                self._last_tick_wall = now + 5

    # saving ------------------------------------------------------------------------------

    def started_message(self) -> dict:
        return {
            "type": "run_started",
            "run": self.run_id,
            "program": self.program.name,
            "kind": self.program.kind,
            "settings": asdict(self.settings),
            "start": asdict(self.start),
            "conditions": self.settings.conditions(),
            "instances": self.robot.instances,
            "source": self._source(),
            "floor_y": self.robot.floor_y,
            "problems": self.robot.problems,
            "devices": devices(self.robot),
            "seed": self.seed,
            "meta": self.meta,
            **self._field_info(),
        }

    def _source(self) -> dict:
        """The program as it ran, so a replay can show it."""
        if self.program.kind == "python":
            return {"name": self.program.name, "kind": "python", "text": self.program.text}
        return {"name": self.program.name, "kind": "blocks", "workspace": self.program.workspace}

    def _field_info(self) -> dict:
        w = self.world
        if w is None or w.field is None:
            return {"field": None}
        return {"field": w.field.field_message(), "drawn": w.drawn}

    def done_message(self) -> dict:
        r = self.result or Result()
        return {
            "type": "run_done",
            "run": self.run_id,
            "reason": r.reason,
            "message": r.message,
            "line": r.line,
            "block": r.block,
            "t": r.seconds,
            "wall": round(r.wall, 3),
            "rate": round(self.rate(), 3),
            "score": self.score,
            # Every event of the run, repeats grouped, in time order, for Output and the
            # score box; and the causes "What went wrong" found.
            "events": group_events(self.event_log),
            "went_wrong": self.went_wrong,
        }

    def save(self, folder: Path, glb: bool = True, packed: bool = False) -> Path:
        """Write ``run.glb``, ``trace.json`` and ``result.json`` into a new folder.

        The Program tab keeps the last runs of a project without the ``.glb`` (``glb``
        False) and with the trace packed as ``trace.json.gz`` (``packed``), because a run
        of the Advanced Driving Base on the field writes about 14 KB per frame."""
        folder.mkdir(parents=True, exist_ok=False)
        with self.lock:
            frames = list(self.frames)
            poses = list(self.poses)
        if poses and glb:
            from robotbench.export.gltf import export_glb
            from robotbench.solve.kinematics import Frames

            times = np.array([f["t"] for f in frames])
            try:
                export_glb(
                    self.robot.asm,
                    folder / "run.glb",
                    Frames(times, np.array(poses), self.robot.mech),
                )
            except Exception as e:  # the trace still replays without the .glb
                (folder / "glb-error.txt").write_text(str(e), encoding="utf-8")
        start = self.started_message()
        trace = {"trace": 1, "started": start, "frames": frames, "done": self.done_message()}
        data = json.dumps(trace, separators=(",", ":")).encode("utf-8")
        if packed:
            import gzip

            (folder / "trace.json.gz").write_bytes(gzip.compress(data, compresslevel=5))
        else:
            (folder / "trace.json").write_bytes(data)
        (folder / "result.json").write_text(json.dumps(self.result_dict(), indent=2), encoding="utf-8")
        return folder

    def result_dict(self) -> dict:
        """What result.json holds: how the run ended, its settings, start and score, the
        random values it drew, and the Program tab's ``meta`` and "What went wrong"."""
        r = self.result or Result()
        return {
            "program": self.program.name,
            "reason": r.reason,
            "message": r.message,
            "seconds": r.seconds,
            "conditions": self.settings.conditions(),
            "settings": asdict(self.settings),
            "start": asdict(self.start),
            "environment": self.environment,
            "score": self.score,
            "random_changes": {
                "on": self.settings.random_changes,
                "seed": self.seed,
                "drawn": self.world.drawn if self.world is not None else None,
            },
            "field_world": self.world is not None and self.world.field is not None,
            "meta": self.meta,
            "went_wrong": self.went_wrong,
            "saved_at": time.time(),
        }


def devices(robot: Robot) -> dict:
    """Port letter to a short name for the hub panel, such as "Large motor"."""
    asm = robot.asm
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    wheels: dict[str, str] = {}
    try:
        from robotbench.testing.world import drive_motors

        pair = drive_motors(asm, robot.mech)[:2]
        if len(pair) == 2:  # the first drive motor in port order is the left one
            wheels = {str(pair[0]): "left", str(pair[1]): "right"}
    except Exception:  # no wheel names, only places
        wheels = {}
    try:  # the Build tab's names, so both tabs call a motor the same thing
        from robotbench.studio.buildinfo import device_names

        names = device_names(asm)
    except Exception:
        names = {}
    out = {}
    for p, iid in ports.items():
        inst = asm.instances.get(str(iid))
        if inst is None:
            continue
        name = inst.part.name.replace("spike-", "").replace("-", " ")
        out[str(p)] = {
            "name": name[:1].upper() + name[1:],
            "id": str(iid),
            "label": names.get(str(iid)) or device_label(str(iid), name, wheels.get(str(iid))),
        }
    return out


def device_label(iid: str, name: str, wheel: str | None = None) -> str:
    """What a student calls the part on a port: "right wheel motor", "front left color
    sensor" or "back motor", from its place in the model and its kind."""
    kind = "motor" if "motor" in name.lower() else name.lower()
    if wheel:
        return f"{wheel} wheel motor"
    words = re.split(r"[/_.\-]+", iid.lower())
    side = {"left": "left", "right": "right", "front": "front", "rear": "back", "back": "back"}
    places = []
    for w in words:
        if w in side and side[w] not in places:
            places.append(side[w])
    places.sort(key=lambda w: 0 if w in ("front", "back") else 1)
    return " ".join([*places, kind])


def _raise_in(thread: threading.Thread, exc: type) -> None:
    ctypes.pythonapi.PyThreadState_SetAsyncExc(ctypes.c_ulong(thread.ident), ctypes.py_object(exc))


def _thread_line(thread: threading.Thread, filename: str) -> int | None:
    f = sys._current_frames().get(thread.ident)
    while f is not None:
        if f.f_code.co_filename == filename:
            return f.f_lineno
        f = f.f_back
    return None


_PORT_RE = re.compile(r"No (motor|sensor) on port ([A-F])")


def _friendly(msg: str) -> str:
    m = _PORT_RE.search(msg)
    if m:
        what, p = m.groups()
        return (
            f"The program uses a {what} on port {p}, and nothing is on port {p}. "
            "Assign it in Build, Ports."
        )
    return msg


def _python_error(e: BaseException, filename: str) -> tuple[str, int | None, str]:
    """(message, line, traceback text) with only the program's own lines."""
    frames = [f for f in traceback.extract_tb(e.__traceback__) if f.filename == filename]
    line = frames[-1].lineno if frames else None
    head = _friendly(f"{type(e).__name__}: {e}")
    msg = f"Line {line}, {head}" if line and not _PORT_RE.search(str(e)) else head
    tb = "Traceback (most recent call last):\n"
    for f in frames:
        tb += f'  File "{f.filename}", line {f.lineno}\n'
        if f.line:
            tb += f"    {f.line}\n"
    tb += head
    return msg, line, tb


def replay(trace_path: Path) -> tuple[dict, list[dict], dict]:
    """The started message, the frames and the done message of a saved run. ``trace_path``
    is a ``trace.json``, a ``trace.json.gz``, or the run's folder with either."""
    data = read_trace(trace_path)
    return data["started"], data["frames"], data["done"]


def trace_file(folder: Path) -> Path | None:
    """The run's trace in ``folder``: ``trace.json``, or ``trace.json.gz`` for a kept run."""
    for name in ("trace.json", "trace.json.gz"):
        if (Path(folder) / name).exists():
            return Path(folder) / name
    return None


def read_trace(path: Path) -> dict:
    path = Path(path)
    if path.is_dir():
        path = trace_file(path) or path / "trace.json"
    raw = path.read_bytes()
    if path.suffix == ".gz":
        import gzip

        raw = gzip.decompress(raw)
    return json.loads(raw.decode("utf-8"))
