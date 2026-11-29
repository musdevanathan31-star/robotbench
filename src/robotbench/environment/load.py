"""Read an environment folder and list its problems.

``load`` raises EnvironmentError_ with the import screen's message when the folder can't be
used at all. ``check`` returns every problem in a folder that loads, as the import screen's
step 1 and ``robotbench environment check`` report them. Problems never block loading, so a
coach can fix one model file later.
"""

from __future__ import annotations

import fnmatch
import hashlib
from dataclasses import dataclass, field
from pathlib import Path

from pydantic import ValidationError

from robotbench.environment import geometry as geo
from robotbench.environment.schema import (
    FORMAT,
    AnyTimeCond,
    AtStartCond,
    ByDockCond,
    CountCond,
    Environment,
    InAreaCond,
    JointCond,
    OrientationCond,
    TeamPieceCond,
    TouchingCond,
    UnknownCond,
)
from robotbench.environment.scoring import _walk

FILE = "environment.yaml"
SPECIAL_BODIES = {"$", "mat", "equipment", "robot", "anything"}


class EnvironmentError_(Exception):  # noqa: N801 - EnvironmentError is a builtin alias
    """The folder can't be read as an environment."""


@dataclass
class Problem:
    severity: str  # "error" or "warning"
    message: str
    where: str = ""

    def __str__(self) -> str:
        return f"{self.severity}: {self.where + ': ' if self.where else ''}{self.message}"


@dataclass
class Loaded:
    env: Environment
    folder: Path
    problems: list[Problem] = field(default_factory=list)

    def path(self, rel: str) -> Path:
        return self.folder / rel

    def content_hash(self) -> str:
        """A hash of environment.yaml and every model file, stored with each result."""
        h = hashlib.sha256()
        files = [self.folder / FILE] + sorted((self.folder / "models").glob("**/*.tdl.yaml"))
        for f in files:
            if f.exists():
                h.update(f.relative_to(self.folder).as_posix().encode())
                h.update(f.read_bytes())
        return h.hexdigest()[:16]


def _version_tuple(v: str) -> tuple[int, ...]:
    try:
        return tuple(int(x) for x in str(v).split("."))
    except ValueError:
        return (999,)


def read_yaml(path: Path) -> dict:
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise EnvironmentError_(f"{path.name} isn't a YAML mapping.")
    return data


def parse(data: dict) -> Environment:
    fmt = str(data.get("environment", FORMAT))
    if _version_tuple(fmt) > _version_tuple(FORMAT):
        raise EnvironmentError_(
            f"This environment uses format {fmt}, and this app reads up to {FORMAT}. "
            "Update the app to open it."
        )
    try:
        return Environment.model_validate(data)
    except ValidationError as e:
        lines = []
        for err in e.errors()[:20]:
            loc = ".".join(str(x) for x in err["loc"])
            lines.append(f"{loc}: {err['msg']}")
        raise EnvironmentError_("environment.yaml has errors:\n" + "\n".join(lines)) from e


def load(folder: str | Path) -> Loaded:
    folder = Path(folder)
    f = folder / FILE
    if not f.exists():
        raise EnvironmentError_(
            "This folder has no environment.yaml. Pick the folder that holds environment.yaml "
            "and the models folder."
        )
    out = Loaded(parse(read_yaml(f)), folder)
    out.problems = check(out)
    return out


# --- checks -------------------------------------------------------------------------------


def _refs(c) -> list[tuple[str, str]]:
    """(kind, name) for every body, joint and area a condition names."""
    out = []
    for x in _walk([c]):
        if isinstance(x, JointCond):
            out.append(("joint", x.joint))
        elif isinstance(x, OrientationCond):
            out.append(("body", x.orientation))
        elif isinstance(x, TouchingCond):
            out += [("body", x.touching), ("body", x.other)]
        elif isinstance(x, InAreaCond):
            out += [("body", x.in_area), ("area", x.area)]
        elif isinstance(x, AtStartCond):
            out.append(("body", x.at_start))
        elif isinstance(x, CountCond):
            for p in [x.count] if isinstance(x.count, str) else x.count:
                out.append(("body", p))
        elif isinstance(x, ByDockCond):
            out.append(("model", x.model))
        elif isinstance(x, TeamPieceCond):
            out.append(("slot", x.team_piece))
    return out


def check(loaded: Loaded, validate_models: bool = False) -> list[Problem]:
    """Every problem in a loaded environment.

    With ``validate_models`` each transcribed model file is also assembled and checked,
    which needs the LDraw library.
    """
    env, folder = loaded.env, loaded.folder
    out: list[Problem] = []

    def err(msg, where=""):
        out.append(Problem("error", msg, where))

    def warn(msg, where=""):
        out.append(Problem("warning", msg, where))

    # mat
    if env.mat.image:
        img = folder / env.mat.image
        if not img.exists():
            # The mat picture is often FIRST's artwork, which a shared copy leaves out.
            warn(
                f"{env.mat.image} isn't in the folder. Add a scan or a photo of your own "
                "printed mat there.",
                "mat",
            )
        else:
            try:
                from PIL import Image

                with Image.open(img) as im:
                    ratio = im.width / im.height
                want = env.mat.size_mm[0] / env.mat.size_mm[1]
                if abs(ratio / want - 1) > 0.02:
                    warn(
                        f"This image is {ratio:.2f} wide for every 1 tall, and the mat is "
                        f"{want:.2f}. Check that the image shows the whole mat and nothing "
                        "else.",
                        "mat",
                    )
            except OSError as e:
                err(f"{env.mat.image} can't be read as an image ({e}).", "mat")
    else:
        warn("No mat image. Add a scan or a photo of your own printed mat.", "mat")
    W, H = env.table.inside_mm
    if env.mat.size_mm[0] > W + 1 or env.mat.size_mm[1] > H + 1:
        err("The mat is larger than the inside of the table.", "table")

    # areas
    homes = set(env.homes())
    for name, a in env.areas.items():
        if a.points is not None:
            pts = [tuple(p) for p in a.points]
            if not geo.is_simple(pts):
                err("The outline crosses itself.", f"area {name}")
            for x, y in pts:
                if not (-1 <= x <= env.mat.size_mm[0] + 1 and -1 <= y <= env.mat.size_mm[1] + 1):
                    warn(f"Corner ({x:g}, {y:g}) is off the mat.", f"area {name}")
                    break
        if a.model and env.model(a.model.split(".")[0]) is None:
            err(f"The area is fixed to model {a.model}, which isn't in models.", f"area {name}")
        if a.kind == "launch":
            if not a.home:
                warn("The launch area doesn't name its home section.", f"area {name}")
            elif a.home not in homes:
                err(f"Home section {a.home} isn't an area of kind home.", f"area {name}")
            elif a.points and env.areas[a.home].points:
                hp = [tuple(p) for p in env.areas[a.home].points]
                by = geo.outside_by([tuple(p) for p in a.points], hp)
                if by > 0.5:
                    err(f"Launch area {name} reaches {by:.0f} mm outside {a.home}.", f"area {name}")
    if not env.launch_areas():
        warn("This environment has no launch areas.", "areas")
    for s in env.rules.home.sections:
        if s not in homes:
            err(f"Home section {s} isn't an area of kind home.", "rules.home")

    # models
    ids = set()
    bodies: set[str] = set()
    joints: set[str] = set()
    placed = not_placed = 0
    for m in env.models:
        where = f"model {m.id}"
        if m.id in ids:
            err("Two models have this id.", where)
        ids.add(m.id)
        bodies |= {f"{m.id}.{b}" for b in m.bodies}
        joints |= {f"{m.id}.{j}" for j in m.joints}
        if m.mount == "dock":
            if not m.dock and not env.docks:
                err("The mount is dock, but the environment has no docks.", where)
        elif m.at is None and m.mount == "loose":
            out.append(Problem("info", "No position on the mat. It starts in home.", where))
        elif m.at is None:
            not_placed += 1
            warn("Not placed.", where)
        else:
            placed += 1
        f = folder / m.file
        if not f.exists():
            if m.transcribed:
                err(f"{m.file} is listed in environment.yaml but isn't in the folder.", where)
            else:
                warn(f"Not transcribed yet ({m.file}).", where)
        elif not m.transcribed:
            warn(f"{m.file} exists but the model is marked as not transcribed.", where)
        elif validate_models:
            out += _validate_model(f, where, m)
    for d in env.docks:
        for a in d.accepts:
            if a not in ids:
                err(f"Model {a} isn't in models.", f"dock {d.id}")
        if d.default and d.default not in d.accepts:
            err(f"The default {d.default} isn't one of the models it accepts.", f"dock {d.id}")
    defaults = [d.default for d in env.docks if d.default]
    if len(defaults) != len(set(defaults)):
        err("Two docks hold the same model by default.", "docks")
    for r in env.referee_setup:
        if r.body.split(".")[0] not in ids:
            err(f"{r.body} isn't a body of a model in models.", "referee setup")
    for v in env.variants:
        for ch in v.changes:
            if ch.model not in ids:
                err(f"Model {ch.model} isn't in models.", f"variant {v.id}")
    if env.variants and sum(v.default for v in env.variants) != 1:
        warn("Exactly one variant should be the default.", "variants")

    # rules
    pt = env.rules.precision_tokens
    if pt is not None:
        for n in range(1, pt.start + 1):
            if n not in pt.points:
                warn(f"The precision token table has no points for {n} left.", "rules")

    # missions
    slots = {s.id for s in env.team_pieces}
    seen = set()
    for mi in env.missions:
        where = f"mission {mi.id}"
        if mi.id in seen:
            err("Two missions have this id.", where)
        seen.add(mi.id)
        for mid in mi.models:
            if mid not in ids:
                err(f"Model {mid} isn't in models.", where)
        allc = mi.score + mi.zero_if
        for c in _walk(allc):
            if isinstance(c, UnknownCond):
                err(
                    f"{mi.id} uses a condition kind this app doesn't have. That mission won't "
                    "be scored. Update the app.",
                    where,
                )
        cids = [c.id for c in mi.score if c.id]
        for c in mi.score:
            if c.bonus_for and c.bonus_for not in cids:
                err(
                    f"A bonus needs condition {c.bonus_for}, which this mission doesn't have.",
                    where,
                )
        for c in _walk(allc):
            if isinstance(c, AnyTimeCond) and any(r[1] == "$" for r in _refs(c.at_any_time)):
                warn("An at-any-time condition inside a count is watched without its body.", where)
        for kind, name in {r for c in allc for r in _refs(c)}:
            out += _check_ref(env, kind, name, ids, bodies, joints, slots, where)
    if not env.missions:
        warn("No missions.", "missions")
    if placed or not_placed:
        out.insert(0, Problem("info", f"{placed} placed, {not_placed} not placed", "models"))
    return out


def _check_ref(env, kind, name, ids, bodies, joints, slots, where) -> list[Problem]:
    if kind == "area":
        return [] if name in env.areas else [Problem("error", f"Area {name} isn't defined.", where)]
    if kind == "slot":
        return (
            []
            if name in slots
            else [Problem("error", f"Team piece slot {name} isn't defined.", where)]
        )
    if kind == "model":
        return [] if name in ids else [Problem("error", f"Model {name} isn't in models.", where)]
    if name in SPECIAL_BODIES or name.startswith("piece:") or name.startswith("robot"):
        return []
    model = name.split(".", 1)[0]
    if model not in ids:
        return [Problem("error", f"{name} names model {model}, which isn't in models.", where)]
    m = env.model(model)
    known = joints if kind == "joint" else bodies
    if "." not in name or not m.transcribed and not (m.bodies if kind == "body" else m.joints):
        return []
    if any(c in name for c in "*?["):
        ok = any(fnmatch.fnmatchcase(b, name) for b in known)
    else:
        ok = name in known
    if not ok:
        what = "joint" if kind == "joint" else "body"
        return [Problem("warning", f"Model {model} doesn't list the {what} {name}.", where)]
    return []


def _validate_model(path: Path, where: str, m) -> list[Problem]:
    try:
        from robotbench.tdl import assemble

        asm = assemble.load(path)
    except Exception as e:  # a broken file must not stop the other checks
        return [Problem("error", f"Can't read the model: {e}", where)]
    errs = [d for d in asm.diagnostics if d.severity == "error"]
    out = []
    if errs:
        out.append(Problem("error", f"{len(errs)} errors. First: {errs[0].message}", where))
    named = [(f"body {b}", p) for b, ps in m.bodies.items() for p in ps]
    named += [(f"joint {j}", p) for j, p in m.joints.items() if p]
    for what, part in named:
        if part not in asm.instances:
            out.append(
                Problem(
                    "error", f"The {what} names part {part}, which isn't in {path.name}.", where
                )
            )
    return out
