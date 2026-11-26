"""What the Build tab shows about a placed model: connectors to click, checks, the describe
summary, ports, and the palette.

Positions and directions sent to the page are in glTF axes and meters, the same as the
scene's matrices: LDraw (x, y, z) becomes (x, -y, -z) * 0.0004.
"""

from __future__ import annotations

import re
from collections import Counter

import numpy as np

from robotbench.parts import connectors as cn

SCALE = 0.0004
FLIP = np.array([1.0, -1.0, -1.0])
HOLES = (cn.PIN_HOLE, cn.AXLE_HOLE)

# Palette categories from the UX spec, and the catalog kinds in each.
CATEGORIES = [
    ("Beams", ("beam",)),
    ("Frames", ("frame",)),
    ("Axles", ("axle",)),
    ("Pins", ("pin", "axle_pin")),
    ("Joiners and bushes", ("connector", "bush")),
    ("Gears", ("gear", "turntable")),
    ("Wheels", ("wheel", "tire", "ball")),
    ("Hub, motors and sensors", ("hub", "motor", "sensor")),
]


def _p(v) -> list[float]:
    return [round(float(x), 5) for x in np.asarray(v[:3]) * FLIP * SCALE]


def _d(v) -> list[float]:
    return [round(float(x), 4) for x in np.asarray(v[:3]) * FLIP]


def label(name: str) -> str:
    """'hole[3]' -> 'Hole 3', 'left[2]' -> 'Left 2', 'output_pin[1]' -> 'Output pin 1'."""
    m = re.match(r"^(\w+?)\[(\d+)\]$", name)
    base, num = (m.group(1), m.group(2)) if m else (name, "")
    text = base.replace("_", " ")
    text = text[:1].upper() + text[1:]
    return f"{text} {num}".strip()


def connector_dict(c, m: np.ndarray, ref: str) -> dict:
    f = m @ c.frame()
    return {
        "ref": ref,
        "name": c.name,
        "label": label(c.name),
        "kind": c.kind,
        "gender": c.gender,
        "p": _p(f[:3, 3]),
        "a": _d(f[:3, 2]),
        "studs": round(float(c.studs), 3),
        "start": _p((m @ np.append(c.start, 1.0))[:3]),
    }


def part_connectors(part) -> list[dict]:
    """A new part's connectors in its own frame, for the part that follows the cursor."""
    out = []
    for c in part.connectors:
        if c.gender not in ("M", "F"):
            continue
        out.append(connector_dict(c, np.eye(4), c.name))
    return out


def free_connectors(asm, imported: bool = False) -> list[dict]:
    """Connectors on the placed model that a new part can attach to.

    Holes, sockets and antistuds with nothing in them, studs and balls with nothing on them,
    and every axle, since more can go along an axle. The free half of a join pin is listed
    with ``ref`` set to the last hole of its statement and ``extend`` true: a new part's hole
    there turns the join into a stack.

    With ``imported``, the parts of imported files are listed too and join pins are left
    out: the robot's connectors an attachment can hook onto."""
    used_f, used_m = set(), set()
    for c in asm.connections:
        used_f.add((c.female, c.female_conn))
        used_m.add((c.male, c.male_conn))
    stmts = {}
    doc = asm.document
    if doc is not None:
        for st in doc.statements:
            stmts[st.path] = st
    out = []
    for inst in asm.placed():
        if inst.hidden:
            continue
        if inst.auto:
            if imported:
                continue
            st = stmts.get(inst.path)
            if st is None or st.kind not in ("join", "stack"):
                continue
            refs = st.data.get(st.kind) or []
            for c in inst.part.connectors:
                if c.kind == cn.PIN and (inst.id, c.name) not in used_m:
                    d = connector_dict(c, inst.matrix, str(refs[-1]))
                    d["extend"] = True
                    d["part"] = inst.id
                    out.append(d)
            continue
        if "/" in inst.id and not imported:
            continue  # parts from an imported file are edited in that file
        for c in inst.part.connectors:
            g = c.gender
            if g == "F" and (inst.id, c.name) in used_f:
                continue
            if g == "M" and c.kind != cn.AXLE and (inst.id, c.name) in used_m:
                continue
            if g not in ("M", "F"):
                continue
            d = connector_dict(c, inst.matrix, f"{inst.id}.{c.name}")
            d["part"] = inst.id
            out.append(d)
    return out


# --- checks ---------------------------------------------------------------------------------


_QUOTED = re.compile(r"'([^']+)'")


def placement_rows(asm) -> list[dict]:
    """The diagnostics placement gave, as check rows. Quick."""
    return [_row(asm, d) for d in asm.diagnostics]


class OverlapState:
    """The last overlap check of one file, so the next one only tests parts that moved."""

    def __init__(self):
        self.matrices: dict[str, np.ndarray] = {}
        self.overlaps: list = []


def checks(asm, state: OverlapState | None = None) -> list[dict]:
    """Run validation and the overlap check once on this assembly and list the problems,
    each with the instance ids it names. Overlaps are warnings here, as in the UX spec.

    With ``state``, pairs of parts that haven't moved since the last check keep their old
    result. The assembly's own diagnostics aren't changed."""
    from robotbench.solve.collide import find_overlaps
    from robotbench.tdl.check import run_checks

    if getattr(asm, "_studio_checks", None) is not None:
        return asm._studio_checks
    rows = placement_rows(asm)
    if asm.placed():
        work = _fresh(asm)
        before = len(work.diagnostics)
        try:
            mech = run_checks(work, collisions=False)
        except Exception as e:  # a bad model must not stop the page
            rows.append({"code": "", "severity": "warning", "message": f"Checks failed: {e}",
                         "fix": None, "line": None, "parts": []})
            mech = None
        for d in work.diagnostics[before:]:
            rows.append(_row(asm, d))
        asm._studio_mech = mech
        meshed = {frozenset((m.a, m.b)) for m in mech.meshes} if mech else set()
        mats = {i.id: i.matrix for i in asm.placed() if not i.hidden}
        skip = set(meshed)
        kept = []
        if state is not None and state.matrices:
            same = [
                k for k, m in mats.items()
                if k in state.matrices and np.allclose(state.matrices[k], m, atol=1e-6)
            ]
            same_set = set(same)
            for x in range(len(same)):
                for y in range(x + 1, len(same)):
                    skip.add(frozenset((same[x], same[y])))
            kept = [o for o in state.overlaps if o.a in same_set and o.b in same_set]
        try:
            overlaps = kept + find_overlaps(asm, skip)
        except Exception:
            overlaps = kept
        overlaps = [o for o in overlaps if frozenset((o.a, o.b)) not in meshed]
        if state is not None:
            state.matrices = {k: m.copy() for k, m in mats.items()}
            state.overlaps = overlaps
        for o in overlaps:
            ia, ib = asm.instances[o.a], asm.instances[o.b]
            # The part written later in the file is the one that was just added.
            if (ia.line or 0) > (ib.line or 0):
                ia, ib = ib, ia
            rows.append(
                {
                    "code": "E301",
                    "severity": "warning",
                    "message": f"{part_name(ib)} goes through {part_name(ia)}.",
                    "fix": "Press ▶ next to Fit to try another way it fits, or press Undo.",
                    "line": ib.line,
                    "path": ib.path,
                    "parts": [ib.id, ia.id],
                    "at": _p(o.where),
                }
            )
    asm._studio_checks = rows
    return rows


def _box(asm, inst) -> tuple[np.ndarray, np.ndarray]:
    """The placed part's bounding box in LDraw units, from its meshes' boxes."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for b in inst.part.bodies:
        try:
            bb = np.array(asm.catalog.meshes.get(b.ldraw).bbox, float).reshape(2, 3)
        except Exception:  # a body with no mesh takes no room
            continue
        corners = np.array([[x, y, z] for x in bb[:, 0] for y in bb[:, 1] for z in bb[:, 2]])
        m = inst.matrix @ b.matrix
        w = corners @ m[:3, :3].T + m[:3, 3]
        lo, hi = np.minimum(lo, w.min(0)), np.maximum(hi, w.max(0))
    if not np.all(np.isfinite(lo)):
        p = inst.matrix[:3, 3]
        return p.copy(), p.copy()
    return lo, hi


def overlapping(asm, ids, limit: int | None = None) -> list[tuple[str, str]]:
    """Pairs (a, b) where a part in ``ids`` goes through a part outside them. Joined parts
    and gears that mesh don't count. Quicker than ``find_overlaps`` because it only tests
    pairs with a part in ``ids``. Stops after ``limit`` pairs."""
    from robotbench.solve import collide

    ids = {i for i in ids if i in asm.instances}
    placed = {i.id: i for i in asm.placed() if not i.hidden}
    joined = {frozenset((c.male, c.female)) for c in asm.connections}
    joined |= {frozenset(m[:2]) for m in getattr(asm, "meshes", []) if len(m) >= 2}

    boxes = {pid: _box(asm, placed[pid]) for pid in placed}
    meshes: dict = {}

    def mesh(pid):
        if pid not in meshes:
            meshes[pid] = collide._world_mesh(asm, pid)
        return meshes[pid]

    out = []
    for a in sorted(ids & set(placed)):
        for b in placed:
            if b in ids or frozenset((a, b)) in joined:
                continue
            lo = np.maximum(boxes[a][0], boxes[b][0]) + collide.DEPTH
            hi = np.minimum(boxes[a][1], boxes[b][1]) - collide.DEPTH
            if np.any(lo >= hi):
                continue
            hits = 0
            for p, q in ((a, b), (b, a)):
                pos, nrm, idx = mesh(p)
                if not len(idx):
                    continue
                cen = pos[idx].mean(axis=1)
                fn = nrm[idx].sum(axis=1)
                fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-9)
                inner = cen - fn * collide.DEPTH
                pts = inner[np.all((inner > lo) & (inner < hi), axis=1)][: collide.SAMPLES]
                qpos, _, qidx = mesh(q)
                if len(pts) and len(qidx):
                    hits += int((np.abs(collide.winding(pts, qpos[qidx])) > collide.WINDING).sum())
            if hits >= collide.MIN_HITS:
                out.append((a, b))
                if limit is not None and len(out) >= limit:
                    return out
    return out


def _row(asm, d) -> dict:
    ids = [x for x in _QUOTED.findall(d.message) if x in asm.instances]
    return {
        "code": d.code,
        "severity": d.severity,
        "message": d.message,
        "fix": d.fix,
        "line": d.line,
        "path": d.path,
        "parts": ids,
    }


def part_name(inst) -> str:
    """The name the app uses for a part, the one the part list shows: 'Beam 9', 'Frame 5x7',
    'Long pin', 'Large motor'."""
    return short_label(inst.part.name, inst.part.title or "")


# Names students use for parts whose catalog name doesn't say it plainly.
NAMES = {
    "spike-hub": "SPIKE hub",
    "pin-friction": "Pin",
    "pin-friction-2": "Pin",
    "pin": "Smooth pin",
    "pin-half": "Half pin",
    "pin-3": "Long smooth pin",
    "pin-3-smooth": "Long smooth pin",
    "pin-3-friction": "Long pin",
    "pin-3-bush": "Long pin with stop",
    "pin-3-hole": "Long pin with hole",
    "axle-pin-friction": "Axle pin",
    "axle-pin": "Smooth axle pin",
    "axle-pin-3": "Long axle pin",
    "axle-pin-3-long-axle": "Long axle pin, long axle",
    "beam-3x3-block": "Block 3x3",
    "worm": "Worm gear",
    "pin-connector-3-4pins": "Block 1x3 with 4 pins",
    "pin-connector-3-4pins-square": "Block 1x3 with 4 pins, square hole",
    "pin-connector-bent-4pins": "Bent block 3x3 with 4 pins",
    "pin-connector-bent-4pins-b": "Bent block 3x3 with 4 pins, slots across",
    "barrel-connector": "Round block with 5 holes",
    "angle-connector-1": "Angle joiner 1",
    "angle-connector-2": "Angle joiner 2, straight",
    "angle-connector-3": "Angle joiner 3, 157.5°",
    "angle-connector-4": "Angle joiner 4, 135°",
    "angle-connector-5": "Angle joiner 5, 112.5°",
    "angle-connector-6": "Angle joiner 6, 90°",
}


# --- motors and sensors by place --------------------------------------------------------------

# Parts a motor's turning passes through on its way to a wheel.
_DRIVE_KINDS = {"axle", "wheel", "tire", "bush", "connector", "gear"}


def _facing(asm, center) -> tuple[np.ndarray, np.ndarray]:
    """The robot's front and left as LDraw directions (-Y is up). The wheels sit on the
    left-right line. The front is the side with the sensors, or else the side away from the
    ball caster. Without wheels, +X is the front and +Z the left, as in robot.tdl.yaml."""
    up = np.array([0.0, -1.0, 0.0])
    front = np.array([1.0, 0.0, 0.0])

    def centers(kinds):
        return [(lambda b: (b[0] + b[1]) / 2 - center)(_box(asm, i))
                for i in asm.placed() if i.part.kind in kinds and not i.hidden]

    wheels = centers(("wheel", "tire"))
    if len(wheels) >= 2:
        spread = np.ptp(np.array(wheels), axis=0)
        if spread[0] > spread[2]:  # wheels apart along X: the robot drives along Z
            front = np.array([0.0, 0.0, -1.0])
        for kinds, sign in ((("sensor",), 1.0), (("ball",), -1.0)):
            pts = centers(kinds)
            if pts:
                s = float(np.mean([p @ front for p in pts]))
                if abs(s) > cn.STUD:
                    front = front * (1.0 if s * sign > 0 else -1.0)
                    break
    return front, np.cross(up, front)


def device_names(asm) -> dict[str, str]:
    """Each motor and sensor named by where it is on the robot and what it does: 'left wheel
    motor', 'back arm motor', 'right color sensor'."""
    devs = [i for i in asm.placed() if i.part.kind in ("motor", "sensor")]
    if not devs:
        return {}
    boxes = [_box(asm, i) for i in asm.placed() if not i.hidden]
    center = (np.min([b[0] for b in boxes], 0) + np.max([b[1] for b in boxes], 0)) / 2
    links: dict[str, set[str]] = {}
    out_of: dict[str, set[str]] = {}
    for c in asm.connections:
        links.setdefault(c.male, set()).add(c.female)
        links.setdefault(c.female, set()).add(c.male)
        if c.female_conn == "output":
            out_of.setdefault(c.female, set()).add(c.male)
        if c.male_conn == "output":
            out_of.setdefault(c.male, set()).add(c.female)

    def drives_wheel(motor: str) -> bool:
        seen, todo = {motor}, list(out_of.get(motor, ()))
        while todo:
            pid = todo.pop()
            if pid in seen or pid not in asm.instances:
                continue
            seen.add(pid)
            kind = asm.instances[pid].part.kind
            if kind in ("wheel", "tire"):
                return True
            if kind in _DRIVE_KINDS:
                todo += list(links.get(pid, ()))
        return False

    front, left = _facing(asm, center)
    names = {}
    for inst in devs:
        lo, hi = _box(asm, inst)
        d = (lo + hi) / 2 - center
        x, z = float(d @ front), float(d @ left)
        lr = "left" if z > 0 else "right"
        fb = "front" if x > 0 else "back"
        if inst.part.kind == "motor":
            wheel = drives_wheel(inst.id)
            side = lr if wheel or abs(z) > abs(x) else fb
            names[inst.id] = f"{side} {'wheel' if wheel else 'arm'} motor"
        else:
            what = short_label(inst.part.name).lower()
            side = lr if abs(z) > cn.STUD else fb
            names[inst.id] = f"{side} {what}"
    count: dict[str, int] = {}
    for pid in sorted(names, key=lambda k: (names[k], k)):
        n = count.get(names[pid], 0) + 1
        count[names[pid]] = n
        if n > 1:
            names[pid] = f"{names[pid]} {n}"
    return names


# --- describe -------------------------------------------------------------------------------


def describe(asm) -> dict:
    """The plain summary and the full ``describe`` text, as lines."""
    from robotbench.solve.mechanism import body_speeds
    from robotbench.tdl.check import _motors, _overhang, run_checks

    if not asm.placed():
        return {"summary": "The model has no parts yet.", "details": []}
    mech = getattr(asm, "_studio_mech", None) or run_checks(_fresh(asm), collisions=False)
    if mech is None:
        return {"summary": "The model has no parts yet.", "details": []}
    doc = asm.document
    ports = {str(v): str(k) for k, v in ((doc.electronics or {}).get("ports") or {}).items()}
    drive, arms = [], []
    for m in _motors(asm):
        sp = body_speeds(mech, {m: 1.0}) or {}
        out_g = mech.group_of.get((m, "output"))
        w0 = sp.get(out_g)
        wheel = False
        slowest = None
        for g, w in sp.items():
            if w is None or g == mech.ground:
                continue
            mag = float(np.linalg.norm(w))
            if mag < 1e-6:
                continue
            kinds = {asm.instances[k[0]].part.kind for k in mech.bodies[g]}
            if "wheel" in kinds or "tire" in kinds:
                wheel = True
            if g == out_g:
                continue
            if w0 is not None and np.linalg.norm(w0) > 0:
                r = mag / float(np.linalg.norm(w0))
                if slowest is None or r < slowest:
                    slowest = r
        (drive if wheel else arms).append((m, slowest))
    names = device_names(asm)
    parts = []
    if drive:
        parts.append(f"{len(drive)} wheel motor{'s' if len(drive) != 1 else ''}")
    for m, _ in arms:
        p = ports.get(m)
        parts.append(f"1 arm motor on port {p}" if p else "1 arm motor that isn't plugged in")
    sentences = []
    if parts:
        sentences.append(", ".join(parts) + ".")
    else:
        sentences.append("No motors.")
    for m, r in arms:
        if r is not None and abs(r - 1) > 1e-3:
            p = ports.get(m)
            who = f"The arm on port {p}" if p else f"The arm of the {names.get(m, 'motor')}"
            sentences.append(f"{who} turns at {r:.2g} of the motor's speed.")
    slips = len(_overhang(asm, mech))
    if slips:
        sentences.append(
            f"{slips} place{'s' if slips != 1 else ''} where gears may slip under load."
        )
    return {"summary": " ".join(sentences), "details": details(asm, mech, ports)}


def details(asm, mech, ports: dict) -> list[str]:
    """The Describe tab's details, in the words of the part list: how many parts, what is on
    each port, and which parts can still turn by themselves."""
    placed = [i for i in asm.placed() if not i.hidden]
    out = [f"{len(placed)} parts."]
    names = device_names(asm)
    for pid in sorted(names, key=lambda k: (ports.get(k) or "Z", names[k])):
        p = ports.get(pid)
        name = names[pid][:1].upper() + names[pid][1:]
        out.append(f"{name} on port {p}." if p else f"{name}, not plugged in.")
    loose: Counter = Counter()
    for g in sorted(mech.idle or ()):
        try:
            keys = mech.bodies[g]
        except (KeyError, IndexError):
            continue
        for key in keys:
            inst = asm.instances.get(key[0])
            # Pins and bushes turn in their holes on every robot, so they aren't listed.
            if inst is not None and inst.part.kind not in ("pin", "axle_pin", "bush"):
                loose[part_name(inst)] += 1
    if loose:
        n = sum(loose.values())
        what = ", ".join(f"{k} x{c}" if c > 1 else k for k, c in loose.most_common())
        out.append(f"{n} part{'s' if n != 1 else ''} can still turn freely: {what}.")
    return out


def _fresh(asm):
    """The assembly with only its placement diagnostics, so checks aren't added twice."""
    import copy

    out = copy.copy(asm)
    out.diagnostics = [d for d in asm.diagnostics]
    return out


# --- palette --------------------------------------------------------------------------------


def palette(catalog) -> list[dict]:
    """Catalog parts grouped by the palette's categories, each with its name and size."""
    groups: dict[str, list[dict]] = {name: [] for name, _ in CATEGORIES}
    groups["Other"] = []
    kind_to = {k: name for name, kinds in CATEGORIES for k in kinds}
    for name, e in catalog.entries.items():
        kind = e.get("kind", "other")
        groups[kind_to.get(kind, "Other")].append(
            {
                "name": name,
                "label": short_label(name, e.get("title", "")),
                "ldraw": str(e.get("ldraw", "")),
                "title": e.get("title", ""),
                "kind": kind,
            }
        )
    out = []
    for g, items in groups.items():
        items.sort(key=lambda x: _sort_key(x["name"]))
        out.append({"name": g, "parts": items})
    return out


def short_label(name: str, title: str = "") -> str:
    """'beam-9' -> 'Beam 9', 'beam-L-3x5' -> 'L-beam 3x5', 'spike-large-motor' -> 'Large
    motor'."""
    if name in NAMES:
        return NAMES[name]
    if name.startswith("spike-"):
        words = name[6:].replace("-", " ")
        return words[:1].upper() + words[1:]
    m = re.match(r"^beam-([LTH])-(\d+x\d+)(?:-(.+))?$", name)
    if m:
        extra = f", {m.group(3).replace('-', ' ')}" if m.group(3) else ""
        return f"{m.group(1)}-beam {m.group(2)}{extra}"
    m = re.match(r"^beam-(bent|thin)-(.+)$", name)
    if m:
        return f"{m.group(1).capitalize()} beam {m.group(2).replace('-', ' ')}"
    m = re.match(r"^(beam|axle|frame|gear|pin|wheel)-(\d+(?:x\d+)?)(?:-(.+))?$", name)
    if m:
        base = {"beam": "Beam", "axle": "Axle", "frame": "Frame", "gear": "Gear",
                "pin": "Pin", "wheel": "Wheel"}[m.group(1)]
        extra = f", {m.group(3).replace('-', ' ')}" if m.group(3) else ""
        return f"{base} {m.group(2)}{extra}"
    return name.replace("-", " ").capitalize()


def _sort_key(name: str):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]
