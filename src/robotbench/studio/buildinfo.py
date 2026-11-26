"""What the Build tab shows about a placed model: connectors to click, checks, the describe
summary, ports, and the palette.

Positions and directions sent to the page are in glTF axes and meters, the same as the
scene's matrices: LDraw (x, y, z) becomes (x, -y, -z) * 0.0004.
"""

from __future__ import annotations

import re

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
    ("Connectors", ("connector", "bush")),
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


def free_connectors(asm) -> list[dict]:
    """Connectors on the placed model that a new part can attach to.

    Holes, sockets and antistuds with nothing in them, studs and balls with nothing on them,
    and every axle, since more can go along an axle. The free half of a join pin is listed
    with ``ref`` set to the last hole of its statement and ``extend`` true: a new part's hole
    there turns the join into a stack."""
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
        if "/" in inst.id:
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
            rows.append(
                {
                    "code": "E301",
                    "severity": "warning",
                    "message": f"{part_name(ia)} '{o.a}' overlaps {part_name(ib)} '{o.b}'.",
                    "fix": "Check the holes and sides used to place them, or press F to flip "
                    "the last part.",
                    "line": ib.line,
                    "path": ib.path,
                    "parts": [o.a, o.b],
                    "at": _p(o.where),
                }
            )
    asm._studio_checks = rows
    return rows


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
    """The name the app uses for a part: the catalog title shortened, or the catalog name."""
    name = inst.part.name
    if name.startswith("spike-"):
        words = name[6:].replace("-", " ")
        return words[:1].upper() + words[1:]
    m = re.match(r"^beam-(\d+)$", name)
    if m:
        return f"Beam {m.group(1)}"
    m = re.match(r"^axle-(\d+)$", name)
    if m:
        return f"Axle {m.group(1)}"
    return (inst.part.title or name).split(" with ")[0]


# --- describe -------------------------------------------------------------------------------


def describe(asm) -> dict:
    """The plain summary and the full ``describe`` text, as lines."""
    from robotbench.solve.mechanism import body_speeds
    from robotbench.tdl.check import _motors, _overhang, run_checks
    from robotbench.tdl.check import describe as describe_text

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
    parts = []
    if drive:
        parts.append(f"{len(drive)} drive motor{'s' if len(drive) != 1 else ''}")
    for m, _ in arms:
        p = ports.get(m)
        parts.append(f"1 arm motor on port {p}" if p else f"1 arm motor ('{m}') with no port")
    sentences = []
    if parts:
        sentences.append(", ".join(parts) + ".")
    else:
        sentences.append("No motors.")
    for m, r in arms:
        if r is not None and abs(r - 1) > 1e-3:
            p = ports.get(m)
            who = f"The arm on port {p}" if p else f"The arm of '{m}'"
            sentences.append(f"{who} turns at {r:.2g} of the motor's speed.")
    slips = len(_overhang(asm, mech))
    if slips:
        sentences.append(
            f"{slips} place{'s' if slips != 1 else ''} where gears may slip under load."
        )
    details = describe_text(asm, mech).splitlines()
    return {"summary": " ".join(sentences), "details": details}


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


def short_label(name: str, title: str) -> str:
    m = re.match(r"^(beam|axle|frame|gear|pin|wheel)-(\d+(?:x\d+)?)(?:-(.+))?$", name)
    if m:
        base = {"beam": "Beam", "axle": "Axle", "frame": "Frame", "gear": "Gear",
                "pin": "Pin", "wheel": "Wheel"}[m.group(1)]
        extra = f", {m.group(3).replace('-', ' ')}" if m.group(3) else ""
        return f"{base} {m.group(2)}{extra}"
    return name.replace("-", " ").capitalize()


def _sort_key(name: str):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]
