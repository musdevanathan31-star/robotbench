"""Find assembly patterns that recur across the imported library models.

Pins, axles and bushes are treated as fasteners. Every other part is a structural part.
Two structural parts are joined when a fastener connects both, when one connects straight
into the other, or when their gears mesh. Two kinds of pattern are counted:

- joints: a pair of structural parts, the fasteners between them, and whether their
  frames are parallel or perpendicular;
- neighborhoods: a motor, hub, sensor, wheel, gear or turntable with two of the
  structural parts joined to it.

Several sources carry copies of the same robot (the Advanced Driving Base appears in
three repositories), so models whose part lists overlap by JACCARD or more form one
design, and a pattern's support is the number of designs it appears in. Each pattern
with at least MIN_MODELS designs (CrispStrobe models, flagged as possibly generated,
don't count toward that) is written as a TDL file cut from its smallest example,
together with examples/library/patterns/PATTERNS.md.

usage: uv run python scripts/mine_patterns.py
"""

from __future__ import annotations

import collections
import json
import re
import sys
from dataclasses import dataclass, field
from datetime import date
from pathlib import Path

import numpy as np

from robotbench.tdl.assemble import loads

sys.stdout.reconfigure(encoding="utf-8")
LIB = Path("examples/library")
OUT = LIB / "patterns"
MIN_MODELS = 3
JACCARD = 0.8
TOP_JOINTS = 60
TOP_HOODS = 60
GENERATED = "CrispStrobe"
CENTER_KINDS = {"motor", "hub", "sensor", "wheel", "gear", "turntable", "tire"}
FASTENER_KINDS = {"pin", "axle", "axle_pin", "bush"}
FASTENER_TITLE = re.compile(r"^Technic (Pin|Axle(?! Joiner)|Bush)", re.I)


def is_fastener(part) -> bool:
    if part.kind in FASTENER_KINDS:
        return True
    return part.kind == "other" and bool(FASTENER_TITLE.match(part.title or ""))


LEVEL = "exact"  # or "general": part families instead of exact part names


def label(part) -> str:
    n = part.name
    if LEVEL == "exact":
        return n
    if part.kind == "motor":
        return "large motor" if "large" in n else "medium motor" if "medium" in n else "motor"
    if part.kind in ("hub", "sensor"):
        return n.replace("spike-", "").replace("-", " ")
    if part.kind == "frame":
        return "frame"
    if n.startswith("beam-thin"):
        return "thin beam"
    for pre, fam in (("beam-L", "L beam"), ("beam-T", "T beam"), ("beam-H", "H beam"),
                     ("beam-bent", "bent beam"), ("beam-3x3-block", "connector block")):
        if n.startswith(pre):
            return fam
    if n.startswith("beam-"):
        return "straight beam"
    if part.kind == "axle_pin":
        return "axle pin"
    if part.kind == "pin":
        return "3L pin" if n.startswith("pin-3") else "pin"
    if part.kind == "axle":
        return "axle"
    if part.kind == "bush":
        return "bush"
    return n


def orientation(ma: np.ndarray, mb: np.ndarray) -> str:
    """'par' or 'perp' for each of the x and z axes of B relative to A."""
    r = ma[:3, :3].T @ mb[:3, :3]
    out = []
    for i in (0, 2):
        d = abs(float(r[i, i]))
        out.append("par" if d > 0.9 else "perp" if d < 0.1 else "skew")
    return f"x-{out[0]} z-{out[1]}"


@dataclass
class Model:
    tdl: Path
    source: str
    text: str
    asm: object
    structural: set[str] = field(default_factory=set)
    # (a, b) structural pair -> list of fastener ids, "direct" or "mesh"
    edges: dict[tuple[str, str], list[str]] = field(default_factory=dict)
    # connections by instance id, with the source line they came from
    conn_lines: list[tuple[str, str, int | None]] = field(default_factory=list)

    @property
    def generated(self) -> bool:
        return GENERATED in self.source


def build(tdl: Path, source: str) -> Model | None:
    text = tdl.read_text(encoding="utf-8")
    asm = loads(text)
    if any(d.severity == "error" for d in asm.diagnostics):
        return None
    m = Model(tdl, source, text, asm)
    inst = asm.instances
    fast = {i for i, x in inst.items() if is_fastener(x.part)}
    m.structural = {i for i in inst if i not in fast and inst[i].matrix is not None}
    touch: dict[str, set[str]] = collections.defaultdict(set)
    edges: dict[tuple[str, str], list[str]] = collections.defaultdict(list)
    for c in asm.connections:
        m.conn_lines.append((c.male, c.female, c.line))
        a, b = c.male, c.female
        if a in fast and b in m.structural:
            touch[a].add(b)
        elif b in fast and a in m.structural:
            touch[b].add(a)
        elif a in m.structural and b in m.structural:
            edges[tuple(sorted((a, b)))].append("direct")
        elif a in fast and b in fast:
            # axle into an axle joiner held by a pin, etc.: merge their reach later
            touch[a].add(b)
            touch[b].add(a)
    # resolve fastener chains (pin in axle-pin in beam) to the structural parts they reach
    for f in fast:
        seen, todo, reach = {f}, [f], set()
        while todo:
            x = todo.pop()
            for y in touch.get(x, ()):
                if y in m.structural:
                    reach.add(y)
                elif y not in seen:
                    seen.add(y)
                    todo.append(y)
        reach = sorted(reach)
        for i in range(len(reach)):
            for j in range(i + 1, len(reach)):
                edges[(reach[i], reach[j])].append(f)
    for a, b, _path in asm.meshes:
        if a in m.structural and b in m.structural:
            edges[tuple(sorted((a, b)))].append("mesh")
    m.edges = dict(edges)
    return m


def fastener_sig(m: Model, items: list[str]) -> str:
    names = []
    for x in items:
        names.append(x if x in ("direct", "mesh") else label(m.asm.instances[x].part))
    cnt = collections.Counter(names)
    return " + ".join(f"{n}x {k}" if n > 1 else k for k, n in sorted(cnt.items()))


def joint_key(m: Model, a: str, b: str) -> tuple[str, tuple[str, str, str, str]]:
    ia, ib = m.asm.instances[a], m.asm.instances[b]
    la, lb = label(ia.part), label(ib.part)
    if (la, a) > (lb, b):
        a, b, ia, ib, la, lb = b, a, ib, ia, lb, la
    sig = fastener_sig(m, m.edges[tuple(sorted((a, b)))])
    return a, (la, lb, sig, orientation(ia.matrix, ib.matrix))


def hood_keys(m: Model, c: str) -> list[tuple[tuple[str, ...], set[str]]]:
    """(pattern key, core part ids) for the center c with each pair of its neighbors."""
    part = m.asm.instances[c].part
    if part.kind not in CENTER_KINDS:
        return []
    items = []
    for (a, b), via in m.edges.items():
        if c in (a, b):
            o = b if a == c else a
            items.append((f"{label(m.asm.instances[o].part)} via {fastener_sig(m, via)}", o))
    out = []
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            (ka, oa), (kb, ob) = sorted((items[i], items[j]))
            out.append(((label(part), ka, kb), {c, oa, ob}))
    return out


def cut(m: Model, core: set[str], name: str) -> str:
    """TDL text for the core structural parts, the fasteners between them and their links."""
    keep = set(core)
    for (a, b), via in m.edges.items():
        if a in core and b in core:
            keep.update(x for x in via if x not in ("direct", "mesh"))
    lines = m.text.splitlines()
    parts = []
    first = sorted(core, key=lambda i: (m.asm.instances[i].part.kind not in CENTER_KINDS, i))[0]
    order = [first] + sorted(keep - {first})
    for i in order:
        inst = m.asm.instances[i]
        parts.append(lines[inst.line - 1] if inst.line else f"  {i}: {{part: {inst.part.name}}}")
    conns = []
    for male, female, line in m.conn_lines:
        if male in keep and female in keep and line:
            conns.append(lines[line - 1])
    rel = m.tdl.relative_to(LIB).as_posix()
    head = [
        "tdl: 0.1",
        f"name: {name}",
        f"# Cut from {rel}.",
        "",
        "parts:",
    ]
    return "\n".join(head + parts + ["", "connect:"] + conns) + "\n"


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")[:80]


def main() -> None:
    report = json.loads((LIB / "import-report.json").read_text(encoding="utf-8"))
    models: list[Model] = []
    for r in report:
        if "fail" in r or r["errors"] or r["placed"] > 0.3 * max(1, r["parts"]):
            continue
        m = build(Path(r["tdl"]), r["source"])
        if m is not None:
            models.append(m)
        print(len(models), r["tdl"], flush=True)

    # group copies of the same design
    bags = [collections.Counter(i.part.name for i in m.asm.instances.values()) for m in models]
    design: dict[Path, int] = {}
    reps: list[int] = []
    for i, bag in enumerate(bags):
        for r in reps:
            inter = sum((bag & bags[r]).values())
            union = sum((bag | bags[r]).values())
            if union and inter / union >= JACCARD:
                design[models[i].tdl] = r
                break
        else:
            reps.append(i)
            design[models[i].tdl] = i
    print("designs", len(reps), "of", len(models), flush=True)

    def support(occ):
        real = {design[o[0].tdl] for o in occ if not o[0].generated}
        gen = {design[o[0].tdl] for o in occ if o[0].generated}
        return len(real), len(gen)

    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.rglob("*.tdl.yaml"):
        old.unlink()
    global LEVEL
    rows = {}
    for level in ("general", "exact"):
        LEVEL = level
        joints = collections.defaultdict(list)  # key -> [(model, a, b)]
        hoods = collections.defaultdict(list)  # key -> [(model, core ids)]
        for m in models:
            for a, b in m.edges:
                a2, key = joint_key(m, a, b)
                joints[key].append((m, a2, b if a2 == a else a))
            for c in m.structural:
                for k, core in hood_keys(m, c):
                    hoods[k].append((m, core))
        cands = []
        for key, occ in joints.items():
            la, lb, sig, ori = key
            ex = min(occ, key=lambda o: (o[0].generated, len(o[0].asm.instances)))
            cands.append(("joints", f"{la} to {lb} with {sig}, {ori}", occ, ex[0], {ex[1], ex[2]}))
        for key, occ in hoods.items():
            ex = min(occ, key=lambda o: (o[0].generated, len(o[0].asm.instances)))
            cands.append(("neighborhoods", f"{key[0]} with " + " and ".join(key[1:]), occ,
                          ex[0], ex[1]))
        for kind, top in (("neighborhoods", TOP_HOODS), ("joints", TOP_JOINTS)):
            mine = [c for c in cands if c[0] == kind]
            mine.sort(key=lambda c: (-support(c[2])[0], -len(c[2]), c[1]))
            out = rows[(level, kind)] = []
            for _, name, occ, m, core in mine[:top]:
                real, gen = support(occ)
                if real < MIN_MODELS:
                    break
                path = OUT / level / kind / f"{slug(name)}.tdl.yaml"
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(cut(m, core, name), encoding="utf-8")
                out.append((name, real, gen, len(occ), path, occ))

    # validate the cut files
    status = {}
    for group in rows.values():
        for row in group:
            a = loads(row[4].read_text(encoding="utf-8"))
            errs = [d for d in a.diagnostics if d.severity == "error"]
            status[row[4]] = f"{len(errs)} errors" if errs else "valid"

    d = date.today()
    lines = [
        "# Assembly patterns",
        "",
        f"Mined from {len(models)} library models ({len(reps)} designs) on {d:%B} {d.day}, "
        f"{d.year} by `scripts/mine_patterns.py`. Only models that import with no errors and "
        "at least 70% of their parts connected are used. Pins, axles and bushes count as "
        "fasteners. A joint is two other parts held together by fasteners, by a direct "
        "connection or by meshing gears. A neighborhood is a motor, hub, sensor, wheel, gear "
        "or turntable with two of the parts joined to it. The orientation gives whether the x "
        "and z axes of the second part are parallel (par) or perpendicular (perp) to the "
        "first part's.",
        "",
        "The general tables group parts into families: straight, thin, L, T, H and bent beams, "
        "frames, connector blocks, pins, 3L pins, axle pins, axles and bushes, and medium or "
        "large motors. Gears, wheels, sensors and other parts keep their own names. The exact "
        "tables use catalog part names.",
        "",
        "Several sources carry copies of the same robot, so models whose part lists overlap "
        f"by {JACCARD:.0%} or more count as one design. Designs counts the designs a pattern "
        "appears in, not counting the CrispStrobe models, which may be generated. A pattern "
        f"needs {MIN_MODELS} such designs to be listed. CrispStrobe gives the count in "
        "those models, and Uses counts every occurrence. Each file is cut from the smallest "
        "model that has the pattern.",
    ]
    titles = {"general": "General", "exact": "Exact"}
    for (level, kind), group in rows.items():
        lines += ["", f"## {titles[level]} {kind}", "",
                  "| Pattern | Designs | CrispStrobe | Uses | File | Check |",
                  "|---|---:|---:|---:|---|---|"]
        for name, real, gen, uses, path, _occ in group:
            rel = path.relative_to(OUT).as_posix()
            lines.append(f"| {name} | {real} | {gen} | {uses} | [{path.name}]({rel}) | "
                         f"{status[path]} |")
    (OUT / "PATTERNS.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    index = {
        f"{level}/{kind}": [
            {"pattern": r[0], "designs": r[1], "crispstrobe": r[2], "uses": r[3],
             "file": r[4].relative_to(OUT).as_posix(), "check": status[r[4]],
             "found_in": sorted({o[0].tdl.relative_to(LIB).as_posix() for o in r[5]})}
            for r in group
        ]
        for (level, kind), group in rows.items()
    }
    (OUT / "patterns.json").write_text(json.dumps(index, indent=1), encoding="utf-8")
    print("models", len(models), {f"{k[0]}/{k[1]}": len(v) for k, v in rows.items()},
          collections.Counter(status.values()))

if __name__ == "__main__":
    main()
