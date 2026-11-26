"""Replace `place` statements with joints where the placed part already sits on another
part: a pin or axle in a hole, a stud in an antistud, or a ball in a socket.

usage: uv run python scripts/connect_placed.py FILE.tdl.yaml [...]

The candidates come from the LDraw importer's own matching (robotbench.tdl.importer
find_links): a pin or axle coaxial with a hole, its center within POS_TOL of the hole's axis
and overlapping it along that axis, and the same for studs and balls. A placed part with
the male connector becomes `insert`, and a placed part with the hole becomes `mount`. The
other part must get its position without going through the placed part, so a tile that
sits on a placed plate can't hold that plate. Parts convert one at a time, the part with the
most candidate joints first, and the file is reloaded after each change. A change is kept
only if the file has no new errors and the part stays where its place statement put it:
the same rotation, and its origin within POS_TOL. Otherwise the place statement stays.

A second phase then adds one joint for each pair of parts that touch through a lined-up
pin or axle but aren't joined yet, such as a door plate that a tile was chosen to hold
but that also sits on its hinge. These joints close loops. Each one is kept only if the
file has no new errors and no part moves. The file is rewritten in place.
"""

from __future__ import annotations

import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from robotbench.parts.catalog import Catalog
from robotbench.tdl.assemble import load
from robotbench.tdl.importer import POS_TOL, Piece, find_links

sys.stdout.reconfigure(encoding="utf-8")
CAT = Catalog()
PLACE = re.compile(
    r"^(?P<ind>\s*)- \{place: (?P<id>[^,\s]+), pose: (?P<pose>\{(?:[^{}]|\{[^{}]*\})*\})"
    r"(?P<step>, step: true)?\}(?P<rest>\s*(#.*)?)$"
)
MAX_TRIES = 12  # candidate joints tried per part


def fmt(v: float) -> str:
    return f"{v:g}"


def statement(ln, mover: str, ind: str, step: str, rest: str) -> str:
    opts = [f"at: {fmt(ln.station)}", f"flip: {'true' if ln.sigma < 0 else 'false'}"]
    if ln.theta and abs(ln.theta - 360) > 1e-6:
        opts.append(f"{'spin' if ln.joint == 'fixed' else 'angle'}: {fmt(ln.theta)}")
    if mover == ln.male:
        head = f"insert: {ln.male}.{ln.male_conn}, into: {ln.female}.{ln.female_conn}"
    else:
        head = f"mount: {ln.female}.{ln.female_conn}, on: {ln.male}.{ln.male_conn}"
    return f"{ind}- {{{head}, {', '.join(opts)}{step}}}{rest}"


def place_lines(lines: list[str], asm) -> dict[str, tuple[int, re.Match]]:
    out = {}
    for n, line in enumerate(lines):
        mt = PLACE.match(line)
        if mt and "/" not in mt["id"] and mt["id"] != asm.anchor and mt["id"] in asm.instances:
            out[mt["id"]] = (n, mt)
    return out


def candidates(asm, placed: set[str]) -> dict[str, list]:
    pieces = [
        Piece(i, x.part.name, x.color, x.matrix)
        for i, x in asm.instances.items()
        if x.matrix is not None and not x.hidden
    ]
    out: dict[str, list] = defaultdict(list)
    for ln in find_links(asm.catalog or CAT, pieces):
        for mover in (ln.male, ln.female):
            if mover in placed:
                out[mover].append(ln)
    return out


def positioned_without(asm, xid: str, placed: set[str]) -> set[str]:
    """Parts that get their position from the anchor or another placed part, not from xid."""
    adj: dict[str, set[str]] = defaultdict(set)
    for c in asm.connections:
        adj[c.male].add(c.female)
        adj[c.female].add(c.male)
    roots = ({asm.anchor} | placed) - {xid, None}
    seen = set(roots)
    todo = list(roots)
    while todo:
        cur = todo.pop()
        for nxt in adj[cur]:
            if nxt != xid and nxt not in seen:
                seen.add(nxt)
                todo.append(nxt)
    return seen


def errors(asm) -> set[tuple[str, str]]:
    return {(d.code, d.message) for d in asm.diagnostics if d.severity == "error"}


def convert(path: Path) -> int:
    lines = path.read_text(encoding="utf-8").split("\n")
    asm = load(path, CAT)
    base_errors = errors(asm)
    failed: set[str] = set()
    done = 0
    while True:
        places = place_lines(lines, asm)
        todo = {x for x in places if x not in failed and asm.instances[x].matrix is not None}
        cands = candidates(asm, todo)
        order = sorted((x for x in todo if cands.get(x)), key=lambda x: (-len(cands[x]), x))
        if not order:
            break
        xid = order[0]
        n, mt = places[xid]
        m0 = asm.instances[xid].matrix
        kept = False
        free = positioned_without(asm, xid, set(places))
        existing = {(c.male, c.male_conn, c.female, c.female_conn) for c in asm.connections}
        options = []
        # A part that another statement already joins to a positioned part needs no place.
        if any(xid in (c.male, c.female) and ({c.male, c.female} - {xid}) <= free
               for c in asm.connections):
            options.append((None, None))
        for ln in cands[xid]:
            other = ln.female if ln.male == xid else ln.male
            if other in free and (ln.male, ln.male_conn, ln.female, ln.female_conn) not in existing:
                text = statement(ln, xid, mt["ind"], mt["step"] or "", mt["rest"] or "")
                options.append((ln, text))
        for ln, text in options[:MAX_TRIES]:
            trial = list(lines)
            if text is None:
                del trial[n]
            else:
                trial[n] = text
            path.write_text("\n".join(trial), encoding="utf-8")
            try:
                a2 = load(path, CAT)
            except Exception as ex:  # noqa: BLE001
                print(f"  {xid}: load failed ({ex})")
                continue
            m1 = a2.instances[xid].matrix
            if m1 is None or errors(a2) - base_errors:
                continue
            moved = float(np.linalg.norm(m1[:3, 3] - m0[:3, 3]))
            if moved > POS_TOL or not np.allclose(m1[:3, :3], m0[:3, :3], atol=1e-3):
                continue
            if ln is None:
                print(f"  {xid}: place dropped, already joined, moved {moved:.2f} LDU")
            else:
                other = ln.female if ln.male == xid else ln.male
                print(f"  {xid}: joined to {other} ({ln.joint}), moved {moved:.2f} LDU")
            lines, asm, kept = trial, a2, True
            base_errors = errors(a2)
            done += 1
            break
        if not kept:
            print(f"  {xid}: stays placed ({len(options)} options tried)")
            failed.add(xid)
            path.write_text("\n".join(lines), encoding="utf-8")
    left = [x for x in place_lines(lines, asm)]
    print(f"  converted {done}, {len(left)} place statements left")
    added = close_loops(path, lines, asm, base_errors)
    print(f"  added {added} joints between parts already in place")
    return done


def poses(asm) -> dict[str, np.ndarray]:
    return {i: x.matrix for i, x in asm.instances.items() if x.matrix is not None}


def close_loops(path: Path, lines: list[str], asm, base_errors) -> int:
    joined = {frozenset((c.male, c.female)) for c in asm.connections}
    pieces = [
        Piece(i, x.part.name, x.color, x.matrix)
        for i, x in asm.instances.items()
        if x.matrix is not None and not x.hidden
    ]
    links = [ln for ln in find_links(asm.catalog or CAT, pieces)
             if frozenset((ln.male, ln.female)) not in joined]
    # the connect list runs to the end of the file in imported models
    last = max(n for n, line in enumerate(lines) if line.lstrip().startswith("- {"))
    ind = re.match(r"\s*", lines[last])[0]
    added = 0
    before = poses(asm)
    for ln in links:
        if frozenset((ln.male, ln.female)) in joined:
            continue
        trial = lines[: last + 1] + [statement(ln, ln.male, ind, "", "")] + lines[last + 1:]
        path.write_text("\n".join(trial), encoding="utf-8")
        try:
            a2 = load(path, CAT)
        except Exception:  # noqa: BLE001
            continue
        if errors(a2) - base_errors:
            continue
        after = poses(a2)
        if after.keys() != before.keys() or any(
            np.linalg.norm(after[i][:3, 3] - before[i][:3, 3]) > POS_TOL
            or not np.allclose(after[i][:3, :3], before[i][:3, :3], atol=1e-3)
            for i in before
        ):
            continue
        lines, last, asm = trial, last + 1, a2
        base_errors = errors(a2)
        joined.add(frozenset((ln.male, ln.female)))
        added += 1
    path.write_text("\n".join(lines), encoding="utf-8")
    return added


def main() -> None:
    for f in sys.argv[1:]:
        print(f)
        convert(Path(f))


if __name__ == "__main__":
    main()
