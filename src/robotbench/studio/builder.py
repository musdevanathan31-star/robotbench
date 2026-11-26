"""The builder: actions on one model file, each written as TDL.

Every action edits the file's text, so the TDL file stays the save format and the builder
holds nothing that TDL can't express. An action that adds a part writes the part under
``parts:`` and one statement under ``connect:``. Undo and redo step through the whole
file's text.

Actions:

    add_first(part)                 the first part of an empty model
    connect(part, conn, target)     a new part, joined by its connector to a connector
                                    on the model (join, insert or mount)
    pin(holes)                      a pin or axle through holes already on the model
    rotate(), flip(), spin()        cycle the angle, side and spin of the last connection
    fit(step)                       step through every valid option set of it
    set_with(pin)                   the pin or axle a join of the last connection uses
    delete_part(pid)                a part, the statements that hold it, and any parts
                                    held only through it
    set_port(letter, device)        write a hub port under ``electronics: ports:``
    undo(), redo(), typed(text)

``place`` is a function from text to an object with an ``assembly`` attribute, normally
``studio.scene.place_text`` bound to the file's path.
"""

from __future__ import annotations

import itertools
import math
import re
import time
from collections import Counter, deque
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from robotbench.parts import connectors as cn
from robotbench.studio import tdltext
from robotbench.tdl.assemble import JOINTS
from robotbench.tdl.parse import parse_text

PORTS = "ABCDEF"
TYPING_PAUSE = 2.0  # seconds; typing in the text pane is one undo step per pause this long
ANGLES = (0, 90, 180, 270)
AXIS_TOL = 0.5  # LDU off the line for a hole to count as lined up
HOLE_GAP = 25.0  # LDU at most between neighboring holes on one pin


@dataclass
class Outcome:
    """The result of an action. ``text`` is the file after it, changed or not."""

    ok: bool
    text: str
    message: str = ""
    diagnostic: dict | None = None
    placement: object | None = None
    changed: bool = False
    confirm: dict | None = None
    part: str | None = None


@dataclass
class Fit:
    opts: dict
    key: tuple


@dataclass
class LastConnection:
    index: int  # in the document's statement list
    stmt: dict  # without the options that fits cycle
    part: str  # the part this connection placed
    axes: tuple[str, ...]  # options that apply: "angle", "side", "spin"
    errors: Counter  # errors before the connection was added
    opts: dict = field(default_factory=dict)
    fits: list[Fit] | None = None
    # A pin through lined-up holes can go either way from the clicked hole. Flip and the fit
    # arrows step through these whole statements instead of options.
    alts: list[dict] | None = None
    alt: int = 0


def _errors(asm) -> Counter:
    return Counter((d.code, d.message) for d in asm.diagnostics if d.severity == "error")


def _new_errors(before: Counter, asm) -> list:
    left = Counter(before)
    out = []
    for d in asm.diagnostics:
        if d.severity != "error":
            continue
        k = (d.code, d.message)
        if left[k] > 0:
            left[k] -= 1
        else:
            out.append(d)
    return out


def _diag(d) -> dict:
    out = d.to_dict()
    out["severity"] = d.severity
    return out


def _opts_stmt(stmt: dict, opts: dict) -> dict:
    out = dict(stmt)
    for k in ("side", "angle", "spin"):
        out.pop(k, None)
    if opts.get("side", "+") == "-":
        out["side"] = "-"
    if opts.get("angle", 0):
        out["angle"] = opts["angle"]
    if opts.get("spin", 0):
        out["spin"] = opts["spin"]
    return out


def default_with(kinds: list[str]) -> str:
    """The pin or axle ``join`` and ``stack`` use when ``with`` is left out."""
    if set(kinds) == {cn.PIN_HOLE}:
        return "pin-friction" if len(kinds) == 2 else "pin-3-friction"
    if set(kinds) == {cn.AXLE_HOLE}:
        return f"axle-{max(2, len(kinds))}"
    return "axle-pin-friction"


class Builder:
    """Builder state for one model file: its text, the edit history and the last connection."""

    def __init__(self, text: str, place: Callable[[str], object], catalog):
        self.text = text
        self.place = place
        self.catalog = catalog
        self.history = [text]
        self.pos = 0
        self.last: LastConnection | None = None
        self._typed_at = -1e9
        self._typing = False
        self._cache: dict[str, object] = {}

    # --- placement and history ----------------------------------------------------------

    def placed(self, text: str | None = None):
        text = self.text if text is None else text
        hit = self._cache.get(text)
        if hit is None:
            hit = self.place(text)
            if len(self._cache) >= 24:
                self._cache.pop(next(iter(self._cache)))
            self._cache[text] = hit
        return hit

    def remember(self, text: str, placement) -> None:
        """A placement made elsewhere for ``text``, kept so the builder doesn't redo it."""
        self._cache[text] = placement

    def _commit(self, text: str, replace: bool = False) -> None:
        if replace:
            self.history[self.pos] = text
        else:
            del self.history[self.pos + 1 :]
            self.history.append(text)
            self.pos += 1
        self.text = text
        self._typing = False

    def _done(self, text: str, message: str = "", replace: bool = False, part=None) -> Outcome:
        self._commit(text, replace)
        return Outcome(True, text, message, placement=self.placed(text), changed=True, part=part)

    def _fail(self, message: str, diag=None) -> Outcome:
        return Outcome(False, self.text, message, diagnostic=diag)

    def can_undo(self) -> bool:
        return self.pos > 0

    def can_redo(self) -> bool:
        return self.pos < len(self.history) - 1

    def undo(self) -> Outcome:
        if not self.can_undo():
            return self._fail("Nothing to undo.")
        self.pos -= 1
        self.text = self.history[self.pos]
        self.last = None
        self._typing = False
        return Outcome(True, self.text, placement=self.placed(), changed=True)

    def redo(self) -> Outcome:
        if not self.can_redo():
            return self._fail("Nothing to redo.")
        self.pos += 1
        self.text = self.history[self.pos]
        self.last = None
        self._typing = False
        return Outcome(True, self.text, placement=self.placed(), changed=True)

    def typed(self, text: str, now: float | None = None) -> None:
        """An edit from the text pane. Edits less than 2 s apart make one undo step."""
        if text == self.text:
            return
        now = time.monotonic() if now is None else now
        self._commit(text, replace=self._typing and now - self._typed_at < TYPING_PAUSE)
        self._typing = True
        self._typed_at = now
        self.last = None

    # --- reading the model ----------------------------------------------------------------

    def document(self, text: str | None = None):
        return parse_text(self.text if text is None else text, "")[0]

    def _new_id(self, doc, part: str) -> str:
        base = re.sub(r"[^\w]", "_", part).strip("_") or "part"
        asm = self.placed().assembly
        taken = set(doc.parts) | set(asm.instances)
        n = 1
        pid = base
        while pid in taken:
            n += 1
            pid = f"{base}_{n}"
        return pid

    def _resolve(self, asm, ref: str):
        pid, _, cname = ref.partition(".")
        inst = asm.instances.get(pid)
        if inst is None or not cname:
            return None
        c = inst.part.connector(cname)
        return None if c is None else (inst, c)

    @staticmethod
    def _used(asm) -> set[tuple[str, str]]:
        out = set()
        for c in asm.connections:
            out.add((c.female, c.female_conn))
        return out

    def _part_def(self, name: str):
        try:
            return self.catalog.get(name)
        except KeyError:
            return None

    # --- adding parts ---------------------------------------------------------------------

    def add_first(self, part: str, pid: str | None = None, color: str | None = None) -> Outcome:
        """Put the first part in an empty model. It becomes the anchor."""
        doc = self.document()
        if doc.parts:
            return self._fail("The model already has parts. Click a connector on it to attach this part.")
        if self._part_def(part) is None:
            return self._fail(f"There's no part named '{part}' in the catalog.")
        pid = pid or self._new_id(doc, part)
        try:
            text = tdltext.add_part(self.text, pid, part, color)
        except tdltext.TextError as e:
            return self._fail(str(e))
        self.last = None
        return self._done(text, part=pid)

    def connect(
        self,
        part: str,
        conn: str,
        target: str,
        pid: str | None = None,
        color: str | None = None,
        at: float | None = None,
    ) -> Outcome:
        """Add ``part`` with its connector ``conn`` joined to ``target`` ("id.connector").

        ``at`` is the station on whichever of the two connectors is an axle or pin, in
        studs from its end A."""
        pdef = self._part_def(part)
        if pdef is None:
            return self._fail(f"There's no part named '{part}' in the catalog.")
        c_new = pdef.connector(conn)
        if c_new is None:
            return self._fail(f"{part} has no connector '{conn}'.")
        before = self.placed()
        asm = before.assembly
        hit = self._resolve(asm, target)
        if hit is None:
            return self._fail(f"There's no connector '{target}' on the model.")
        t_inst, t_conn = hit
        doc = self.document()
        pid = pid or self._new_id(doc, part)
        if pid in doc.parts or pid in asm.instances:
            return self._fail(f"The model already has a part named '{pid}'.")
        new_ref = f"{pid}.{conn}"

        index = None
        extend = self._extension(doc, asm, target, c_new)
        if extend is not None:
            index, stmt = extend
            stmt = dict(stmt)
            stmt["stack"] = list(stmt.pop("join", None) or stmt.pop("stack")) + [new_ref]
            axes: tuple[str, ...] = ()
        else:
            stmt, axes = self._statement(new_ref, c_new, target, t_conn, at)
            if stmt is None:
                return self._fail(axes)  # axes holds the message here

        try:
            text = tdltext.add_part(self.text, pid, part, color)
            if index is None:
                text = tdltext.add_statement(text, stmt)
                index = len(self.document(text).statements) - 1
            else:
                line = self.document(text).statements[index].line
                text = tdltext.replace_statement(text, line, stmt)
        except tdltext.TextError as e:
            return self._fail(str(e))

        last = LastConnection(index, stmt, pid, axes, _errors(asm))
        res = self.placed(text)
        bad = _new_errors(last.errors, res.assembly)
        if bad and axes:
            # The plain statement doesn't fit. Use the first option set that does.
            self.last = last
            fits = self._fits(last, text)
            if fits:
                last.opts = fits[0].opts
                text = self._with_opts(text, last, fits[0].opts)
                bad = []
        if bad:
            self.last = None
            return self._fail(self._explain(bad[0]), _diag(bad[0]))
        self.last = last
        return self._done(text, part=pid)

    def _statement(self, new_ref, c_new, target, t_conn, at):
        """The statement that joins a new part's connector to ``target``, and the options
        that can be cycled for it. On a mismatch, (None, message)."""
        g_new, g_t = c_new.gender, t_conn.gender
        holes = (cn.PIN_HOLE, cn.AXLE_HOLE)
        if c_new.kind in holes and t_conn.kind in holes:
            return {"join": [target, new_ref]}, ("angle", "side")
        if g_new == "M" and g_t == "F":
            male, female = c_new, t_conn
            stmt = {"insert": new_ref, "into": target}
        elif g_new == "F" and g_t == "M":
            male, female = t_conn, c_new
            stmt = {"mount": new_ref, "on": target}
        else:
            return None, (
                f"A {c_new.kind.replace('_', ' ')} can't join a {t_conn.kind.replace('_', ' ')}. "
                "Pick a connector that fits."
            )
        joint = JOINTS.get((male.kind, female.kind))
        if joint is None:
            msg = f"A {male.kind.replace('_', ' ')} doesn't fit a {female.kind.replace('_', ' ')}."
            if male.kind == cn.PIN and female.kind == cn.AXLE_HOLE:
                msg += " Use an axle-pin with its axle end in the axle hole."
            return None, msg
        if at is not None:
            stmt["at"] = round(float(at) * 2) / 2
        if male.kind == cn.STUD_KIND and female.kind == cn.ANTISTUD:
            return stmt, ("angle",)
        if joint == "fixed":
            return stmt, ("spin", "side")
        return stmt, ("angle", "side")

    def _extension(self, doc, asm, target: str, c_new):
        """A join or stack whose pin ends in ``target`` and still has a free half: the new
        part goes on that half, and the statement becomes a stack."""
        if c_new.kind not in (cn.PIN_HOLE, cn.AXLE_HOLE):
            return None
        for i, st in enumerate(doc.statements):
            if st.kind not in ("join", "stack"):
                continue
            refs = st.data.get(st.kind)
            if not isinstance(refs, list) or not refs or str(refs[-1]) != target:
                continue
            kinds = []
            for r in refs:
                hit = self._resolve(asm, str(r))
                if hit is None:
                    return None
                kinds.append(hit[1].kind)
            pin = self._part_def(str(st.data.get("with") or default_with(kinds)))
            if pin is None:
                return None
            males = [c for c in pin.connectors if c.gender == "M"]
            if len(males) == 1 and males[0].kind == cn.AXLE:
                room = int(math.floor(males[0].studs + 1e-6))
            else:
                room = len(males)
            if room > len(refs):
                data = {k: v for k, v in st.data.items()}
                if st.kind == "join" and "with" not in data:
                    data["with"] = pin.name
                return i, data
        return None

    # --- pins through holes on the model ----------------------------------------------------

    def pin(self, holes: list[str], with_: str | None = None, pid: str | None = None) -> Outcome:
        """Put a pin or axle through holes already on the model.

        With one hole, the free holes lined up with it are found, nearest first, up to the
        pin's length (2 holes when ``with_`` isn't given). When holes line up on both sides,
        the nearer side is used (the hole's positive side on a tie) and Flip switches to the
        other. When nothing lines up and ``with_`` is given, the pin goes into the hole as a
        new part by its first half.

        With two or more holes, the pin goes through them in that order, lined up or not, and
        the solver turns the parts until they line up."""
        asm = self.placed().assembly
        used = self._used(asm)
        found = []
        for ref in holes:
            hit = self._resolve(asm, ref)
            if hit is None or hit[1].kind not in (cn.PIN_HOLE, cn.AXLE_HOLE):
                return self._fail(f"'{ref}' isn't a hole on the model.")
            if (hit[0].id, hit[1].name) in used:
                return self._fail(
                    f"{self._name(asm, hit[0].id)} already has something in {hit[1].name}."
                )
            found.append((ref, hit[0], hit[1]))
        if len(found) == 1:
            chains = self._lined_up(asm, found[0], used, with_)
            if not chains:
                if not with_:
                    return self._fail(
                        "No free hole lines up with that one. Click the other holes the pin "
                        "goes through, or pick a pin from the list to put one in this hole."
                    )
                return self._insert_pin(found[0][0], with_, pid)
            alts = [self._pin_stmt(found + chain, with_) for chain in chains]
        else:
            stmt = self._pin_stmt(found, with_)
            other = dict(stmt)
            if "side" in other:
                other.pop("side")
            else:
                other["side"] = "-"
            alts = [stmt, other]
        errors = _errors(asm)
        # The loop solver sometimes needs a starting angle to close a pin between two parts
        # that are already placed, so angles are tried after the plain statements.
        tries = [(k, s) for k, s in enumerate(alts)]
        tries += [(k, {**s, "angle": a}) for k, s in enumerate(alts) for a in ANGLES[1:]]
        first_bad = None
        for k, stmt in tries:
            try:
                text = tdltext.add_statement(self.text, stmt)
            except tdltext.TextError as e:
                return self._fail(str(e))
            bad = _new_errors(errors, self.placed(text).assembly)
            if not bad:
                alts[k] = stmt
                break
            first_bad = first_bad or bad[0]
        else:
            return self._fail(self._explain(first_bad), _diag(first_bad))
        index = len(self.document(text).statements) - 1
        if len(found) == 1 and len(alts) > 1:
            self.last = LastConnection(index, stmt, "", ("side",), errors, alts=alts, alt=k)
        else:
            self.last = None
        return self._done(text)

    def _pin_stmt(self, found: list, with_: str | None) -> dict:
        refs = [f[0] for f in found]
        kinds = [f[2].kind for f in found]
        stmt: dict = {"join" if len(refs) == 2 else "stack": refs}
        if with_ and with_ != default_with(kinds):
            stmt["with"] = with_
        first = found[0][1].matrix @ found[0][2].frame()
        second = found[1][1].matrix @ found[1][2].frame()
        if float((second[:3, 3] - first[:3, 3]) @ first[:3, 2]) < 0:
            stmt["side"] = "-"
        return stmt

    def _lined_up(self, asm, first, used, with_) -> list[list]:
        """Chains of free holes on the line of ``first``'s axis, one for each side that has
        any, the preferred side first. Each hole is within about a stud of the one before."""
        _, inst, c = first
        f = inst.matrix @ c.frame()
        p0, ax = f[:3, 3], f[:3, 2]
        cands = []
        for other in asm.placed():
            if other.hidden or other.auto:
                continue
            for oc in other.part.connectors:
                if oc.kind not in (cn.PIN_HOLE, cn.AXLE_HOLE):
                    continue
                if (other.id, oc.name) in used or other.id == inst.id:
                    continue
                g = other.matrix @ oc.frame()
                if abs(abs(float(g[:3, 2] @ ax)) - 1) > 1e-3:
                    continue
                d = g[:3, 3] - p0
                t = float(d @ ax)
                if np.linalg.norm(d - t * ax) > AXIS_TOL or abs(t) < 1:
                    continue
                cands.append((t, f"{other.id}.{oc.name}", other, oc))
        limit = 2
        if with_:
            pdef = self._part_def(with_)
            if pdef is not None:
                males = [m for m in pdef.connectors if m.gender == "M"]
                if len(males) == 1 and males[0].kind == cn.AXLE:
                    limit = int(math.floor(males[0].studs + 1e-6))
                else:
                    limit = len(males)
        out = []
        for sign in (1, -1):
            side = sorted((x for x in cands if x[0] * sign > 0), key=lambda x: abs(x[0]))
            chain, last = [], 0.0
            for t, ref, o, oc in side:
                if abs(t) - last > HOLE_GAP:
                    break
                if any(o.id == x[1].id for x in chain):
                    continue
                chain.append((ref, o, oc))
                last = abs(t)
                if len(chain) + 1 >= limit:
                    break
            if chain:
                out.append((abs(side[0][0]), -sign, chain))
        out.sort(key=lambda x: (round(x[0]), x[1]))
        return [x[2] for x in out]
    def _insert_pin(self, hole: str, part: str, pid: str | None) -> Outcome:
        pdef = self._part_def(part)
        if pdef is None:
            return self._fail(f"There's no part named '{part}' in the catalog.")
        males = sorted((c for c in pdef.connectors if c.gender == "M"), key=lambda c: c.name)
        if not males:
            return self._fail(f"{part} has no pin or axle to put in a hole.")
        conn = "a" if pdef.connector("a") is not None else males[0].name
        return self.connect(part, conn, hole, pid=pid)

    # --- options of the last connection ------------------------------------------------------

    def _with_opts(self, text: str, last: LastConnection, opts: dict) -> str:
        line = self.document(text).statements[last.index].line
        return tdltext.replace_statement(text, line, _opts_stmt(last.stmt, opts))

    def _candidates(self, last: LastConnection) -> list[dict]:
        sides = ("+", "-") if "side" in last.axes else ("+",)
        angles = ANGLES if "angle" in last.axes else (0,)
        spins = ANGLES if "spin" in last.axes else (0,)
        return [
            {"side": s, "angle": a, "spin": p}
            for s, a, p in itertools.product(sides, angles, spins)
        ]

    def _fits(self, last: LastConnection, text: str | None = None) -> list[Fit]:
        if last.fits is not None:
            return last.fits
        text = self.text if text is None else text
        fits, seen = [], set()
        for opts in self._candidates(last):
            cand = self._with_opts(text, last, opts)
            asm = self.placed(cand).assembly
            if _new_errors(last.errors, asm):
                continue
            inst = asm.instances.get(last.part)
            if inst is None or inst.matrix is None:
                continue
            key = tuple(np.round(inst.matrix, 2).ravel())
            if key in seen:
                continue
            seen.add(key)
            fits.append(Fit(opts, key))
        last.fits = fits
        return fits

    def fits(self) -> dict:
        """How many option sets fit the last connection, and which one is in use."""
        if self.last is None or not self.last.axes:
            return {"n": 0, "of": 0, "axes": []}
        if self.last.alts:
            return {"n": self.last.alt + 1, "of": len(self.last.alts), "axes": ["side"],
                    "opts": {}, "part": ""}
        fits = self._fits(self.last)
        cur = self._current(fits)
        return {
            "n": cur + 1 if cur is not None else 0,
            "of": len(fits),
            "axes": [a for a in self.last.axes if len({f.opts[a] for f in fits}) > 1],
            "opts": dict(self.last.opts),
            "part": self.last.part,
        }

    def _current(self, fits: list[Fit]) -> int | None:
        want = {"side": "+", "angle": 0, "spin": 0, **self.last.opts}
        for i, f in enumerate(fits):
            if f.opts == want:
                return i
        return None

    def _apply_fit(self, fit: Fit) -> Outcome:
        text = self._with_opts(self.text, self.last, fit.opts)
        self.last.opts = {k: v for k, v in fit.opts.items() if v not in ("+", 0)}
        return self._done(text, replace=True, part=self.last.part)

    def fit(self, step: int = 1) -> Outcome:
        if self.last is None or not self.last.axes:
            return self._fail("Connect a part first. The fit options belong to the last connection.")
        if self.last.alts:
            return self._next_alt(step)
        fits = self._fits(self.last)
        if len(fits) < 2:
            return self._fail("The last connection fits only one way.")
        cur = self._current(fits) or 0
        return self._apply_fit(fits[(cur + step) % len(fits)])

    def _cycle(self, axis: str) -> Outcome:
        if self.last is None or axis not in self.last.axes:
            names = {"angle": "turn on its axle", "side": "flip", "spin": "spin in its hole"}
            return self._fail(f"The last connection can't {names[axis]}.")
        if self.last.alts:
            return self._next_alt(1)
        fits = self._fits(self.last)
        cur = self._current(fits)
        if cur is None or len(fits) < 2:
            return self._fail("The last connection fits only one way.")
        now = fits[cur].opts
        order = [fits[(cur + k) % len(fits)] for k in range(1, len(fits))]
        same_rest = [
            f for f in order
            if f.opts[axis] != now[axis] and all(f.opts[k] == now[k] for k in now if k != axis)
        ]
        pick = same_rest or [f for f in order if f.opts[axis] != now[axis]]
        if not pick:
            return self._fail("No other option fits for the last connection.")
        if same_rest and axis in ("angle", "spin"):
            # Step to the next angle, not the next one in list order.
            pick.sort(key=lambda f: (f.opts[axis] - now[axis]) % 360)
        return self._apply_fit(pick[0])

    def _next_alt(self, step: int) -> Outcome:
        last = self.last
        n = len(last.alts)
        for k in range(1, n):
            i = (last.alt + step * k) % n
            line = self.document().statements[last.index].line
            text = tdltext.replace_statement(self.text, line, last.alts[i])
            if not _new_errors(last.errors, self.placed(text).assembly):
                last.alt = i
                last.stmt = last.alts[i]
                return self._done(text, replace=True)
        return self._fail("The pin fits only one way.")

    def rotate(self) -> Outcome:
        return self._cycle("angle")

    def flip(self) -> Outcome:
        return self._cycle("side")

    def spin(self) -> Outcome:
        return self._cycle("spin")

    def set_with(self, part: str) -> Outcome:
        """Change the pin or axle of the last connection when it's a join."""
        if self.last is None or not ({"join", "stack"} & set(self.last.stmt)):
            return self._fail("The last connection doesn't use a separate pin.")
        if self._part_def(part) is None:
            return self._fail(f"There's no part named '{part}' in the catalog.")
        stmt = dict(self.last.stmt)
        stmt["with"] = part
        old = self.last.stmt
        self.last.stmt = stmt
        self.last.fits = None
        if self.last.alts:
            self.last.alts = [{**a, "with": part} for a in self.last.alts]
            line = self.document().statements[self.last.index].line
            text = tdltext.replace_statement(self.text, line, self.last.alts[self.last.alt])
        else:
            text = self._with_opts(self.text, self.last, self.last.opts)
        asm = self.placed(text).assembly
        bad = _new_errors(self.last.errors, asm)
        if bad:
            self.last.stmt = old
            return self._fail(self._explain(bad[0]), _diag(bad[0]))
        return self._done(text, replace=True, part=self.last.part)

    # --- imports ---------------------------------------------------------------------------

    def import_model(self, path: str, name: str) -> Outcome:
        """Add the TDL file ``path`` (relative to this file) as the subassembly ``name``.

        In a file with no parts of its own, the subassembly's anchor becomes the anchor, so
        the imported model is the base to build on."""
        doc = self.document()
        if not re.match(r"^[A-Za-z_][\w-]*$", name):
            return self._fail("A subassembly name uses letters, digits, '_' and '-'.")
        if name in doc.subassemblies or name in doc.parts:
            return self._fail(f"The model already has something named '{name}'.")
        try:
            text = tdltext.add_import(self.text, name, path)
            text = tdltext.add_statement(text, {"use": name, "as": name})
        except tdltext.TextError as e:
            return self._fail(str(e))
        if not doc.parts and doc.anchor is None:
            res = self.placed(text).assembly
            unit = res.units.get(f"{name}/")
            if unit:
                text = tdltext.set_anchor(text, unit)
        res = self.placed(text)
        bad = _new_errors(_errors(self.placed().assembly), res.assembly)
        if bad:
            return self._fail(self._explain(bad[0]), _diag(bad[0]))
        self.last = None
        return self._done(text)

    # --- deleting --------------------------------------------------------------------------

    def held_by(self, pid: str) -> list[str]:
        """Parts that are connected to the anchor only through ``pid``."""
        asm = self.placed().assembly
        graph: dict[str, set[str]] = {i: set() for i in asm.instances}
        for c in asm.connections:
            graph[c.male].add(c.female)
            graph[c.female].add(c.male)
        anchor = asm.anchor or next(iter(asm.instances), None)
        if anchor is None or anchor == pid:
            return sorted(i for i in asm.instances if i != pid and not asm.instances[i].auto)
        seen, todo = {anchor}, deque([anchor])
        while todo:
            a = todo.popleft()
            for b in graph[a]:
                if b != pid and b not in seen:
                    seen.add(b)
                    todo.append(b)
        before = self._reachable(graph, anchor)
        return sorted(
            i for i in asm.instances
            if i != pid and i not in seen and i in before and not asm.instances[i].auto
        )

    @staticmethod
    def _reachable(graph, start) -> set[str]:
        seen, todo = {start}, deque([start])
        while todo:
            a = todo.popleft()
            for b in graph[a]:
                if b not in seen:
                    seen.add(b)
                    todo.append(b)
        return seen

    def delete_part(self, pid: str, confirm: bool = False) -> Outcome:
        doc = self.document()
        if pid not in doc.parts:
            if "/" in pid:
                return self._fail("That part comes from an imported file. Open that file to change it.")
            return self._fail(f"There's no part named '{pid}' in this file.")
        held = [h for h in self.held_by(pid) if h in doc.parts]
        if held and not confirm:
            return Outcome(
                False,
                self.text,
                f"{len(held) + 1} parts will be deleted.",
                confirm={"part": pid, "also": held},
            )
        gone = {pid, *held}
        lines = []
        for st in doc.statements:
            if _mentions(st.data, gone):
                lines.append(st.line)
        for g in gone:
            lines.append(doc.parts[g].line)
        text = self.text
        for line in sorted((x for x in lines if x), reverse=True):
            text = tdltext.remove_item(text, line)
        if doc.anchor in gone:
            text = tdltext.set_anchor(text, None)
        ports = dict((doc.electronics or {}).get("ports") or {})
        if any(str(v) in gone for v in ports.values()):
            elec = dict(doc.electronics)
            elec["ports"] = {k: v for k, v in ports.items() if str(v) not in gone}
            if not elec["ports"]:
                elec.pop("ports")
            text = tdltext.set_electronics(text, elec)
        self.last = None
        return self._done(text)

    # --- ports ------------------------------------------------------------------------------

    def devices(self) -> list[dict]:
        """Motors and sensors in the model, with the port each is on."""
        asm = self.placed().assembly
        doc = self.document()
        ports = {str(v): str(k) for k, v in ((doc.electronics or {}).get("ports") or {}).items()}
        out = []
        for inst in asm.instances.values():
            if inst.part.kind not in ("motor", "sensor"):
                continue
            out.append(
                {
                    "id": inst.id,
                    "part": inst.part.name,
                    "kind": inst.part.kind,
                    "title": inst.part.title,
                    "port": ports.get(inst.id),
                }
            )
        return out

    def set_port(self, letter: str | None, device: str) -> Outcome:
        """Put ``device`` on hub port ``letter``, or take it off its port with None."""
        if letter is not None and letter not in PORTS:
            return self._fail("Ports are A to F.")
        devs = {d["id"]: d for d in self.devices()}
        if device not in devs:
            return self._fail(f"'{device}' isn't a motor or sensor in this model.")
        doc = self.document()
        elec = dict(doc.electronics or {})
        ports = {str(k): str(v) for k, v in (elec.get("ports") or {}).items()}
        ports = {k: v for k, v in ports.items() if v != device}
        message = ""
        if letter is not None:
            old = ports.get(letter)
            if old and old != device:
                message = f"Port {letter} had {old}. {old} now has no port."
            ports[letter] = device
        if ports:
            elec["ports"] = dict(sorted(ports.items()))
        else:
            elec.pop("ports", None)
        text = tdltext.set_electronics(self.text, elec)
        self.last = None
        return self._done(text, message)

    # --- messages ---------------------------------------------------------------------------

    def _name(self, asm, pid: str) -> str:
        inst = asm.instances.get(pid)
        return f"{inst.part.title or inst.part.name} '{pid}'" if inst else f"'{pid}'"

    def _explain(self, d) -> str:
        return d.message + (f" {d.fix}" if d.fix else "")


def _mentions(data, ids: set[str]) -> bool:
    if isinstance(data, dict):
        return any(_mentions(v, ids) for v in data.values())
    if isinstance(data, list):
        return any(_mentions(v, ids) for v in data)
    if isinstance(data, str):
        return data.split(".", 1)[0] in ids
    return False
