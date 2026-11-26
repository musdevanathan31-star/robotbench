"""Turn a parsed TDL document into placed parts.

Expansion turns every statement into plain male-to-female connections: ``join`` and
``stack`` create an unnamed pin or axle, ``mount`` is ``insert`` written from the female
side, and ``use`` copies a subassembly's parts under the prefix ``<name>/``.

Placement walks the connection graph breadth-first from the anchor. A connection fixes the
male connector's frame at a station against the female connector's frame:

    male_frame = female_frame @ Rz(theta) @ Flip(sigma)

``theta`` is ``spin + angle`` in degrees. ``sigma`` is +1 when the male axis points the
same way as the female axis. When the author gives no direction, sigma puts the moving part
(the one named first in the statement) on the ``side`` of the fixed connector, "+" by
default. Every frame's x axis is the connector's reference direction, so ``angle: 0``
lines the moving part up with the part it attaches to.
"""

from __future__ import annotations

import math
from collections import defaultdict, deque
from dataclasses import dataclass, field

import numpy as np

from robotbench.ldraw.colors import ColorTable, lookup
from robotbench.parts import connectors as cn
from robotbench.parts.catalog import Catalog, PartDef, default_catalog
from robotbench.parts.connectors import Connector
from robotbench.tdl.diagnostics import Diagnostic
from robotbench.tdl.parse import Document, PartDecl, Stmt, SubDef, parse_file, parse_text

POS_TOL = 0.5  # LDU
ANG_TOL = math.radians(0.5)
DEFAULT_COLOR = 71  # light bluish gray
SUGGEST_LIMIT = 20  # unknown names that get "Did you mean" suggestions

JOINTS = {
    (cn.AXLE, cn.AXLE_HOLE): "fixed",
    (cn.AXLE, cn.PIN_HOLE): "revolute",
    (cn.PIN, cn.PIN_HOLE): "revolute",
    (cn.BALL, cn.SOCKET): "spherical",
    (cn.RIM, cn.TIRE): "fixed",
    (cn.STUD_KIND, cn.PIN_HOLE): "revolute",
    (cn.STUD_KIND, cn.ANTISTUD): "revolute",
}


@dataclass
class Instance:
    id: str
    part: PartDef
    color: int
    path: str
    line: int | None
    matrix: np.ndarray | None = None  # part frame in model coordinates (LDU, LDraw axes)
    auto: bool = False  # created by join or stack
    step: int = 0
    place_step: int = 0  # build step of the part's own 'place' statement, if any
    hidden: bool = False

    def world(self, c: Connector, station: float | None = None) -> np.ndarray:
        return self.matrix @ c.frame(station)

    def centroid(self) -> np.ndarray:
        return self.part.params.get("_centroid", np.zeros(3))


@dataclass
class Connection:
    male: str  # instance id
    male_conn: str
    station: float
    female: str
    female_conn: str
    mover: str  # instance id named first by the author
    side: int = 1
    theta: float = 0.0  # degrees
    sigma: int | None = None  # fixed by flip or by placement
    slide: bool = False
    drive: bool = False
    path: str = ""
    line: int | None = None
    step: int = 0
    group: int = -1  # connections from one multi-hole insert share a group
    joint: str = ""
    angle: float = 0.0  # the joint's starting angle, part of theta
    placed: bool = False
    theta_given: bool = False  # the author wrote angle or spin
    tree: bool = False  # used to place a part (as opposed to checked afterwards)
    side_given: bool = False  # the author wrote side or flip

    def other(self, inst: str) -> str:
        return self.female if inst == self.male else self.male


@dataclass
class Assembly:
    name: str
    instances: dict[str, Instance] = field(default_factory=dict)
    connections: list[Connection] = field(default_factory=list)
    meshes: list[tuple[str, str, str]] = field(default_factory=list)  # (a, b, path)
    diagnostics: list[Diagnostic] = field(default_factory=list)
    document: Document | None = None
    catalog: Catalog | None = None
    anchor: str | None = None
    units: dict[str, str] = field(default_factory=dict)  # "<alias>/" prefix -> anchor id
    # Pose given with 'use ... pose', and the anchor's own 'place' in its file (or None).
    unit_pose: dict[str, np.ndarray] = field(default_factory=dict)
    unit_file_pose: dict[str, np.ndarray | None] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return not any(d.severity == "error" for d in self.diagnostics)

    def placed(self) -> list[Instance]:
        return [i for i in self.instances.values() if i.matrix is not None]

    def placements(self, include_hidden: bool = False) -> list[tuple[int, np.ndarray, str]]:
        """(color, matrix, LDraw file) for every body of every placed part."""
        out = []
        cols = ColorTable(self.catalog.library.ldconfig) if self.catalog else None
        for inst in self.placed():
            if inst.hidden and not include_hidden:
                continue
            for b in inst.part.bodies:
                color = inst.color
                if b.color is not None and cols is not None:
                    color = lookup(cols, b.color) or color
                out.append((color, inst.matrix @ b.matrix, b.ldraw))
        return out

    def instance_of(self, ref: str) -> Instance | None:
        return self.instances.get(ref)


# --- small math helpers -----------------------------------------------------------------


def _rz(deg: float) -> np.ndarray:
    a = math.radians(deg)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = math.cos(a), -math.sin(a), math.sin(a), math.cos(a)
    return m


FLIP = np.diag([1.0, -1.0, -1.0, 1.0])
_EXACT = np.array([0.0, 0.5, math.sqrt(2) / 2, math.sqrt(3) / 2, 1.0])


def snap(m: np.ndarray) -> np.ndarray:
    """Round rotation entries near 0, 1/2, sqrt(2)/2, sqrt(3)/2 and 1 to exact values."""
    out = m.copy()
    r = out[:3, :3]
    a = np.abs(r)
    idx = np.argmin(np.abs(a[..., None] - _EXACT), axis=-1)
    close = np.abs(a - _EXACT[idx]) < 1e-6
    r[close] = np.sign(r[close]) * _EXACT[idx[close]]
    t = out[:3, 3]
    rt = np.round(t, 3)
    out[:3, 3] = np.where(np.abs(t - rt) < 1e-6, rt, t)
    return out


def relative(sigma: int, theta: float) -> np.ndarray:
    return _rz(theta) @ (FLIP if sigma < 0 else np.eye(4))


def frames_match(a: np.ndarray, b: np.ndarray) -> tuple[bool, float, float]:
    d = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
    r = a[:3, :3].T @ b[:3, :3]
    ang = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    return d <= POS_TOL and ang <= ANG_TOL, d, math.degrees(ang)


# --- references ------------------------------------------------------------------------


class Builder:
    def __init__(self, doc: Document, catalog: Catalog):
        self.doc = doc
        self.cat = catalog
        self.colors = ColorTable(catalog.library.ldconfig)
        self.asm = Assembly(doc.name, document=doc, catalog=catalog)
        self.diags = self.asm.diagnostics
        self.ports: dict[str, dict[str, str]] = {}  # sub instance -> port -> "id.conn"
        self._group = 0
        self._auto = 0
        # Ids that add_part refused for an unknown part type. E103 already names them, so
        # statements that use them add nothing.
        self.dropped: set[str] = set()
        self._suggested = 0
        self._known: dict[str, tuple[int, list[str]]] = {}  # prefix -> (count, sorted ids)
        # Subassembly names visible to the statements being expanded, innermost last, and
        # the subassemblies being expanded, so one that uses itself stops with an error.
        self._scopes: list[dict[str, SubDef]] = [doc.subassemblies]
        self._active: list[SubDef] = []

    def _may_suggest(self) -> bool:
        """True for the first SUGGEST_LIMIT unknown names. A file with thousands of unknown
        names would otherwise spend minutes on close-match searches."""
        self._suggested += 1
        return self._suggested <= SUGGEST_LIMIT

    def _known_ids(self, prefix: str) -> list[str]:
        """Sorted ids declared under prefix, rebuilt only when parts were added."""
        count = len(self.asm.instances)
        hit = self._known.get(prefix)
        if hit is None or hit[0] != count:
            ids = sorted(
                k[len(prefix) :]
                for k in self.asm.instances
                if k.startswith(prefix) and "/" not in k[len(prefix) :]
            )
            hit = self._known[prefix] = (count, ids)
        return hit[1]

    # declarations

    def add_part(self, decl: PartDecl, prefix: str = "", auto: bool = False, step: int = 0):
        iid = prefix + decl.id
        if iid in self.asm.instances:
            self.diags.append(
                Diagnostic("E109", decl.path, f"Part id '{iid}' is used twice.", line=decl.line)
            )
            return None
        try:
            part = self.cat.get(decl.part)
        except KeyError:
            self.dropped.add(iid)
            sugg = self.cat.suggest(decl.part) if self._may_suggest() else []
            fix = (
                f"Did you mean {', '.join(sugg)}?"
                if sugg
                else ("Use a catalog name (robotbench catalog list) or ldraw:<number>.")
            )
            self.diags.append(
                Diagnostic("E103", decl.path, f"Unknown part type '{decl.part}'.", fix, decl.line)
            )
            return None
        if not part.in_catalog:
            self.diags.append(
                Diagnostic(
                    "W504",
                    decl.path,
                    f"'{decl.part}' isn't in the catalog; its connectors come "
                    "from LDraw and LDCad data only.",
                    line=decl.line,
                )
            )
        color = DEFAULT_COLOR
        want = decl.color if decl.color is not None else part.color
        if want is not None:
            code = lookup(self.colors, want)
            if code is None:
                self.diags.append(
                    Diagnostic(
                        "E104",
                        decl.path,
                        f"Unknown color '{want}'.",
                        "Use an LDraw color name such as black, "
                        "dark-bluish-gray or medium-azure, or a code.",
                        decl.line,
                    )
                )
            else:
                color = code
        inst = Instance(
            iid, part, color, decl.path, decl.line, auto=auto, step=step, hidden=decl.hidden
        )
        self.asm.instances[iid] = inst
        return inst

    def resolve(
        self, ref: str, prefix: str, path: str, line: int | None, want: str | None = None
    ) -> tuple[Instance, Connector, float | None] | None:
        """Instance, connector and implied station for 'id' or 'id.connector'."""
        ref = str(ref).strip()
        pid, _, cname = ref.partition(".")
        full = prefix + pid
        if full in self.ports and cname in self.ports[full]:
            target = self.ports[full][cname]
            return self.resolve(target, "", path, line, want)
        inst = self.asm.instances.get(full)
        if inst is None:
            if full in self.dropped:
                return None
            import difflib

            close = (
                difflib.get_close_matches(pid, self._known_ids(prefix), n=3)
                if self._may_suggest()
                else []
            )
            fix = f"Did you mean {', '.join(close)}?" if close else "Declare it under 'parts'."
            self.diags.append(Diagnostic("E105", path, f"Unknown part id '{pid}'.", fix, line))
            return None
        part = inst.part
        station = None
        if not cname:
            c = self._default_connector(part, want)
            if c is None:
                kinds = "male" if want == "M" else "female" if want == "F" else ""
                self.diags.append(
                    Diagnostic(
                        "E106",
                        path,
                        f"Part '{pid}' ({part.name}) has no single {kinds} connector "
                        "to use by default.",
                        f"Name one: {_names(part, want)}.",
                        line,
                    )
                )
                return None
            return inst, c, None
        if cname in ("end_a", "end_b"):
            axles = [c for c in part.connectors if c.kind == cn.AXLE]
            if len(axles) == 1:
                c = axles[0]
                return inst, c, 0.0 if cname == "end_a" else c.studs
        c = part.connector(cname)
        if c is None:
            self.diags.append(
                Diagnostic(
                    "E106",
                    path,
                    f"Unknown connector '{cname}' on {part.name} '{pid}'.",
                    f"Valid: {_names(part, want)}.",
                    line,
                )
            )
            return None
        return inst, c, station

    @staticmethod
    def _default_connector(part: PartDef, want: str | None) -> Connector | None:
        cs = [c for c in part.connectors if c.kind != cn.GEAR]
        if want:
            cs = [c for c in cs if c.gender == want]
        # Holes come before the antistuds and ball cups a part also has, so `mount: plate`
        # still means a round plate's axle hole. A tile with one antistud still gets it.
        holes = [c for c in cs if c.kind not in (cn.ANTISTUD, cn.SOCKET)]
        if holes:
            cs = holes
        if len(cs) == 1:
            return cs[0]
        axles = [c for c in cs if c.kind == cn.AXLE]
        if want == "M" and len(axles) == 1:
            return axles[0]
        if want == "M" and any(c.name == "a" for c in cs):
            return next(c for c in cs if c.name == "a")
        if want == "F":
            center = [c for c in cs if "center" in c.aliases]
            if center:
                return center[0]
        return None

    # statements

    def expand(self, stmts: list[Stmt], prefix: str = "") -> None:
        for st in stmts:
            handler = getattr(self, f"_st_{st.kind}")
            handler(st, prefix)

    def _options(self, st: Stmt) -> dict | None:
        d = st.data
        out = {"side": 1, "theta": 0.0, "angle": 0.0, "flip": None, "slide": False, "drive": False}
        side = d.get("side", "+")
        if str(side) not in ("+", "-", "1", "-1"):
            self.diags.append(
                Diagnostic("E108", st.path, f"side must be '+' or '-', not {side!r}.", line=st.line)
            )
            return None
        out["side"] = -1 if str(side) in ("-", "-1") else 1
        try:
            spin = float(d.get("spin", 0) or 0)
            angle = float(d.get("angle", 0) or 0)
        except (TypeError, ValueError):
            self.diags.append(
                Diagnostic(
                    "E108", st.path, "spin and angle must be numbers of degrees.", line=st.line
                )
            )
            return None
        out["theta"] = spin + angle
        out["angle"] = angle
        out["spin"] = spin
        if "flip" in d:
            out["flip"] = bool(d["flip"])
        out["theta_given"] = "angle" in d or "spin" in d
        out["side_given"] = "side" in d or "flip" in d
        out["slide"] = bool(d.get("slide", False))
        out["drive"] = bool(d.get("drive", False))
        return out

    def _stations(self, st: Stmt, n: int) -> list[float | None] | None:
        at = st.data.get("at")
        if at is None:
            return [None] * n
        vals = at if isinstance(at, list) else [at]
        if len(vals) != n:
            self.diags.append(
                Diagnostic(
                    "E108",
                    st.path,
                    f"'at' has {len(vals)} value(s) for {n} hole(s).",
                    f"Give one station per hole, for example at: {list(range(1, n + 1))}.",
                    st.line,
                )
            )
            return None
        try:
            return [float(v) for v in vals]
        except (TypeError, ValueError):
            self.diags.append(
                Diagnostic("E108", st.path, "'at' must be a number of studs.", line=st.line)
            )
            return None

    def _connect(self, male, female, station, mover, opts, st: Stmt, group: int = -1):
        m_inst, m_conn, m_station = male
        f_inst, f_conn, _ = female
        if m_conn.gender != "M" or f_conn.gender != "F":
            # Let authors write the pair either way round.
            if m_conn.gender == "F" and f_conn.gender == "M":
                m_inst, m_conn, f_inst, f_conn = f_inst, f_conn, m_inst, m_conn
                m_station = female[2]
            else:
                self.diags.append(
                    Diagnostic(
                        "E201",
                        st.path,
                        f"{m_inst.id}.{m_conn.name} ({m_conn.kind}) can't join "
                        f"{f_inst.id}.{f_conn.name} ({f_conn.kind}).",
                        "Join a male connector (pin, axle, stud, ball) to a female one "
                        "(pin_hole, axle_hole, antistud, socket).",
                        st.line,
                    )
                )
                return None
        joint = JOINTS.get((m_conn.kind, f_conn.kind))
        if joint is None:
            fix = None
            if m_conn.kind == cn.PIN and f_conn.kind == cn.AXLE_HOLE:
                fix = "A pin doesn't fit an axle hole. Use an axle-pin with its axle end here."
            self.diags.append(
                Diagnostic(
                    "E201",
                    st.path,
                    f"A {m_conn.kind} ({m_inst.id}.{m_conn.name}) doesn't fit a "
                    f"{f_conn.kind} ({f_inst.id}.{f_conn.name}).",
                    fix,
                    st.line,
                )
            )
            return None
        if station is None:
            station = m_station
        if station is None:
            station = m_conn.studs / 2
            if m_conn.kind == cn.AXLE and m_conn.studs > 1.01 and f_conn.kind in cn.FEMALE_KINDS:
                self.diags.append(
                    Diagnostic(
                        "W505",
                        st.path,
                        f"No 'at' given, so {m_inst.id}'s axle sits in "
                        f"{f_inst.id}.{f_conn.name} at its middle, station {station:g}.",
                        "Add 'at: <studs from end A>'.",
                        st.line,
                    )
                )
        if station < -0.01 or station > m_conn.studs + 0.01:
            self.diags.append(
                Diagnostic(
                    "E202",
                    st.path,
                    f"Station {station:g} is outside {m_inst.id}.{m_conn.name}, "
                    f"which runs from 0 to {m_conn.studs:g} studs.",
                    None,
                    st.line,
                )
            )
            return None
        if joint == "fixed" and m_conn.kind == cn.AXLE and opts["theta"] % 90:
            self.diags.append(
                Diagnostic(
                    "E204",
                    st.path,
                    f"An axle in an axle hole turns only in 90-degree steps; got "
                    f"{opts['theta']:g}.",
                    "Use spin: 0, 90, 180 or 270.",
                    st.line,
                )
            )
        sigma = None
        if opts["flip"] is not None:
            sigma = -1 if opts["flip"] else 1
        side_given = opts.get("side_given", False)
        if m_conn.kind == cn.STUD_KIND and f_conn.kind == cn.ANTISTUD:
            # A stud seats one way only: the part with the antistud sits on the stud's side.
            sigma, side_given = 1, True
        c = Connection(
            m_inst.id,
            m_conn.name,
            float(station),
            f_inst.id,
            f_conn.name,
            mover.id,
            side=opts["side"],
            theta=opts["theta"],
            sigma=sigma,
            slide=opts["slide"],
            drive=opts["drive"],
            path=st.path,
            line=st.line,
            step=st.step,
            group=group,
            joint="prismatic" if (joint == "revolute" and opts["slide"]) else joint,
            angle=opts["angle"],
            theta_given=opts.get("theta_given", False),
            side_given=side_given,
        )
        self.asm.connections.append(c)
        return c

    def _st_insert(self, st: Stmt, prefix: str) -> None:
        d = st.data
        opts = self._options(st)
        if opts is None:
            return
        if "into" not in d:
            self.diags.append(
                Diagnostic("E107", st.path, "insert needs 'into: <part>.<hole>'.", line=st.line)
            )
            return
        male = self.resolve(d["insert"], prefix, st.path, st.line, "M")
        targets = d["into"] if isinstance(d["into"], list) else [d["into"]]
        stations = self._stations(st, len(targets))
        if male is None or stations is None:
            return
        group = -1
        if len(targets) > 1:
            self._group += 1
            group = self._group
        for t, s in zip(targets, stations, strict=True):
            f = self.resolve(t, prefix, st.path, st.line, "F")
            if f is None:
                continue
            self._connect(male, f, s, male[0], opts, st, group)

    def _st_mount(self, st: Stmt, prefix: str) -> None:
        d = st.data
        opts = self._options(st)
        if opts is None:
            return
        if "on" not in d:
            self.diags.append(
                Diagnostic("E107", st.path, "mount needs 'on: <part>'.", line=st.line)
            )
            return
        fem = self.resolve(d["mount"], prefix, st.path, st.line, "F")
        male = self.resolve(d["on"], prefix, st.path, st.line, "M")
        stations = self._stations(st, 1)
        if fem is None or male is None or stations is None:
            return
        self._connect(male, fem, stations[0], fem[0], opts, st)

    def _auto_part(self, st: Stmt, prefix: str, kind_hint: list[Connector]) -> object:
        with_ = st.data.get("with")
        if with_ is None:
            kinds = {c.kind for c in kind_hint}
            if kinds == {cn.PIN_HOLE}:
                with_ = "pin-friction" if len(kind_hint) == 2 else "pin-3-friction"
            elif kinds == {cn.AXLE_HOLE}:
                with_ = f"axle-{max(2, len(kind_hint))}"
            else:
                with_ = "axle-pin-friction"
        self._auto += 1
        decl = PartDecl(f"_{st.kind}{self._auto}", str(with_), None, st.path, st.line)
        return self.add_part(decl, prefix, auto=True, step=st.step)

    def _st_join(self, st: Stmt, prefix: str) -> None:
        refs = st.data.get("join")
        if not isinstance(refs, list) or len(refs) != 2:
            self.diags.append(
                Diagnostic(
                    "E107",
                    st.path,
                    "join needs two connectors, join: [a.hole[1], b.hole[1]].",
                    line=st.line,
                )
            )
            return
        self._through(st, prefix, refs)

    def _st_stack(self, st: Stmt, prefix: str) -> None:
        refs = st.data.get("stack")
        if not isinstance(refs, list) or len(refs) < 2:
            self.diags.append(
                Diagnostic(
                    "E107", st.path, "stack needs a list of two or more holes.", line=st.line
                )
            )
            return
        self._through(st, prefix, refs)

    def _through(self, st: Stmt, prefix: str, refs: list) -> None:
        """join and stack: an unnamed pin or axle through holes in order."""
        opts = self._options(st)
        if opts is None:
            return
        holes = [self.resolve(r, prefix, st.path, st.line, "F") for r in refs]
        if any(h is None for h in holes):
            return
        pin = self._auto_part(st, prefix, [h[1] for h in holes])
        if pin is None:
            return
        males = [c for c in pin.part.connectors if c.gender == "M"]
        males.sort(key=lambda c: float(c.center @ c.axis))
        plan: list[tuple[Connector, float]] = []
        if len(males) == 1 and males[0].kind == cn.AXLE:
            ax = males[0]
            for k in range(len(holes)):
                plan.append((ax, k + 0.5))
        else:
            axle = [c for c in males if c.kind == cn.AXLE]
            pins = [c for c in males if c.kind == cn.PIN]
            if len(holes) == 2 and axle and pins:
                # Put the axle end in the axle hole when there is one.
                a_first = holes[0][1].kind == cn.AXLE_HOLE
                order = [axle[0], pins[-1]] if a_first else [pins[-1], axle[0]]
                plan = [(c, c.studs / 2) for c in order]
            else:
                plan = [(c, c.studs / 2) for c in males[: len(holes)]]
        if len(plan) < len(holes):
            self.diags.append(
                Diagnostic(
                    "E107",
                    st.path,
                    f"{pin.part.name} is too short for {len(holes)} holes.",
                    "Use a longer pin or axle in 'with'.",
                    st.line,
                )
            )
            return
        self._group += 1
        for k, (h, (c, s)) in enumerate(zip(holes, plan, strict=False)):
            o = dict(opts)
            if k == 0:
                o["theta"], o["angle"] = 0.0, 0.0
                o["theta_given"] = False
                mover = pin
            else:
                mover = h[0]
                o["side"] = 1
            self._connect((pin, c, None), h, s, mover, o, st, self._group)

    def _st_place(self, st: Stmt, prefix: str) -> None:
        ref = st.data.get("place")
        inst = self.asm.instances.get(prefix + str(ref))
        if inst is None:
            self.resolve(str(ref), prefix, st.path, st.line)
            return
        pose = st.data.get("pose") or {}
        try:
            pos = np.array(pose.get("pos", [0, 0, 0]), float) * cn.STUD
            rot = np.array(pose.get("rot", [0, 0, 0]), float)
        except (TypeError, ValueError):
            self.diags.append(
                Diagnostic(
                    "E108",
                    st.path,
                    "pose needs pos: [x, y, z] in studs and rot: [rx, ry, rz] in degrees.",
                    line=st.line,
                )
            )
            return
        m = np.eye(4)
        m[:3, :3] = _euler(rot)
        m[:3, 3] = pos
        inst.matrix = snap(m)
        if st.step:
            inst.place_step = st.step

    def _st_mesh(self, st: Stmt, prefix: str) -> None:
        pair = st.data.get("mesh")
        if not isinstance(pair, list) or len(pair) != 2:
            self.diags.append(
                Diagnostic("E107", st.path, "mesh needs two gears, mesh: [g1, g2].", line=st.line)
            )
            return
        ids = []
        for r in pair:
            pid = str(r).split(".")[0]
            inst = self.asm.instances.get(prefix + pid)
            if inst is None:
                self.resolve(pid, prefix, st.path, st.line)
                return
            if inst.part.gear is None:
                self.diags.append(
                    Diagnostic(
                        "E107", st.path, f"'{pid}' ({inst.part.name}) isn't a gear.", line=st.line
                    )
                )
                return
            ids.append(inst.id)
        self.asm.meshes.append((ids[0], ids[1], st.path))

    def _st_use(self, st: Stmt, prefix: str) -> None:
        name = str(st.data.get("use"))
        # The file that holds the statement first, then the files around it.
        sub = next((s[name] for s in reversed(self._scopes) if name in s), None)
        if sub is None:
            self.diags.append(
                Diagnostic(
                    "E105",
                    st.path,
                    f"Unknown subassembly '{name}'.",
                    f"Defined: {', '.join(self._scopes[-1]) or 'none'}.",
                    st.line,
                )
            )
            return
        if any(s is sub for s in self._active):
            self.diags.append(
                Diagnostic(
                    "E105",
                    st.path,
                    f"Subassembly '{name}' uses itself.",
                    "Give the inner import its own name.",
                    st.line,
                )
            )
            return
        alias = str(st.data.get("as") or name)
        inner = prefix + alias + "/"
        for decl in sub.parts.values():
            self.add_part(decl, inner, step=st.step)
        self.ports[prefix + alias] = {k: inner + v for k, v in sub.ports.items()}
        for k, v in sub.ports.items():
            # Port targets are written relative to the subassembly.
            self.ports[prefix + alias][k] = inner + v
        self._scopes.append(sub.scope if sub.scope is not None else self._scopes[-1])
        self._active.append(sub)
        try:
            self.expand(sub.statements, inner)
        finally:
            self._scopes.pop()
            self._active.pop()
        anchor = sub.anchor or next(iter(sub.parts), None)
        if anchor:
            # Every 'use' is a unit, at any depth; build_units handles nesting.
            self.asm.units[inner] = inner + anchor
        if "pose" in st.data and anchor:
            a = self.asm.instances.get(inner + anchor)
            own = a.matrix.copy() if a is not None and a.matrix is not None else None
            self._st_place(
                Stmt("place", {"place": anchor, "pose": st.data["pose"]}, st.path, st.line), inner
            )
            if a is not None and a.matrix is not None:
                self.asm.unit_pose[inner] = a.matrix.copy()
                self.asm.unit_file_pose[inner] = own


def _names(part: PartDef, want: str | None) -> str:
    cs = [c for c in part.connectors if want is None or c.gender == want or c.kind == cn.GEAR]
    names = [c.name for c in cs]
    if len(names) > 12:
        return ", ".join(names[:6]) + ", ... " + ", ".join(names[-3:])
    return ", ".join(names) or "none"


def _euler(deg: np.ndarray) -> np.ndarray:
    rx, ry, rz = (math.radians(v) for v in deg)
    cx, sx, cy, sy, cz, sz = (
        math.cos(rx),
        math.sin(rx),
        math.cos(ry),
        math.sin(ry),
        math.cos(rz),
        math.sin(rz),
    )
    x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return z @ y @ x


# --- placement -----------------------------------------------------------------------------


class Placer:
    def __init__(self, asm: Assembly):
        self.asm = asm
        self.diags = asm.diagnostics
        self.order: list[tuple[Connection, str]] = []  # tree connections in placing order
        self.failed: list[tuple[Connection, Diagnostic]] = []
        # Parts of a subassembly that move with the part through which it was placed:
        # entry part id -> [(member id, member pose relative to the entry part)].
        self.attach: dict[str, list[tuple[str, np.ndarray]]] = {}
        self.local: dict[str, np.ndarray] = {}  # member id -> pose inside its unit
        self.unit_of: dict[str, str] = {}  # member id -> unit prefix

    def conn(self, inst: Instance, name: str) -> Connector:
        return inst.part.connector(name)

    def _sigma_from_side(self, c: Connection) -> int:
        """Pick sigma so the mover's centroid lies on the requested side."""
        inst = self.asm.instances
        mover = inst[c.mover]
        if c.mover == c.male:
            mc = self.conn(mover, c.male_conn)
            point, axis = mc.point(c.station), mc.axis
        else:
            fc = self.conn(mover, c.female_conn)
            point, axis = fc.center, fc.axis
        d = float((mover.part.params.get("_centroid", np.zeros(3)) - point) @ axis)
        if abs(d) < 1.0:
            return c.side
        return c.side * (1 if d > 0 else -1)

    def _sigma(self, c: Connection) -> int:
        if c.sigma is not None:
            return c.sigma
        inst = self.asm.instances
        if c.group > 0 and c.male == c.mover:
            sibs = [o for o in self.asm.connections if o.group == c.group and o is not c]
            m = inst[c.male]
            mc = self.conn(m, c.male_conn)
            for o in sibs:
                f2 = inst[o.female]
                f1 = inst[c.female]
                if f1.matrix is not None and f2.matrix is not None:
                    p1 = f1.world(self.conn(f1, c.female_conn))
                    p2 = f2.world(self.conn(f2, o.female_conn))
                    ds = o.station - c.station
                    if abs(ds) > 1e-6:
                        along = float((p2[:3, 3] - p1[:3, 3]) @ p1[:3, 2])
                        c.sigma = 1 if along * ds >= 0 else -1
                        return c.sigma
                if o.sigma is not None:
                    c.sigma = o.sigma
                    return c.sigma
            del mc
        fc = self.conn(inst[c.female], c.female_conn)
        if c.group > 0 and c.female == c.mover and not fc.outward:
            # Later through holes of a join or stack face the same way as the first hole.
            # A blind hole in a face (outward) instead faces back along the pin, which the
            # side rule below gives, since the part's body lies behind its face.
            for o in self.asm.connections:
                if o.group == c.group and o is not c and o.sigma is not None:
                    c.sigma = o.sigma
                    return c.sigma
        c.sigma = self._sigma_from_side(c)
        return c.sigma

    def place_from(self, c: Connection, known: str) -> np.ndarray:
        """World matrix of the unplaced side of c."""
        inst = self.asm.instances
        m, f = inst[c.male], inst[c.female]
        mc, fc = self.conn(m, c.male_conn), self.conn(f, c.female_conn)
        rel = relative(self._sigma(c), c.theta)
        if known == c.female:
            mw = f.world(fc) @ rel
            return snap(mw @ np.linalg.inv(mc.frame(c.station)))
        fw = m.world(mc, c.station) @ np.linalg.inv(rel)
        return snap(fw @ np.linalg.inv(fc.frame()))

    def _error(self, c: Connection) -> float:
        """Mismatch of a connection between two placed parts, in LDU plus degrees / 10."""
        inst = self.asm.instances
        m = inst[c.male]
        if c.joint in ("revolute", "prismatic", "spherical"):
            ok, d, ang = self._revolute_ok(c)
            return d + ang / 10
        want = self.place_from(c, c.female)
        ok, d, ang = frames_match(want, m.matrix)
        if not ok and c.joint == "fixed":
            ok2, d2, ang2 = self._quarter_ok(c)
            if ok2:
                return d2 + ang2 / 10
        return d + ang / 10

    def place_constrained(self, c: Connection, known: str, other: str, adj) -> np.ndarray:
        """Place ``other`` through c, choosing free angle and direction to satisfy the other
        connections between ``other`` and parts already placed."""
        inst = self.asm.instances
        checks = [d for d in adj[other] if d is not c and inst[d.other(other)].matrix is not None]
        # Two-hop checks: a join pin not placed yet whose far end is already placed.
        ahead = []
        for d in adj[other]:
            pin = d.other(other)
            if d is c or inst[pin].matrix is not None or not inst[pin].auto:
                continue
            for e in adj[pin]:
                if e is not d and inst[e.other(pin)].matrix is not None:
                    ahead.append((d, e, pin))
        base = self.place_from(c, known)
        fixed = c.theta_given and (c.side_given or c.sigma is not None)
        if (not checks and not ahead) or fixed:
            return base
        sigma0 = c.sigma
        thetas0 = c.theta
        sibling_fixed = (
            c.group > 0
            and c.female == c.mover
            and not self.conn(inst[c.female], c.female_conn).outward
        )
        sig_opts = [sigma0] if (c.side_given or sibling_fixed) else [sigma0, -sigma0]
        best = None
        for sg in sig_opts:
            c.sigma = sg
            cands = [thetas0]
            if not c.theta_given:
                cands = [thetas0 + a for a in range(0, 360, 90)]
                if checks:
                    cands += self._solve_angles(c, known, other, checks[0])
                else:
                    cands += [thetas0 + a for a in range(45, 360, 90)]
            for th in cands:
                c.theta = th
                inst[other].matrix = self.place_from(c, known)
                err = sum(self._error(d) for d in checks)
                err += sum(self._lookahead(d, e, pin, other) for d, e, pin in ahead)
                key = (round(err, 3), sg != sigma0, abs(((th - thetas0) + 180) % 360 - 180))
                if best is None or key < best[0]:
                    best = (key, sg, th)
        inst[other].matrix = None
        _, c.sigma, c.theta = best
        if not c.theta_given:
            c.angle = c.theta
        return self.place_from(c, known)

    def _lookahead(self, d: Connection, e: Connection, pin: str, other: str) -> float:
        """Smallest error of e when the pin is placed from ``other`` through d, over both
        directions of d. A revolute e only needs its axis and point to line up."""
        inst = self.asm.instances
        sigma0 = d.sigma
        best = math.inf
        for sg in (1, -1) if not d.side_given else (d.sigma or 1,):
            d.sigma = sg
            inst[pin].matrix = self.place_from(d, other)
            best = min(best, self._error(e))
        inst[pin].matrix = None
        d.sigma = sigma0
        return best

    def _solve_angles(self, c: Connection, known: str, other: str, d: Connection) -> list[float]:
        """Angles about c's axis that bring d's connector on ``other`` to its target point."""
        inst = self.asm.instances
        c.theta = c.theta if c.theta is not None else 0.0
        inst[other].matrix = self.place_from(c, known)
        o_inst = inst[other]
        t_inst = inst[d.other(other)]
        if d.male == other:
            p = o_inst.world(self.conn(o_inst, d.male_conn), d.station)[:3, 3]
            q = t_inst.world(self.conn(t_inst, d.female_conn))[:3, 3]
        else:
            p = o_inst.world(self.conn(o_inst, d.female_conn))[:3, 3]
            q = t_inst.world(self.conn(t_inst, d.male_conn), d.station)[:3, 3]
        f = inst[c.female]
        fw = f.world(self.conn(f, c.female_conn)) if f.matrix is not None else None
        if fw is None:
            m = inst[c.male]
            fw = m.world(self.conn(m, c.male_conn), c.station)
        o, u = fw[:3, 3], fw[:3, 2]
        a = (p - o) - u * float((p - o) @ u)
        b = (q - o) - u * float((q - o) @ u)
        if np.linalg.norm(a) < 1e-6 or np.linalg.norm(b) < 1e-6:
            return []
        alpha = math.degrees(math.atan2(float(u @ np.cross(a, b)), float(a @ b)))
        return [c.theta + alpha, c.theta - alpha]

    def build_units(self) -> None:
        """Place each top-level subassembly on its own, from its own anchor, the way it
        validates alone, and keep the result as rigid local poses."""
        from robotbench.solve.loops import close_loops

        inst = self.asm.instances
        units = self.asm.units
        # Build only the outermost units here. Units nested in one are built by its own Placer.
        outer = {
            p: a for p, a in units.items() if not any(q != p and p.startswith(q) for q in units)
        }
        for prefix, anchor in outer.items():
            # A list in the file's order, not a set: the unit's placement order follows it, and
            # a set's order changes with Python's string hashing from one run to the next.
            order = [i for i in inst if i.startswith(prefix)]
            members = dict.fromkeys(order)
            if anchor not in members:
                continue
            # Build the unit as it validates alone: every part keeps the 'place' its own file
            # gives it, and a pose from 'use ... pose' is applied to the result afterward.
            if prefix in self.asm.unit_pose:
                own = self.asm.unit_file_pose.get(prefix)
                inst[anchor].matrix = None if own is None else own.copy()
            seeded = {i for i in members if inst[i].matrix is not None}
            conns = [c for c in self.asm.connections if c.male in members and c.female in members]
            nested = {q: a for q, a in units.items() if q != prefix and q.startswith(prefix)}
            unit = Assembly(
                prefix,
                {i: inst[i] for i in members},
                conns,
                [],
                self.asm.diagnostics,
                self.asm.document,
                self.asm.catalog,
                anchor,
                nested,
                {q: m for q, m in self.asm.unit_pose.items() if q in nested},
                {q: m for q, m in self.asm.unit_file_pose.items() if q in nested},
            )
            p = Placer(unit)
            p.run(anchor)
            if p.failed:
                close_loops(unit, p)
            for i in members:
                if inst[i].matrix is not None:
                    self.local[i] = inst[i].matrix.copy()
                    self.unit_of[i] = prefix
                inst[i].matrix = None
            for c in conns:
                c.placed = True
                c.tree = True
            # A unit given a pose with 'use ... pose', or whose anchor its file places, starts
            # placed. Other units are placed later through their connections.
            t = None
            if prefix in self.asm.unit_pose and anchor in self.local:
                t = self.asm.unit_pose[prefix] @ np.linalg.inv(self.local[anchor])
            elif anchor in seeded and anchor in self.local:
                t = np.eye(4)
            if t is not None:
                for i in members:
                    if i in self.local:
                        inst[i].matrix = snap(t @ self.local[i])

    def _place_unit(self, c: Connection, known: str, other: str, adj) -> None:
        """Place a whole subassembly through c, turned and flipped to fit every connection
        from any of its parts to parts already placed."""
        inst = self.asm.instances
        prefix = self.unit_of[other]
        members = [i for i, u in self.unit_of.items() if u == prefix]
        ext = [
            d
            for i in members
            for d in adj[i]
            if d is not c
            and d.other(i) not in self.unit_of.get(d.other(i), "-")
            and self.unit_of.get(d.other(i)) != prefix
            and inst[d.other(i)].matrix is not None
        ]
        sigma0, theta0 = c.sigma if c.sigma is not None else self._sigma(c), c.theta
        sig_opts = [sigma0] if c.side_given else [sigma0, -sigma0]
        thetas = [theta0] if c.theta_given else [theta0 + a for a in range(0, 360, 15)]
        best = None
        for sg in sig_opts:
            c.sigma = sg
            for th in thetas:
                c.theta = th
                m = self.place_from(c, known)
                t = m @ np.linalg.inv(self.local[other])
                for i in members:
                    inst[i].matrix = t @ self.local[i]
                err = sum(self._error(d) for d in ext)
                key = (round(err, 3), sg != sigma0, abs(((th - theta0) + 180) % 360 - 180))
                if best is None or key < best[0]:
                    best = (key, sg, th)
        _, c.sigma, c.theta = best
        if not c.theta_given:
            c.angle = c.theta
        m = self.place_from(c, known)
        t = m @ np.linalg.inv(self.local[other])
        for i in members:
            inst[i].matrix = snap(t @ self.local[i])
        rel = np.linalg.inv(inst[other].matrix)
        self.attach[other] = [(i, rel @ inst[i].matrix) for i in members if i != other]

    def run(self, anchor: str) -> None:
        inst = self.asm.instances
        if self.asm.units and not self.local:
            self.build_units()
        if anchor in self.unit_of and inst[anchor].matrix is None:
            # The model's anchor is inside a subassembly: the unit stays where it was built.
            for i, u in self.unit_of.items():
                if u == self.unit_of[anchor]:
                    inst[i].matrix = self.local[i]
        if inst[anchor].matrix is None:
            inst[anchor].matrix = np.eye(4)
        adj: dict[str, list[Connection]] = defaultdict(list)
        for c in self.asm.connections:
            adj[c.male].append(c)
            adj[c.female].append(c)
        seeds = [anchor] + [i.id for i in inst.values() if i.matrix is not None and i.id != anchor]
        queue = deque(seeds)
        seen = set(seeds)
        while queue:
            cur = queue.popleft()
            for c in adj[cur]:
                other = c.other(cur)
                if inst[other].matrix is None:
                    if other in self.local:
                        self._place_unit(c, cur, other, adj)
                        placed = [i for i, u in self.unit_of.items() if u == self.unit_of[other]]
                    else:
                        inst[other].matrix = self.place_constrained(c, cur, other, adj)
                        placed = [other]
                    c.placed = True
                    c.tree = True
                    self.order.append((c, cur))
                    for p in placed:
                        if p not in seen:
                            seen.add(p)
                            queue.append(p)
        # Check every connection that wasn't used to place a part.
        for c in self.asm.connections:
            m, f = inst[c.male], inst[c.female]
            if c.placed or m.matrix is None or f.matrix is None:
                continue
            want = self.place_from(c, c.female)
            ok, d, ang = frames_match(want, m.matrix)
            if not ok and c.joint in ("revolute", "prismatic"):
                ok, d, ang = self._revolute_ok(c)
            if not ok and c.joint == "fixed":
                ok, d, ang = self._quarter_ok(c)
            if not ok:
                self.failed.append((c, None))
                self.diags.append(
                    Diagnostic(
                        "E401",
                        c.path,
                        f"{c.male}.{c.male_conn} can't reach "
                        f"{c.female}.{c.female_conn}: it ends up {d:.1f} LDU "
                        f"({d / cn.STUD:.2f} studs) and {ang:.1f} degrees away from where the "
                        "other connections put it.",
                        "Check the hole numbers and stations, or 'side' and 'flip' on this or the "
                        "connections before it.",
                        c.line,
                    )
                )
                self.failed[-1] = (c, self.diags[-1])
            c.placed = True

    def _quarter_ok(self, c: Connection) -> tuple[bool, float, float]:
        """An axle in an axle hole fits at any quarter turn about the axis."""
        ok, d, ang = self._revolute_ok(c)
        if not ok:
            return ok, d, ang
        inst = self.asm.instances
        m, f = inst[c.male], inst[c.female]
        mw = m.world(self.conn(m, c.male_conn), c.station)
        fw = f.world(self.conn(f, c.female_conn))
        cos = float(mw[:3, 0] @ fw[:3, 0])
        sin = float(np.cross(fw[:3, 0], mw[:3, 0]) @ fw[:3, 2])
        turn = math.degrees(math.atan2(sin, cos)) % 90.0
        off = min(turn, 90.0 - turn)
        return off <= 0.5, d, off

    def _revolute_ok(self, c: Connection) -> tuple[bool, float, float]:
        """A revolute or sliding joint only needs its axis to line up."""
        inst = self.asm.instances
        m, f = inst[c.male], inst[c.female]
        mw = m.world(self.conn(m, c.male_conn), c.station)
        fw = f.world(self.conn(f, c.female_conn))
        axis_ang = math.degrees(math.acos(min(1.0, abs(float(mw[:3, 2] @ fw[:3, 2])))))
        delta = mw[:3, 3] - fw[:3, 3]
        if c.joint == "prismatic":
            delta = delta - fw[:3, 2] * float(delta @ fw[:3, 2])
        d = float(np.linalg.norm(delta))
        return d <= POS_TOL and axis_ang <= 0.5, d, axis_ang


# --- checks after placement ------------------------------------------------------------


def _hole_half(part, f) -> float:
    """Half the length (studs) of hole f that a male part can fill. Part of a brick's axle
    hole runs through its own stud layer, which the part stacked on top fills, so two
    stacked bricks on one axle don't overlap. That part is left out, split evenly between
    the two ends because the station doesn't say which end is up."""
    length = f.length
    for s in part.connectors:
        if s.kind != cn.STUD_KIND or abs(float(s.axis @ f.axis)) < 0.99:
            continue
        # The stud layer runs from the stud's base to its tip, along the hole's axis.
        mid = float((s.center - f.center) @ f.axis)
        span = s.length / 2
        lo, hi = max(mid - span, -length / 2), min(mid + span, length / 2)
        if hi > lo:
            length -= hi - lo
            break
    return length / cn.STUD / 2


def _occupancy(asm: Assembly) -> None:
    holes: dict[tuple[str, str], Connection] = {}
    male_use: dict[tuple[str, str], list[tuple[float, float, Connection]]] = defaultdict(list)
    for c in asm.connections:
        key = (c.female, c.female_conn)
        if key in holes:
            first = holes[key]
            asm.diagnostics.append(
                Diagnostic(
                    "E205",
                    c.path,
                    f"{c.female}.{c.female_conn} already holds "
                    f"{first.male}.{first.male_conn} ({first.path}).",
                    "Use another hole or remove one of the two connections.",
                    c.line,
                )
            )
        else:
            holes[key] = c
        f = asm.instances[c.female].part.connector(c.female_conn)
        half = _hole_half(asm.instances[c.female].part, f) if f is not None else 0.5
        lo, hi = c.station - half + 0.05, c.station + half - 0.05
        for lo2, hi2, other in male_use[(c.male, c.male_conn)]:
            if lo < hi2 and lo2 < hi:
                asm.diagnostics.append(
                    Diagnostic(
                        "E302",
                        c.path,
                        f"{c.male}.{c.male_conn} is already in "
                        f"{other.female}.{other.female_conn} at station {other.station:g} "
                        f"({other.path}).",
                        "Use another station or connector.",
                        c.line,
                    )
                )
                break
        male_use[(c.male, c.male_conn)].append((lo, hi, c))


def build(
    doc: Document, catalog: Catalog | None = None, diags: list[Diagnostic] | None = None
) -> Assembly:
    cat = catalog or default_catalog()
    b = Builder(doc, cat)
    if diags:
        b.diags.extend(diags)
    for decl in doc.parts.values():
        b.add_part(decl)
    b.expand(doc.statements)
    asm = b.asm
    if not asm.instances:
        return asm
    anchor = doc.anchor or next(iter(doc.parts), None)
    if anchor not in asm.instances:
        asm.diagnostics.append(
            Diagnostic(
                "E105",
                "anchor",
                f"Anchor '{anchor}' isn't a declared part.",
                f"Use one of: {', '.join(list(doc.parts)[:8])}.",
            )
        )
        anchor = next(iter(asm.instances))
    asm.anchor = anchor
    _occupancy(asm)
    placer = Placer(asm)
    placer.run(anchor)
    if placer.failed:
        from robotbench.solve.loops import close_loops

        close_loops(asm, placer)
    linked = {c.male for c in asm.connections} | {c.female for c in asm.connections}
    for inst in asm.instances.values():
        if inst.matrix is None:
            asm.diagnostics.append(
                Diagnostic(
                    "E303",
                    inst.path,
                    f"Part '{inst.id}' ({inst.part.name}) isn't connected to the "
                    f"anchor '{anchor}', so it has no position.",
                    "Connect it to a placed part, or give it a 'place' statement.",
                    inst.line,
                )
            )
        elif inst.id not in linked and inst.id != anchor and len(asm.instances) > 1:
            asm.diagnostics.append(
                Diagnostic(
                    "W506", inst.path, f"Part '{inst.id}' has no connections.", line=inst.line
                )
            )
    _wiring(asm)
    return asm


def _wiring(asm: Assembly) -> None:
    doc = asm.document
    if doc is None:
        return
    ports = (doc.electronics or {}).get("ports") or {}
    wired = {str(v) for v in ports.values()}
    for k, v in ports.items():
        if str(v) not in asm.instances:
            asm.diagnostics.append(
                Diagnostic("E105", f"electronics.ports.{k}", f"Port {k} names unknown part '{v}'.")
            )
    for inst in asm.instances.values():
        if inst.part.kind in ("motor", "sensor") and inst.id not in wired and "/" not in inst.id:
            asm.diagnostics.append(
                Diagnostic(
                    "W503",
                    inst.path,
                    f"{inst.part.name} '{inst.id}' isn't wired to a hub port.",
                    "Add it under electronics: ports: {A: " + inst.id + "}.",
                    inst.line,
                )
            )


def load(path, catalog: Catalog | None = None) -> Assembly:
    doc, diags = parse_file(path)
    return build(doc, catalog, diags)


def loads(text: str, catalog: Catalog | None = None) -> Assembly:
    doc, diags = parse_text(text)
    return build(doc, catalog, diags)
