"""Parse LDraw files (.dat, .ldr, .mpd) into geometry arrays and subfile references.

Line types: 0 meta, 1 subfile reference, 2 edge line, 3 triangle, 4 quad, 5 conditional
line. Quads are split into two triangles at parse time. Each triangle records whether its
vertices are written counter-clockwise under the file's BFC state at that line, so the
flattener can orient faces without re-reading meta lines.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from robotbench.ldraw.library import normalize


@dataclass
class Ref:
    color: int
    matrix: np.ndarray  # 4x4 float64, maps child coordinates into this file's coordinates
    name: str  # normalized file name
    invert: bool  # preceded by 0 BFC INVERTNEXT
    step: int  # 0 STEP count before this line


@dataclass
class LDrawFile:
    name: str
    org: str = ""  # first word of 0 !LDRAW_ORG, e.g. Part, Subpart, Primitive, Unofficial_Part
    certified: bool = False  # 0 BFC CERTIFY seen before any geometry
    tris: np.ndarray = field(default_factory=lambda: np.zeros((0, 3, 3)))
    tri_colors: np.ndarray = field(default_factory=lambda: np.zeros(0, np.int32))
    tri_ccw: np.ndarray = field(default_factory=lambda: np.zeros(0, bool))
    edges: np.ndarray = field(default_factory=lambda: np.zeros((0, 2, 3)))
    edge_colors: np.ndarray = field(default_factory=lambda: np.zeros(0, np.int32))
    conds: np.ndarray = field(default_factory=lambda: np.zeros((0, 4, 3)))
    cond_colors: np.ndarray = field(default_factory=lambda: np.zeros(0, np.int32))
    refs: list[Ref] = field(default_factory=list)

    @property
    def is_part(self) -> bool:
        return self.org.lower() in ("part", "unofficial_part", "shortcut", "unofficial_shortcut")


def parse_color(tok: str) -> int:
    t = tok.lower()
    if t.startswith("0x"):
        return int(t, 16)
    if t.startswith("#"):
        return 0x2000000 | int(t[1:], 16)
    return int(t)


def parse(text: str, name: str = "") -> LDrawFile:
    f = LDrawFile(normalize(name))
    tris: list[list[float]] = []
    tri_c: list[int] = []
    tri_ccw: list[bool] = []
    edges: list[list[float]] = []
    edge_c: list[int] = []
    conds: list[list[float]] = []
    cond_c: list[int] = []
    ccw = True
    invert_next = False
    step = 0
    seen_geometry = False

    for raw in text.splitlines():
        parts = raw.split()
        if not parts:
            continue
        lt = parts[0]
        try:
            if lt == "0":
                if len(parts) < 2:
                    continue
                key = parts[1].upper()
                if key == "BFC":
                    words = [w.upper() for w in parts[2:]]
                    if "CERTIFY" in words and not seen_geometry:
                        f.certified = True
                    if "NOCERTIFY" in words:
                        f.certified = False
                    if "CW" in words:
                        ccw = False
                    elif "CCW" in words:
                        ccw = True
                    if "INVERTNEXT" in words:
                        invert_next = True
                elif key == "!LDRAW_ORG" and len(parts) > 2:
                    f.org = parts[2]
                elif key == "STEP":
                    step += 1
                continue
            if lt == "1" and len(parts) >= 15:
                v = [float(x) for x in parts[2:14]]
                m = np.array(
                    [
                        [v[3], v[4], v[5], v[0]],
                        [v[6], v[7], v[8], v[1]],
                        [v[9], v[10], v[11], v[2]],
                        [0.0, 0.0, 0.0, 1.0],
                    ]
                )
                sub = " ".join(parts[14:])  # file names may contain spaces
                f.refs.append(Ref(parse_color(parts[1]), m, normalize(sub), invert_next, step))
                invert_next = False
                seen_geometry = True
            elif lt == "2" and len(parts) >= 8:
                edges.append([float(x) for x in parts[2:8]])
                edge_c.append(parse_color(parts[1]))
                seen_geometry = True
            elif lt == "3" and len(parts) >= 11:
                tris.append([float(x) for x in parts[2:11]])
                tri_c.append(parse_color(parts[1]))
                tri_ccw.append(ccw)
                seen_geometry = True
            elif lt == "4" and len(parts) >= 14:
                q = [float(x) for x in parts[2:14]]
                c = parse_color(parts[1])
                tris.append(q[0:9])
                tris.append(q[0:3] + q[6:12])
                tri_c += [c, c]
                tri_ccw += [ccw, ccw]
                seen_geometry = True
            elif lt == "5" and len(parts) >= 14:
                conds.append([float(x) for x in parts[2:14]])
                cond_c.append(parse_color(parts[1]))
                seen_geometry = True
        except ValueError:
            continue  # a malformed line is skipped, as other LDraw tools do

    if tris:
        f.tris = np.array(tris).reshape(-1, 3, 3)
        f.tri_colors = np.array(tri_c, np.int32)
        f.tri_ccw = np.array(tri_ccw, bool)
    if edges:
        f.edges = np.array(edges).reshape(-1, 2, 3)
        f.edge_colors = np.array(edge_c, np.int32)
    if conds:
        f.conds = np.array(conds).reshape(-1, 4, 3)
        f.cond_colors = np.array(cond_c, np.int32)
    return f


def split_mpd(text: str) -> list[tuple[str, str]]:
    """Split an .mpd file into (name, text) pairs. A plain .ldr gives one pair named ""."""
    files: list[tuple[str, list[str]]] = []
    current: list[str] | None = None
    for line in text.splitlines():
        s = line.strip()
        parts = s.split(maxsplit=2)
        if len(parts) >= 2 and parts[0] == "0" and parts[1].upper() == "FILE":
            current = []
            files.append((parts[2] if len(parts) > 2 else "", current))
            continue
        if len(parts) >= 2 and parts[0] == "0" and parts[1].upper() == "NOFILE":
            current = None
            continue
        if current is None:
            if files:
                continue  # text between NOFILE and the next FILE belongs to no file
            current = []
            files.append(("", current))
        current.append(line)
    return [(name, "\n".join(lines)) for name, lines in files]
