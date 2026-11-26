"""Parametric parts: beams, axles, pins, gears and simple boxes with holes.

Each generator returns a GeneratedPart with a watertight mesh (built with manifold3d) and
its connectors, so a generated part never lacks connection data. Dimensions are in LDU and
follow the real parts: a stud is 20 LDU, a thick beam is 20 LDU deep and 18 LDU wide with
4.8 mm (12 LDU) holes and 0.8 mm countersinks, and gears have a module of 1 mm (pitch
radius 1.25 LDU per tooth).

Part frames match the LDraw parts they stand in for. A beam lies along Z with its holes
along Y, as 32278 does, so a generated beam-15 has the same connectors as the LDraw one.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from robotbench.parts import connectors as cn
from robotbench.parts.connectors import Connector

HOLE_R = 6.0  # 4.8 mm
SINK_R = 8.0
SINK_D = 0.8 / 0.4 / 2  # 0.8 mm deep, 1 LDU... kept as LDU below
BEAM_W = 18.0
CROSS_ARM = 1.8 / 0.4  # axle cross arm width, LDU


@dataclass
class GeneratedPart:
    name: str
    title: str
    vertices: np.ndarray  # (V, 3) LDU, LDraw axes
    faces: np.ndarray  # (F, 3) indices, counter-clockwise seen from outside
    connectors: list[Connector] = field(default_factory=list)
    kind: str = "other"
    approximate: bool = True

    @property
    def triangles(self) -> np.ndarray:
        return self.vertices[self.faces]

    def volume(self) -> float:
        t = self.triangles
        return float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)

    def dat(self) -> str:
        """The part as an LDraw file: one triangle per face and edge lines at sharp folds."""
        lines = [
            f"0 {self.title}",
            f"0 Name: {self.name}.dat",
            "0 Author: robotbench generator",
            "0 !LDRAW_ORG Unofficial_Part",
            "0 !LICENSE Licensed under CC BY 4.0 : see CAreadme.txt",
            "0 BFC CERTIFY CCW",
            "",
        ]
        fmt = lambda v: " ".join(f"{x:.4f}".rstrip("0").rstrip(".") for x in v)  # noqa: E731
        for tri in self.triangles:
            lines.append(f"3 16 {fmt(tri[0])} {fmt(tri[1])} {fmt(tri[2])}")
        for a, b in _sharp_edges(self.vertices, self.faces):
            lines.append(f"2 24 {fmt(self.vertices[a])} {fmt(self.vertices[b])}")
        return "\n".join(lines) + "\n"

    def sidecar(self) -> dict:
        return {
            "part": self.name,
            "kind": self.kind,
            "approximate": self.approximate,
            "connectors": [c.to_dict() for c in self.connectors],
        }

    def write(self, folder: str | Path) -> Path:
        """Write <name>.dat and <name>.connectors.yaml into folder/parts."""
        from ruamel.yaml import YAML

        out = Path(folder) / "parts"
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"{self.name}.dat"
        p.write_text(self.dat(), encoding="utf-8")
        y = YAML()
        y.default_flow_style = None
        with open(out / f"{self.name}.connectors.yaml", "w", encoding="utf-8") as f:
            y.dump(self.sidecar(), f)
        return p


def _sharp_edges(v: np.ndarray, f: np.ndarray, angle: float = 30.0) -> list[tuple[int, int]]:
    tris = v[f]
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    edges: dict[tuple[int, int], list[int]] = {}
    for k, (a, b, c) in enumerate(f):
        for e in ((a, b), (b, c), (c, a)):
            edges.setdefault(tuple(sorted(e)), []).append(k)
    out = []
    cos = math.cos(math.radians(angle))
    for e, ks in edges.items():
        if len(ks) != 2 or float(n[ks[0]] @ n[ks[1]]) < cos:
            out.append(e)
    return out


# --- solids --------------------------------------------------------------------------------


def _m():
    import manifold3d

    return manifold3d


def _to_part(solid, name, title, conns, kind) -> GeneratedPart:
    mesh = solid.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float64)
    f = np.asarray(mesh.tri_verts).astype(np.int64)
    return GeneratedPart(name, title, v, f, conns, kind)


def _cyl(r: float, h: float, segs: int = 32):
    """Cylinder along Y from y=-h/2 to y=h/2 (manifold's cylinders run along Z)."""
    m = _m()
    c = m.Manifold.cylinder(h, r, r, segs, True)
    return c.rotate([90.0, 0.0, 0.0])


def _stadium(length_studs: int, width: float, depth: float):
    """A beam body along Z, rounded at both ends, depth along Y."""
    m = _m()
    half = (length_studs - 1) * 10.0
    body = m.Manifold.cube([width, depth, 2 * half], True)
    end = _cyl(width / 2, depth, 48)
    return body + end.translate([0, 0, -half]) + end.translate([0, 0, half])


def _hole_cutter(depth: float, sink: bool = True):
    hole = _cyl(HOLE_R, depth + 2.0, 32)
    if not sink:
        return hole
    s = _cyl(SINK_R, 2.0, 32)
    return hole + s.translate([0, depth / 2, 0]) + s.translate([0, -depth / 2, 0])


def _cross(depth: float, arm: float = CROSS_ARM, r: float = HOLE_R):
    """An axle cross section along Y."""
    m = _m()
    a = m.Manifold.cube([2 * r, depth, arm], True)
    b = m.Manifold.cube([arm, depth, 2 * r], True)
    return a + b


def beam(length: int, thickness: str = "thick", holes: str = "round") -> GeneratedPart:
    """A straight liftarm of ``length`` holes along Z, holes along Y.

    holes: "round" for pin holes everywhere, "axle-ends" for axle holes at both ends.
    """
    depth = 20.0 if thickness == "thick" else 10.0
    solid = _stadium(length, BEAM_W, depth)
    half = (length - 1) * 10.0
    conns = []
    for i in range(length):
        z = -half + 20.0 * i
        axle = holes == "axle-ends" and i in (0, length - 1)
        cutter = _cross(depth + 2) if axle else _hole_cutter(depth, sink=thickness == "thick")
        solid = solid - cutter.translate([0, 0, z])
        kind = cn.AXLE_HOLE if axle else cn.PIN_HOLE
        conns.append(
            Connector(
                f"hole[{i + 1}]",
                kind,
                np.array([0.0, 0.0, z]),
                np.array([0.0, -1.0, 0.0]),
                np.array([0.0, 0.0, 1.0]),
                depth,
            )
        )
    name = f"gen-beam-{length}" + ("-thin" if thickness != "thick" else "")
    title = f"Generated Technic Beam {length}" + (" Thin" if thickness != "thick" else "")
    return _to_part(solid, name, title, conns, "beam")


def axle(length: float, stop: str | None = None) -> GeneratedPart:
    """An axle of ``length`` studs along X. stop: None, "end" (at end B) or "middle"."""
    m = _m()
    L = length * 20.0
    solid = _cross(L).rotate([0.0, 0.0, 90.0])
    if stop:
        x = L / 2 - 1.0 if stop == "end" else 0.0
        disc = _cyl(SINK_R, 2.0, 32).rotate([0.0, 0.0, 90.0]).translate([x, 0, 0])
        solid = solid + disc
    conn = Connector("axle", cn.AXLE, np.zeros(3), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), L)
    del m
    return _to_part(
        solid,
        f"gen-axle-{length:g}" + (f"-stop-{stop}" if stop else ""),
        f"Generated Technic Axle {length:g}",
        [conn],
        "axle",
    )


def pin(kind: str = "friction", length: int = 2) -> GeneratedPart:
    """A pin of 2 or 3 studs along X with a collar one stud from end A."""
    L = length * 20.0
    shaft = _cyl(HOLE_R - 0.2, L, 32).rotate([0.0, 0.0, 90.0])
    collar = _cyl(SINK_R - 0.2, 4.0, 32).rotate([0.0, 0.0, 90.0]).translate([20.0 - L / 2, 0, 0])
    solid = shaft + collar
    conns = []
    for k in range(length):
        x = -L / 2 + 10.0 + 20.0 * k
        conns.append(
            Connector(
                "abc"[k],
                cn.PIN,
                np.array([x, 0.0, 0.0]),
                np.array([1.0, 0, 0]),
                np.array([0, 0, 1.0]),
                20.0,
            )
        )
    return _to_part(
        solid, f"gen-pin-{length}-{kind}", f"Generated Technic Pin {length}L", conns, "pin"
    )


def gear(teeth: int, width: float = 8.0, hub: str = "axle") -> GeneratedPart:
    """A spur gear of module 1 mm, axis along Z, with trapezoid teeth around the pitch circle."""
    m = _m()
    r_pitch = 1.25 * teeth
    r_root = r_pitch - 1.25 * 1.25
    r_tip = r_pitch + 1.25
    pts = []
    for k in range(teeth):
        a0 = 2 * math.pi * k / teeth
        da = 2 * math.pi / teeth
        for frac, r in (
            (0.0, r_root),
            (0.15, r_root),
            (0.3, r_tip),
            (0.55, r_tip),
            (0.7, r_root),
            (1.0, r_root),
        ):
            a = a0 + da * frac
            pts.append((r * math.cos(a), r * math.sin(a)))
    cs = m.CrossSection([pts])
    solid = m.Manifold.extrude(cs, width).translate([0, 0, -width / 2])
    if hub == "axle":
        cut = _cross(width + 2).rotate([90.0, 0.0, 0.0])
        kind = cn.AXLE_HOLE
    else:
        cut = _cyl(HOLE_R, width + 2).rotate([90.0, 0.0, 0.0])
        kind = cn.PIN_HOLE
    solid = solid - cut
    center = Connector(
        "hole[1]",
        kind,
        np.zeros(3),
        np.array([0, 0, -1.0]),
        np.array([1.0, 0, 0]),
        width,
        aliases=["center", "hole"],
    )
    teeth_c = Connector(
        "teeth",
        cn.GEAR,
        np.zeros(3),
        np.array([0, 0, -1.0]),
        np.array([1.0, 0, 0]),
        width,
        radius=r_pitch,
        teeth=teeth,
        gear_type="spur",
    )
    return _to_part(
        solid,
        f"gen-gear-{teeth}",
        f"Generated Technic Gear {teeth} Tooth",
        [center, teeth_c],
        "gear",
    )


def box_part(
    size: tuple[float, float, float],
    holes: list[dict],
    name: str,
    title: str = "Generated stand-in",
) -> GeneratedPart:
    """A box (studs, centered on the origin) with listed holes, for stand-ins such as an
    off-brand sensor whose hole pattern is right even if its shape is plain.

    Each hole: {at: [x, y, z] studs, axis: x|y|z, kind: pin_hole|axle_hole, name}.
    """
    m = _m()
    sx, sy, sz = (s * 20.0 for s in size)
    solid = m.Manifold.cube([sx, sy, sz], True)
    conns = []
    rot = {"x": [0.0, 0.0, 90.0], "y": [0.0, 0.0, 0.0], "z": [90.0, 0.0, 0.0]}
    axes = {"x": [-1.0, 0, 0], "y": [0, -1.0, 0], "z": [0, 0, -1.0]}
    for k, h in enumerate(holes):
        at = np.array(h["at"], float) * 20.0
        ax = h.get("axis", "y")
        depth = {"x": sx, "y": sy, "z": sz}[ax]
        kind = h.get("kind", cn.PIN_HOLE)
        cutter = _cross(depth + 2) if kind == cn.AXLE_HOLE else _hole_cutter(depth, False)
        solid = solid - cutter.rotate(rot[ax]).translate(at.tolist())
        ref = [1.0, 0, 0] if ax != "x" else [0, 0, 1.0]
        conns.append(
            Connector(
                h.get("name", f"hole[{k + 1}]"), kind, at, np.array(axes[ax]), np.array(ref), depth
            )
        )
    return _to_part(solid, name, title, conns, "other")


def import_mesh(
    path: str | Path, sidecar: str | Path | None, name: str | None = None, scale_mm: bool = True
) -> GeneratedPart:
    """Import an STL or other mesh trimesh reads. The sidecar YAML with connectors is
    required; a part without connection data is refused."""
    import trimesh
    from ruamel.yaml import YAML

    if sidecar is None or not Path(sidecar).exists():
        raise ValueError(f"{path}: a sidecar YAML with connectors is required to import a mesh.")
    mesh = trimesh.load(path, force="mesh")
    v = np.asarray(mesh.vertices, float)
    if scale_mm:
        v = v / 0.4  # millimeters to LDU
    data = YAML(typ="safe").load(Path(sidecar).read_text(encoding="utf-8"))
    conns = []
    for c in data.get("connectors", []):
        axis = np.array(c["axis"], float)
        axis /= np.linalg.norm(axis)
        conns.append(
            Connector(
                c["name"],
                c["kind"],
                np.array(c["center"], float),
                axis,
                cn._perpendicular(axis, np.array([1.0, 0, 0])),
                float(c.get("length", 20)),
                aliases=list(c.get("aliases", [])),
            )
        )
    nm = name or data.get("part") or Path(path).stem
    return GeneratedPart(
        nm, f"Imported {nm}", v, np.asarray(mesh.faces), conns, data.get("kind", "other")
    )
