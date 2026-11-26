"""The part catalog: friendly names, LDraw files, bodies and named connectors.

Each catalog part has one or more bodies. Most parts have one body, ``main``. SPIKE motors
have two, ``main`` (the housing) and ``output`` (the turning hub), so the output can rotate
in animation. Connectors come from the LDCad shadow library through ``SnapResolver``, then
``data/overrides.yaml`` renames, adds or removes connectors where the automatic rules give
poor results, and ``data/gears.yaml`` adds gear teeth.

Parts outside the catalog can be used by LDraw number with ``ldraw:<number>``.
"""

from __future__ import annotations

import functools
from dataclasses import dataclass, field
from importlib import resources
from pathlib import Path

import numpy as np

from robotbench.ldraw.flatten import MeshCache, Resolver
from robotbench.ldraw.library import Library, default_library, normalize
from robotbench.parts import connectors as cn
from robotbench.parts.connectors import Connector
from robotbench.parts.snap import ShadowLibrary, SnapResolver
from robotbench.paths import ldraw_dir

SHADOW_ZIP = "ldcad-shadow.zip"


def _yaml(name: str) -> dict:
    from ruamel.yaml import YAML

    text = resources.files("robotbench.data").joinpath(name).read_text(encoding="utf-8")
    return YAML(typ="safe").load(text) or {}


@dataclass
class Body:
    name: str
    ldraw: str  # normalized file name, e.g. "u9363.dat"
    matrix: np.ndarray  # body frame in part coordinates
    color: str | int | None = None  # fixed color, or None to take the part color


@dataclass
class PartDef:
    name: str  # friendly name, or "ldraw:<number>"
    ldraw: str  # normalized file name of the whole part
    kind: str
    title: str = ""
    color: str | None = None
    params: dict = field(default_factory=dict)
    bodies: list[Body] = field(default_factory=list)
    connectors: list[Connector] = field(default_factory=list)
    in_catalog: bool = True
    approximate: bool = False

    def connector(self, name: str) -> Connector | None:
        for c in self.connectors:
            if c.name == name or name in c.aliases:
                return c
        return None

    def connector_names(self) -> list[str]:
        return [c.name for c in self.connectors]

    @property
    def gear(self) -> Connector | None:
        for c in self.connectors:
            if c.kind == cn.GEAR:
                return c
        return None

    def body(self, name: str) -> Body:
        for b in self.bodies:
            if b.name == name:
                return b
        raise KeyError(name)


def default_shadow() -> ShadowLibrary | None:
    p = ldraw_dir() / SHADOW_ZIP
    return ShadowLibrary(p) if p.exists() else None


class Catalog:
    def __init__(self, library: Library | None = None, shadow: ShadowLibrary | None = None):
        self.library = library if library is not None else default_library()
        self.shadow = shadow if shadow is not None else default_shadow()
        self.resolver = Resolver(self.library)
        self.snap = SnapResolver(self.shadow, self.resolver)
        self.meshes = MeshCache(self.resolver)
        self.entries: dict[str, dict] = _yaml("catalog.yaml")
        self.overrides: dict[str, dict] = _yaml("overrides.yaml")
        self.gears: dict[str, dict] = _yaml("gears.yaml")
        self._load_generated()
        self.by_ldraw: dict[str, str] = {}
        for name, e in self.entries.items():
            self.by_ldraw.setdefault(normalize(str(e["ldraw"]) + ".dat"), name)
        self._parts: dict[str, PartDef] = {}
        self._suggest_memo: dict[tuple[str, int], list[str]] = {}

    def _load_generated(self) -> None:
        """Generated and imported parts: each <name>.dat with a <name>.connectors.yaml."""
        from ruamel.yaml import YAML

        from robotbench.paths import generated_dir

        for side in sorted((generated_dir() / "parts").glob("*.connectors.yaml")):
            data = YAML(typ="safe").load(side.read_text(encoding="utf-8")) or {}
            name = data.get("part") or side.name.split(".")[0]
            self.entries[name] = {
                "ldraw": name,
                "kind": data.get("kind", "other"),
                "title": f"Generated {name}",
                "_sidecar": str(side),
                "_approximate": bool(data.get("approximate", True)),
            }

    def names(self) -> list[str]:
        return list(self.entries)

    def __contains__(self, name: str) -> bool:
        try:
            self.get(name)
        except KeyError:
            return False
        return True

    def resolve_name(self, name: str) -> str:
        """Catalog name for a friendly name, an ``ldraw:`` reference, or a bare LDraw number."""
        if name in self.entries:
            return name
        num = name[6:] if name.startswith("ldraw:") else name
        file = normalize(num if num.endswith(".dat") else num + ".dat")
        if file in self.by_ldraw:
            return self.by_ldraw[file]
        if name.startswith("ldraw:") and self.library.find(file) is not None:
            return "ldraw:" + file[:-4]
        raise KeyError(name)

    def get(self, name: str) -> PartDef:
        key = self.resolve_name(name)
        if key not in self._parts:
            self._parts[key] = self._build(key)
        return self._parts[key]

    def suggest(self, name: str, n: int = 3) -> list[str]:
        import difflib

        key = (name, n)
        if key not in self._suggest_memo:
            names = list(self.entries)
            self._suggest_memo[key] = difflib.get_close_matches(name, names, n=n, cutoff=0.5)
        return list(self._suggest_memo[key])

    # --- building a part ---------------------------------------------------------------

    def _build(self, key: str) -> PartDef:
        if key.startswith("ldraw:"):
            file = normalize(key[6:] + ".dat")
            e = {"ldraw": key[6:], "kind": "other"}
            in_catalog = False
        else:
            e = self.entries[key]
            file = normalize(str(e["ldraw"]) + ".dat")
            in_catalog = True
        ov = self.overrides.get(key, {})
        params = {
            k: v
            for k, v in e.items()
            if k not in ("ldraw", "kind", "title", "color", "in_set") and not k.startswith("_")
        }
        part = PartDef(
            name=key,
            ldraw=file,
            kind=e.get("kind", "other"),
            title=e.get("title") or self._title(file),
            color=e.get("color"),
            params=params,
            in_catalog=in_catalog,
        )
        bodies = ov.get("bodies")
        if bodies:
            for bname, b in bodies.items():
                m = np.eye(4)
                m[:3, 3] = b.get("offset", [0, 0, 0])
                part.bodies.append(
                    Body(bname, normalize(str(b["ldraw"]) + ".dat"), m, b.get("color"))
                )
        else:
            part.bodies.append(Body("main", file, np.eye(4)))
        conns: list[Connector] = []
        if e.get("_sidecar"):
            part.approximate = e.get("_approximate", True)
            part.connectors = _sidecar_connectors(e["_sidecar"])
            self._canonical_refs(part)
            return part
        for b in part.bodies:
            found = cn.from_cylinders(self.snap.cylinders(b.ldraw), b.name)
            for c in found:
                c.center = b.matrix[:3, :3] @ c.center + b.matrix[:3, 3]
                c.axis = b.matrix[:3, :3] @ c.axis
                c.ref = b.matrix[:3, :3] @ c.ref
            conns.extend(found)
        cn.assign_names(conns)
        if ov.get("naming") == "faces":
            bbox = self.meshes.get(part.bodies[0].ldraw).bbox
            cn.name_by_face(conns, "main", bbox.mean(0))
        conns = _apply_overrides(conns, ov)
        gear = self.gears.get(key)
        if gear:
            conns.append(_gear_connector(gear, conns, part.kind))
        elif part.kind in ("wheel", "turntable", "bush"):
            _add_center_alias(conns)
        part.connectors = conns
        self._canonical_refs(part)
        return part

    def _canonical_refs(self, part: PartDef) -> None:
        """Set each hole's axis sign and each connector's reference direction.

        The reference is the part's longest bounding-box axis that isn't along the
        connector's axis, so ``angle: 0`` in TDL lines a part up with its parent.
        """
        bb = self.meshes.get(part.bodies[0].ldraw).bbox
        part.params["_centroid"] = (bb[0] + bb[1]) / 2
        part.params["_bbox"] = bb
        order = list(np.argsort(-(bb[1] - bb[0]), kind="stable"))
        for c in part.connectors:
            if c.kind == cn.GEAR and c.gear_type == "rack":
                continue  # a rack's reference direction is its toothed face
            if c.kind in cn.FEMALE_KINDS and not c.outward:
                # Through holes point toward -X, -Y or -Z, so a hole's positive side is the
                # same on every part: up for a beam lying flat. Blind holes in a face keep
                # pointing out of the part.
                a = int(np.argmax(np.abs(c.axis)))
                if c.axis[a] > 0:
                    c.axis = -c.axis
            for a in order:
                e = np.zeros(3)
                e[a] = 1.0
                if abs(float(c.axis @ e)) < 0.9:
                    c.ref = cn._perpendicular(c.axis, e)
                    break

    def _title(self, file: str) -> str:
        e = self.library.find(file)
        if e is None:
            return ""
        first = self.library.read(e).splitlines()[0]
        return " ".join(first[1:].split())


def _sidecar_connectors(path: str) -> list[Connector]:
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load(Path(path).read_text(encoding="utf-8")) or {}
    out = []
    for c in data.get("connectors", []):
        axis = np.array(c["axis"], float)
        axis /= np.linalg.norm(axis)
        out.append(
            Connector(
                c["name"],
                c["kind"],
                np.array(c["center"], float),
                axis,
                cn._perpendicular(axis, np.array([1.0, 0, 0])),
                float(c.get("length", 20)),
                aliases=list(c.get("aliases", [])),
                radius=float(c.get("radius", 0)),
                teeth=int(c.get("teeth", 0)),
                gear_type=c.get("gear_type", ""),
                outward=True,
            )
        )
    return out


def _apply_overrides(conns: list[Connector], ov: dict) -> list[Connector]:
    drop = set(ov.get("drop", []))
    conns = [c for c in conns if c.name not in drop]
    for item in ov.get("name_at") or []:
        # {name, near: [x, y, z], kind?, body?}: rename the connector closest to a point.
        p = np.array(item["near"], float)
        cands = [
            c
            for c in conns
            if c.kind in cn.FEMALE_KINDS | cn.MALE_KINDS
            and (item.get("kind") is None or c.kind == item["kind"])
            and (item.get("body") is None or c.body == item["body"])
        ]
        if cands:
            best = min(cands, key=lambda c: float(np.linalg.norm(c.center - p)))
            if np.linalg.norm(best.center - p) <= 3.0:
                best.name = item["name"]
                if "axis" in item:
                    ax = np.array(item["axis"], float)
                    best.axis = ax / np.linalg.norm(ax)
                    best.outward = True
    for item in ov.get("set") or []:
        # {name, center?, length?, axis?}: correct a connector's geometry.
        for c in conns:
            if c.name == item["name"] or item["name"] in c.aliases:
                if "center" in item:
                    c.center = np.array(item["center"], float)
                if "length" in item:
                    c.length = float(item["length"])
                if "axis" in item:
                    ax = np.array(item["axis"], float)
                    c.axis = ax / np.linalg.norm(ax)
                    c.outward = True
    for old, new in (ov.get("rename") or {}).items():
        for c in conns:
            if c.name == old:
                c.name = new
    for name, aliases in (ov.get("aliases") or {}).items():
        for c in conns:
            if c.name == name:
                c.aliases.extend([aliases] if isinstance(aliases, str) else aliases)
    for a in ov.get("add") or []:
        axis = np.array(a["axis"], float)
        axis /= np.linalg.norm(axis)
        ref = cn._perpendicular(axis, np.array(a.get("ref", [1.0, 0, 0]), float))
        conns.append(
            Connector(
                a["name"],
                a["kind"],
                np.array(a["center"], float),
                axis,
                ref,
                float(a.get("length", 20)),
                bool(a.get("slide", False)),
                a.get("body", "main"),
                list(a.get("aliases", [])),
                outward=bool(a.get("outward", False)),
            )
        )
    return conns


def _gear_connector(g: dict, conns: list[Connector], kind: str) -> Connector:
    """Gear teeth as a connector on the axis of the gear's center hole."""
    if g.get("type") == "rack":
        return _rack_connector(g)
    hub_name = g.get("hub")
    hub = None
    if hub_name:
        hub = next((c for c in conns if c.name == hub_name or hub_name in c.aliases), None)
    if hub is None:
        holes = [c for c in conns if c.kind in cn.FEMALE_KINDS]
        if holes:
            hub = min(holes, key=lambda c: (np.linalg.norm(c.center), c.kind != cn.AXLE_HOLE))
    teeth = int(g.get("teeth", 0))
    center = (
        np.array(g["center"], float)
        if "center" in g
        else (hub.center.copy() if hub is not None else np.zeros(3))
    )
    if "axis" in g:
        axis = np.array(g["axis"], float)
        axis /= np.linalg.norm(axis)
    else:
        axis = hub.axis.copy() if hub is not None else np.array([0.0, 0, 1])
    radius = float(g.get("pitch_radius", 1.25 * teeth))
    c = Connector(
        "teeth",
        cn.GEAR,
        center,
        axis,
        cn._perpendicular(axis, np.array([1.0, 0, 0])),
        float(g.get("face_width", 8.0)),
        body=g.get("body", hub.body if hub is not None else "main"),
        radius=radius,
        teeth=teeth,
        gear_type=g.get("type", "spur"),
    )
    if hub is not None and "center" not in hub.aliases and hub.name != "center":
        hub.aliases.append("center")
    return c


def _rack_connector(g: dict) -> Connector:
    """A rack's teeth: a connector in the middle of the pitch line, its axis along the
    travel, its reference direction out of the toothed face and its length the toothed
    length. A rack has no pitch radius."""
    axis = np.array(g["axis"], float)
    axis /= np.linalg.norm(axis)
    face = np.array(g["face"], float)
    face /= np.linalg.norm(face)
    center = np.array(g.get("center", [0.0, 0, 0]), float)
    center = center + face * (float(g["tip"]) + float(g["root"])) / 2
    return Connector(
        "teeth",
        cn.GEAR,
        center,
        axis,
        face,
        float(g["length"]),
        body=g.get("body", "main"),
        teeth=int(g.get("teeth", 0)),
        gear_type="rack",
    )


def _add_center_alias(conns: list[Connector]) -> None:
    holes = [c for c in conns if c.kind == cn.AXLE_HOLE and np.linalg.norm(c.center) < 2.5]
    if holes and not any("center" in c.aliases for c in conns):
        holes[0].aliases.append("center")


@functools.lru_cache(maxsize=1)
def default_catalog() -> Catalog:
    return Catalog()


def catalog_path() -> Path:
    return Path(str(resources.files("robotbench.data").joinpath("catalog.yaml")))
