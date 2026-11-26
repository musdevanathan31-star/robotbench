"""Read LDCad shadow library snap metas and collect them per part.

The LDCad shadow library (CC BY-SA 4.0, by Roland Melkert) adds ``0 !LDCAD SNAP_*`` lines to
LDraw parts and primitives. A part's snap information is what it inherits from the
subfiles it references (transformed by each reference), changed by its own shadow file:
``SNAP_CLEAR`` drops inherited items, ``SNAP_INCL`` adds another file's items, and
``SNAP_CYL`` adds a cylinder. ``SNAP_GEN`` with a spherical bounding shape adds a ball
(male) or ball cup (female); it is stored as a cylinder with one zero-length section of shape
``SPH`` whose radius is the sphere's. Clips, fingers and the other generic shapes cover parts
outside Technic mechanisms and are skipped.

A cylinder is stored as a frame and a list of sections. The sections run from the frame
origin along the frame's -Y axis, as in the LDCad spec.
"""

from __future__ import annotations

import re
import zipfile
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from robotbench.ldraw.flatten import Resolver
from robotbench.ldraw.library import decode, normalize

_PROP = re.compile(r"\[(\w+)=([^\]]*)\]")
SCALE_TOL = 1e-3


@dataclass(frozen=True)
class Section:
    shape: str  # R round, A axle, S square, _L or L_ flexible extension
    radius: float
    length: float


@dataclass(frozen=True)
class Cylinder:
    gender: str  # "M" or "F"
    sections: tuple[Section, ...]
    frame: np.ndarray  # 4x4, orthonormal rotation; sections run along the frame's -Y
    caps: str = "one"
    slide: bool = False
    id: str = ""
    group: str = ""
    scale: str = "none"

    @property
    def length(self) -> float:
        return sum(s.length for s in self.sections)

    @property
    def start(self) -> np.ndarray:
        return self.frame[:3, 3]

    @property
    def direction(self) -> np.ndarray:
        return -self.frame[:3, 1]

    def __hash__(self) -> int:  # frames are arrays, so hash by identity
        return id(self)


def _floats(text: str) -> list[float]:
    return [float(x) for x in text.split()]


def _props(line: str) -> dict[str, str]:
    return {k.lower(): v.strip() for k, v in _PROP.findall(line)}


def _pose(props: dict[str, str]) -> np.ndarray:
    m = np.eye(4)
    if "ori" in props:
        m[:3, :3] = np.array(_floats(props["ori"])).reshape(3, 3)
    if "pos" in props:
        m[:3, 3] = _floats(props["pos"])
    return m


def _grid(text: str | None) -> list[np.ndarray]:
    """Offsets in the meta's own frame for a grid value.

    Two forms exist: ``Xcnt Zcnt Xstep Zstep`` and ``Xcnt Ycnt Zcnt Xstep Ystep Zstep``.
    A ``C`` before a count centers the grid on that axis.
    """
    if not text:
        return [np.zeros(3)]
    toks = text.split()
    nums: list[tuple[float, bool]] = []
    centered = False
    for t in toks:
        if t.upper() == "C":
            centered = True
            continue
        nums.append((float(t), centered))
        centered = False
    if len(nums) == 4:
        counts = [nums[0], (1, False), nums[1]]
        steps = [nums[2][0], 0.0, nums[3][0]]
    elif len(nums) == 6:
        counts = nums[:3]
        steps = [n for n, _ in nums[3:]]
    else:
        return [np.zeros(3)]
    axes = []
    for (cnt, cen), step in zip(counts, steps, strict=True):
        n = max(1, int(cnt))
        axes.append([k * step - ((n - 1) * step / 2 if cen else 0.0) for k in range(n)])
    return [np.array([x, y, z]) for x in axes[0] for y in axes[1] for z in axes[2]]


def _sections(text: str) -> tuple[Section, ...]:
    toks = text.split()
    return tuple(
        Section(toks[i], float(toks[i + 1]), float(toks[i + 2])) for i in range(0, len(toks) - 2, 3)
    )


def _cylinders(props: dict[str, str]) -> list[Cylinder]:
    secs = _sections(props.get("secs", ""))
    if not secs:
        return []
    pose = _pose(props)
    length = sum(s.length for s in secs)
    centered = props.get("center", "false").lower() == "true"
    out = []
    for off in _grid(props.get("grid")):
        m = pose.copy()
        m[:3, 3] = pose[:3, 3] + pose[:3, :3] @ off
        if centered:
            m[:3, 3] += pose[:3, :3] @ np.array([0.0, length / 2, 0.0])
        out.append(
            Cylinder(
                gender="F" if props.get("gender", "M").upper().startswith("F") else "M",
                sections=secs,
                frame=m,
                caps=props.get("caps", "one").lower(),
                slide=props.get("slide", "false").lower() == "true",
                id=props.get("id", ""),
                group=props.get("group", ""),
                scale=props.get("scale", "none").lower(),
            )
        )
    return out


def _spheres(props: dict[str, str]) -> list[Cylinder]:
    """Balls and ball cups from a SNAP_GEN meta whose bounding shape is a sphere."""
    bound = props.get("bounding", "").split()
    if len(bound) < 2 or bound[0].lower() != "sph":
        return []
    pose = _pose(props)
    out = []
    for off in _grid(props.get("grid")):
        m = pose.copy()
        m[:3, 3] = pose[:3, 3] + pose[:3, :3] @ off
        out.append(
            Cylinder(
                gender="F" if props.get("gender", "M").upper().startswith("F") else "M",
                sections=(Section("SPH", float(bound[1]), 0.0),),
                frame=m,
                caps="none",
                id=props.get("id", ""),
                group=props.get("group", ""),
            )
        )
    return out


def transform(c: Cylinder, m: np.ndarray) -> Cylinder | None:
    """Move a cylinder into a parent file's coordinates, or drop it if the scale rules say so."""
    a = m[:3, :3] @ c.frame[:3, :3]
    scales = np.linalg.norm(a, axis=0)  # stretch along the cylinder's own x, y and z
    sx, sy, sz = scales
    one = np.abs(scales - 1) < SCALE_TOL
    sections = c.sections
    if not one.all():
        y_only = one[0] and one[2]
        r_only = one[1] and abs(sx - sz) < SCALE_TOL
        mode = c.scale
        if (mode in ("yonly", "yandr")) and y_only:
            sections = tuple(replace(s, length=s.length * sy) for s in sections)
        elif (mode in ("ronly", "yandr")) and r_only:
            sections = tuple(replace(s, radius=s.radius * sx) for s in sections)
        else:
            return None
    rot = a / scales
    if np.linalg.det(rot) < 0:
        rot[:, 0] = -rot[:, 0]  # mirrored reference: flip one radius axis back
    frame = np.eye(4)
    frame[:3, :3] = rot
    frame[:3, 3] = m[:3, :3] @ c.frame[:3, 3] + m[:3, 3]
    return replace(c, frame=frame, sections=sections)


class ShadowLibrary:
    """Shadow files from the LDCad shadow library, read from its zip or an unpacked folder."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._files: dict[str, str] = {}
        if self.path.is_dir():
            for f in self.path.rglob("*.dat"):
                rel = f.relative_to(self.path).as_posix().lower()
                self._files[rel] = str(f)
            self._zip = None
        else:
            self._zip = zipfile.ZipFile(self.path)
            for n in self._zip.namelist():
                low = n.lower()
                if low.endswith(".dat"):
                    rel = low.split("/", 1)[1] if "/" in low else low
                    self._files[rel] = n

    def text(self, name: str) -> str | None:
        name = normalize(name)
        for prefix in ("parts/", "p/", ""):
            key = self._files.get(prefix + name)
            if key is not None:
                if self._zip is not None:
                    return decode(self._zip.read(key))
                return decode(Path(key).read_bytes())
        return None

    def __contains__(self, name: str) -> bool:
        return self.text(name) is not None


class SnapResolver:
    """Snap cylinders of LDraw files, with inheritance through subfile references."""

    def __init__(self, shadow: ShadowLibrary | None, resolver: Resolver):
        self.shadow = shadow
        self.resolver = resolver
        self._memo: dict[str, list[Cylinder]] = {}
        self.has_shadow: dict[str, bool] = {}

    def cylinders(self, name: str, _stack: frozenset[str] = frozenset()) -> list[Cylinder]:
        name = normalize(name)
        if name in self._memo:
            return self._memo[name]
        if name in _stack:
            return []
        stack = _stack | {name}
        items: list[Cylinder] = []
        f = self.resolver.get(name)
        if f is not None:
            for ref in f.refs:
                for c in self.cylinders(ref.name, stack):
                    t = transform(c, ref.matrix)
                    if t is not None:
                        items.append(t)
        text = self.shadow.text(name) if self.shadow is not None else None
        self.has_shadow[name] = text is not None
        for line in (text or "").splitlines():
            words = line.split()
            if len(words) < 3 or words[0] != "0" or words[1] != "!LDCAD":
                continue
            kind = words[2].upper()
            props = _props(line)
            if kind == "SNAP_CLEAR":
                cid = props.get("id", "")
                items = [c for c in items if cid and c.id.lower() != cid.lower()]
            elif kind == "SNAP_INCL" and "ref" in props:
                pose = _pose(props)
                if "scale" in props:
                    pose[:3, :3] = pose[:3, :3] @ np.diag(_floats(props["scale"]))
                sub = self.cylinders(props["ref"], stack)
                for off in _grid(props.get("grid")):
                    m = pose.copy()
                    m[:3, 3] = pose[:3, 3] + pose[:3, :3] @ off
                    for c in sub:
                        t = transform(c, m)
                        if t is not None:
                            items.append(replace(t, id=props.get("id", t.id)))
            elif kind == "SNAP_CYL":
                items.extend(_cylinders(props))
            elif kind == "SNAP_GEN":
                items.extend(_spheres(props))
        self._memo[name] = items
        return items
