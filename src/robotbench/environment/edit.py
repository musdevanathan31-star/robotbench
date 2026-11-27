"""What the field editor changes in an environment folder.

``two_point_pose`` places a model from two marks on the model and the same two marks on the
mat. ``straighten`` turns a photo of a mat into a flat picture from its four corners.
``save_changes`` writes the editor's changes into ``environment.yaml`` with a round-trip
YAML writer, so comments and the order of everything it doesn't touch stay as they were.
``season_fields`` lists the season folders the start screen offers.
"""

from __future__ import annotations

import math
import re
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from robotbench.environment.load import FILE, EnvironmentError_, parse

# --- two-point placement ------------------------------------------------------------------


@dataclass
class TwoPoint:
    at: tuple[float, float, float]  # x mm, y mm, heading deg
    model_mm: float  # distance between the two marks on the model
    mat_mm: float  # and on the mat

    @property
    def mismatch_mm(self) -> float:
        return abs(self.model_mm - self.mat_mm)

    def warning(self, limit_mm: float = 5.0) -> str | None:
        if self.mismatch_mm <= limit_mm:
            return None
        return (
            f"The two marks are {self.model_mm:.0f} mm apart on the model and "
            f"{self.mat_mm:.0f} mm apart on the mat. Check that you clicked matching marks."
        )


def two_point_pose(model_a, model_b, mat_a, mat_b) -> TwoPoint:
    """The pose that puts model marks A and B (model mm: x along the heading, y to the left)
    on mat marks A and B (mat mm). The heading lines A to B up on both, and the midpoint of
    the model's marks lands on the midpoint of the mat's, so a difference in the two
    distances is shared by both marks."""
    ma, mb = np.asarray(model_a, float), np.asarray(model_b, float)
    pa, pb = np.asarray(mat_a, float), np.asarray(mat_b, float)
    dm, dp = mb - ma, pb - pa
    lm, lp = float(np.hypot(*dm)), float(np.hypot(*dp))
    if lm < 1e-6 or lp < 1e-6:
        raise ValueError("Click two different marks.")
    h = math.degrees(math.atan2(dp[1], dp[0]) - math.atan2(dm[1], dm[0])) % 360
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    rot = np.array([[c, -s], [s, c]])
    # Line the midpoints up, so an error in the distance is shared by both marks.
    mid_m, mid_p = (ma + mb) / 2, (pa + pb) / 2
    x, y = mid_p - rot @ mid_m
    return TwoPoint((round(float(x), 1), round(float(y), 1), round(h, 2)), lm, lp)


# --- straightening a photo ----------------------------------------------------------------


def homography(src, dst) -> np.ndarray:
    """The 3x3 map that takes four points src to four points dst."""
    rows = []
    for (x, y), (u, v) in zip(src, dst, strict=True):
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    _, _, vt = np.linalg.svd(np.asarray(rows, float))
    h = vt[-1].reshape(3, 3)
    return h / h[2, 2]


def straighten(image, corners, size_mm, px_per_mm: float = 2.0):
    """A flat mat picture from a photo. ``corners`` are the photo pixels of the mat's bottom
    left, bottom right, top right and top left corners."""
    from PIL import Image

    w, h = int(round(size_mm[0] * px_per_mm)), int(round(size_mm[1] * px_per_mm))
    out_corners = [(0, h), (w, h), (w, 0), (0, 0)]
    # PIL wants the map from output pixels back to photo pixels.
    m = homography(out_corners, corners)
    coeffs = (m.flatten() / m[2, 2])[:8]
    return image.convert("RGB").transform((w, h), Image.PERSPECTIVE, tuple(coeffs), Image.BICUBIC)


# --- saving ---------------------------------------------------------------------------------


def _ryaml():
    from ruamel.yaml import YAML

    y = YAML()
    y.preserve_quotes = True
    y.width = 100
    return y


def _flow(seq):
    from ruamel.yaml.comments import CommentedSeq

    s = CommentedSeq(seq)
    s.fa.set_flow_style()
    return s


def _flow_map(d):
    from ruamel.yaml.comments import CommentedMap

    m = CommentedMap(d)
    m.fa.set_flow_style()
    return m


def _num(v):
    f = float(v)
    return int(f) if f == int(f) else round(f, 2)


def apply_changes(doc, changes: dict) -> None:
    """Put the editor's changes into a round-trip document.

    ``changes`` may hold:
      models: {id: [x, y, heading] or None}
      areas: {name: {kind, name, points, home} or None}   None removes the area
      rules: {match_seconds, height_limit_mm, tokens_start, token_points: {left: points}}
      mat: {image, size_mm}
    """
    for mid, at in (changes.get("models") or {}).items():
        m = next((m for m in doc.get("models") or [] if m.get("id") == mid), None)
        if m is None:
            raise EnvironmentError_(f"There's no model {mid} in this field.")
        if at is None:
            m.pop("at", None)
        else:
            m["at"] = _flow([_num(v) for v in at])
    if "areas" in changes:
        from ruamel.yaml.comments import CommentedMap

        areas = doc.get("areas")
        if areas is None:
            areas = doc["areas"] = CommentedMap()
        for name, a in (changes.get("areas") or {}).items():
            if a is None:
                areas.pop(name, None)
                continue
            new = {"kind": a.get("kind", "scoring")}
            if a.get("name"):
                new["name"] = a["name"]
            if a.get("kind") == "launch" and a.get("home"):
                new["home"] = a["home"]
            new["points"] = _flow([_flow([_num(x), _num(y)]) for x, y in a["points"]])
            areas[name] = _flow_map(new)
    r = changes.get("rules") or {}
    if r:
        from ruamel.yaml.comments import CommentedMap

        rules = doc.get("rules")
        if rules is None:
            rules = doc["rules"] = CommentedMap()
        if r.get("match_seconds") is not None:
            rules["match_seconds"] = _num(r["match_seconds"])
        if r.get("height_limit_mm") is not None:
            insp = rules.get("inspection")
            if insp is None:
                insp = rules["inspection"] = CommentedMap()
            insp["height_limit_mm"] = _num(r["height_limit_mm"])
        if r.get("tokens_start") is not None or r.get("token_points") is not None:
            pt = rules.get("precision_tokens")
            if pt is None:
                pt = rules["precision_tokens"] = CommentedMap()
            if r.get("tokens_start") is not None:
                pt["start"] = int(r["tokens_start"])
            if r.get("token_points") is not None:
                pts = {int(k): int(v) for k, v in r["token_points"].items()}
                pt["points"] = _flow_map(dict(sorted(pts.items())))
    mat = changes.get("mat") or {}
    if mat:
        m = doc.get("mat")
        if m is None:
            from ruamel.yaml.comments import CommentedMap

            m = doc["mat"] = CommentedMap()
        if "image" in mat:
            m["image"] = mat["image"]
        if mat.get("size_mm"):
            m["size_mm"] = _flow([_num(v) for v in mat["size_mm"]])


def save_changes(folder: str | Path, changes: dict) -> None:
    """Write the changes into the folder's environment.yaml. Nothing is written if the
    result doesn't read back as a field."""
    import io

    from ruamel.yaml import YAML

    path = Path(folder) / FILE
    y = _ryaml()
    doc = y.load(path.read_text(encoding="utf-8"))
    apply_changes(doc, changes)
    buf = io.StringIO()
    y.dump(doc, buf)
    text = buf.getvalue()
    parse(YAML(typ="safe").load(text))  # raises EnvironmentError_ with the problem
    path.write_text(text, encoding="utf-8")


# --- season folders -----------------------------------------------------------------------


def examples_fields() -> Path:
    return Path(__file__).resolve().parents[3] / "examples" / "environments"


_YEARS = re.compile(r"(\d{4})(?:-(\d{2}))?")


def season_fields(*folders: Path) -> list[dict]:
    """Every folder with an environment.yaml in the given folders, newest season first:
    {key, name, path, models}. Training fields without a year come last."""
    from ruamel.yaml import YAML

    out = []
    for parent in folders:
        if not parent or not Path(parent).is_dir():
            continue
        for d in sorted(Path(parent).iterdir()):
            f = d / FILE
            if not f.is_file():
                continue
            try:
                data = YAML(typ="safe").load(f.read_text(encoding="utf-8")) or {}
            except Exception:
                continue
            name = str(data.get("season") or d.name)
            m = _YEARS.search(name)
            out.append(
                {
                    "key": d.name,
                    "name": name,
                    "path": str(d.resolve()),
                    "models": len(data.get("models") or []),
                    "year": int(m.group(1)) if m else 0,
                }
            )
    out.sort(key=lambda r: (-r["year"], r["name"]))
    return out


def copy_field(src: str | Path, dest: str | Path) -> Path:
    """Copy a field folder. A mat picture outside the folder is copied in beside
    environment.yaml, so the copy works on its own."""
    src, dest = Path(src), Path(dest)
    if dest.exists():
        raise EnvironmentError_(f"{dest} already exists.")
    shutil.copytree(src, dest, ignore=shutil.ignore_patterns("__pycache__"))
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load((dest / FILE).read_text(encoding="utf-8")) or {}
    image = (data.get("mat") or {}).get("image")
    if image:
        p = (src / image).resolve()
        inside = src.resolve() in p.parents
        if not inside and p.exists():
            shutil.copy2(p, dest / ("mat" + p.suffix.lower()))
            save_changes(dest, {"mat": {"image": "mat" + p.suffix.lower()}})
    return dest
