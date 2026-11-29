"""Write bodies.json into examples/environments/bioglow-2026/environment.yaml.

Replaces the bodies and joints maps inside each model entry's flow mapping, adds base: [] so
parts no body names still get a box, moves M01's lidar-map body to the m01-stand entry, and
points the M01 scoring at it.
"""
import json
import re
import sys
from pathlib import Path

ENV = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\environment.yaml")
data = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
s = ENV.read_text(encoding="utf-8")


def span(text: str, start: int) -> int:
    """Index just past the '}' that closes the '{' at start."""
    depth = 0
    for i in range(start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i + 1
    raise ValueError("unbalanced")


def flow_list(ids, indent):
    """[a, b, c] wrapped at 96 columns."""
    lines, cur = [], "["
    for k, t in enumerate(ids):
        piece = t + (", " if k < len(ids) - 1 else "]")
        if len(cur) + len(piece) > 96 - indent and cur != "[":
            lines.append(cur.rstrip())
            cur = " " * (indent + 1) + piece
        else:
            cur += piece
    if not ids:
        cur = "[]"
    lines.append(cur)
    return ("\n").join(lines)


def body_map(bodies: dict, existing: dict, indent: int) -> str:
    merged = dict(existing)
    merged.update(bodies)
    merged.setdefault("base", [])
    out = ["{"]
    pad = " " * (indent + 2)
    parts = []
    for name, ids in merged.items():
        key = f"{name}: "
        parts.append(f"{key}{flow_list(ids, indent + 2 + len(key))}")
    return "{" + (",\n" + pad).join(parts) + "}"


def parse_existing_bodies(text: str) -> dict:
    out = {}
    for m in re.finditer(r"([\w-]+):\s*\[([^\]]*)\]", text):
        out[m.group(1)] = [t.strip() for t in m.group(2).split(",") if t.strip()]
    return out


for entry, spec in data.items():
    m = re.search(r"^  - \{id: " + re.escape(entry) + r",", s, re.M)
    assert m, entry
    start = m.start() + 4
    end = span(s, start)
    block = s[start:end]
    indent = 5
    bm = re.search(r"bodies: \{", block)
    if entry == "m01":
        spec["bodies"]["base"] = []
    if bm:
        b0 = bm.start() + len("bodies: ")
        b1 = span(block, b0)
        existing = parse_existing_bodies(block[b0:b1])
        if entry == "m01":
            existing.pop("lidar-map", None)
        if entry == "m12":
            existing.pop("support-tie", None)
            spec["bodies"] = {**existing, **spec["bodies"]}
            existing = {}
        new_b = body_map(spec["bodies"], {k: v for k, v in existing.items() if k not in spec["bodies"]}, indent + 8)
        block = block[:b0] + new_b + block[b1:]
    else:
        new_b = body_map(spec["bodies"], {}, indent + 8)
        block = block[:-1] + f",\n     bodies: {new_b}}}"
    if spec["joints"]:
        jm = re.search(r"joints: \{", block)
        jtext = "{" + ", ".join(f"{k}: {v}" for k, v in spec["joints"].items()) + "}"
        if jm:
            j0 = jm.start() + len("joints: ")
            j1 = span(block, j0)
            block = block[:j0] + jtext + block[j1:]
        else:
            block = block[:-1] + f",\n     joints: {jtext}}}"
    s = s[:start] + block + s[end:]

# M01's LiDAR map is a part of the stand model.
s = s.replace("orientation: m01.lidar-map", "orientation: m01-stand.lidar-map")
s = s.replace("models: [m01]\n", "models: [m01, m01-stand]\n", 1)
old = ("# Bodies and joints list TDL part ids. They are filled for M10 and M12 so far. The\n"
       "# simulator leaves out a body with no part ids, so the conditions on it don't pass yet. A\n"
       "# body called base holds every part no other body names.")
s = s.replace(old, (
    "# Bodies and joints list TDL part ids, one per rigid group the body covers. They come from\n"
    "# the part comments in the fll-sim LDraw files (examples/fll/bioglow/field/README.md). A\n"
    "# body called base holds every part no other body names, such as hose segments and chains."))
ENV.write_text(s, encoding="utf-8")
print("ok")
