"""LDraw colors from LDConfig.ldr, plus direct colors (0x2RRGGBB).

Code 16 is the main color, inherited from the parent reference. Code 24 is the edge color of
the main color. Inside flattened part meshes an edge-of-color is stored as ``-(code + 1)``
(see ``flatten.py``), and ``resolve`` turns any stored code into an RGBA value.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

MAIN = 16
EDGE = 24
DEFAULT_MAIN = 7  # light gray, used when the top-level model leaves the color at 16


@dataclass(frozen=True)
class Color:
    code: int
    name: str
    rgb: tuple[float, float, float]
    edge: tuple[float, float, float]
    alpha: float = 1.0
    finish: str = ""  # CHROME, PEARLESCENT, RUBBER, METAL, MATTE_METALLIC, or ""

    @property
    def rgba(self) -> tuple[float, float, float, float]:
        return (*self.rgb, self.alpha)


def _hex(value: str) -> tuple[float, float, float]:
    v = value.lstrip("#")
    if v.lower().startswith("0x"):
        v = v[2:]
    v = v[-6:]
    return (int(v[0:2], 16) / 255, int(v[2:4], 16) / 255, int(v[4:6], 16) / 255)


_COLOUR = re.compile(r"^\s*0\s+!COLOUR\s+(\S+)\s+(.*)$", re.I)


class ColorTable:
    def __init__(self, ldconfig_text: str | None = None):
        self.colors: dict[int, Color] = {}
        self._names: dict[str, int] | None = None
        if ldconfig_text:
            self._parse(ldconfig_text)
        self.colors.setdefault(MAIN, Color(MAIN, "Main_Colour", (0.5, 0.5, 0.5), (0.2, 0.2, 0.2)))
        self.colors.setdefault(EDGE, Color(EDGE, "Edge_Colour", (0.5, 0.5, 0.5), (0.2, 0.2, 0.2)))

    def _parse(self, text: str) -> None:
        pending_edges: list[tuple[str, int, str]] = []
        for line in text.splitlines():
            m = _COLOUR.match(line)
            if not m:
                continue
            name, rest = m.group(1), m.group(2).split()
            fields: dict[str, str] = {}
            finish = ""
            i = 0
            while i < len(rest):
                key = rest[i].upper()
                if key in ("CODE", "VALUE", "EDGE", "ALPHA", "LUMINANCE") and i + 1 < len(rest):
                    fields[key] = rest[i + 1]
                    i += 2
                    continue
                if key in ("CHROME", "PEARLESCENT", "RUBBER", "MATTE_METALLIC", "METAL"):
                    finish = key
                elif key == "MATERIAL":
                    finish = rest[i + 1].upper() if i + 1 < len(rest) else "MATERIAL"
                    break
                i += 1
            if "CODE" not in fields or "VALUE" not in fields:
                continue
            code = int(fields["CODE"])
            edge = fields.get("EDGE", "#333333")
            alpha = int(fields.get("ALPHA", "255")) / 255
            if edge.startswith("#") or edge.lower().startswith("0x"):
                edge_rgb = _hex(edge)
            else:
                pending_edges.append((name, code, edge))
                edge_rgb = (0.2, 0.2, 0.2)
            self.colors[code] = Color(code, name, _hex(fields["VALUE"]), edge_rgb, alpha, finish)
        for name, code, edge_code in pending_edges:  # EDGE given as another color's code
            ref = self.colors.get(int(edge_code))
            if ref:
                c = self.colors[code]
                self.colors[code] = Color(code, name, c.rgb, ref.rgb, c.alpha, c.finish)

    def get(self, code: int) -> Color:
        c = self.colors.get(code)
        if c is not None:
            return c
        if code >= 0x2000000:  # direct color 0x2RRGGBB (0x3 dithered is drawn the same way)
            rgb = ((code >> 16 & 255) / 255, (code >> 8 & 255) / 255, (code & 255) / 255)
            c = Color(code, f"0x{code:X}", rgb, (0.2, 0.2, 0.2))
            self.colors[code] = c
            return c
        return self.colors[MAIN]

    def resolve(self, code: int, main: int) -> tuple[float, float, float, float]:
        """RGBA for a stored face or line code, with ``main`` standing in for code 16."""
        if code == MAIN:
            return self.get(main).rgba
        if code == EDGE:
            return (*self.get(main).edge, 1.0)
        if code < 0:  # edge color of a fixed color
            return (*self.get(-code - 1).edge, 1.0)
        return self.get(code).rgba

    def is_main(self, code: int) -> bool:
        return code in (MAIN, EDGE)


def color_key(name: str) -> str:
    """Normalized color name: lower case, hyphens, American 'gray'."""
    return name.strip().lower().replace("_", "-").replace(" ", "-").replace("grey", "gray")


def lookup(table: ColorTable, value: str | int) -> int | None:
    """LDraw color code for a name such as ``dark-bluish-gray``, a code, or None."""
    if isinstance(value, int):
        return value if value in table.colors or value >= 0x2000000 else None
    s = str(value).strip()
    if s.lstrip("-").isdigit():
        return lookup(table, int(s))
    if s.startswith("#") and len(s) == 7:
        return 0x2000000 | int(s[1:], 16)
    key = color_key(s)
    if table._names is None:
        table._names = {color_key(c.name): code for code, c in table.colors.items()}
    return table._names.get(key)
