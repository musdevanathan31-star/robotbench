"""Diagnostics returned by the TDL validator.

Each diagnostic has a code, the YAML path of the statement it concerns, the line number in
the file when known, a message and an optional fix. Codes are grouped by range:

E1xx syntax and schema, E2xx connections, E3xx geometry, E4xx loops and locked mechanisms,
W5xx warnings.
"""

from __future__ import annotations

from dataclasses import dataclass

CODES = {
    "E101": "YAML syntax error",
    "E102": "missing or invalid top-level field",
    "E103": "unknown part type",
    "E104": "unknown color",
    "E105": "unknown part id",
    "E106": "unknown connector",
    "E107": "invalid statement",
    "E108": "invalid option value",
    "E109": "duplicate part id",
    "E201": "connector kinds can't join",
    "E202": "station outside the male connector",
    "E203": "gears don't mesh",
    "E204": "axle in an axle hole turned by a non-multiple of 90 degrees",
    "E205": "two parts in one hole",
    "E301": "parts overlap",
    "E302": "connector already used",
    "E303": "part not connected to the anchor",
    "E401": "loop can't close",
    "E402": "mechanism locked by conflicting gear ratios",
    "W503": "motor or sensor not wired to a port",
    "W504": "approximate or raw LDraw part",
    "W505": "default station used for an axle",
    "W506": "part has no connections",
    "W507": "gear near another gear without meshing",
    "W508": "gear turns about an axis off its center",
}


@dataclass
class Diagnostic:
    code: str
    path: str
    message: str
    fix: str | None = None
    line: int | None = None  # 1-based

    @property
    def severity(self) -> str:
        return "warning" if self.code.startswith("W") else "error"

    def to_dict(self) -> dict:
        d = {"code": self.code, "path": self.path, "message": self.message}
        if self.fix:
            d["fix"] = self.fix
        if self.line is not None:
            d["line"] = self.line
        return d

    def __str__(self) -> str:
        where = f"line {self.line}, " if self.line is not None else ""
        fix = f" Fix: {self.fix}" if self.fix else ""
        return f"{self.code} ({where}{self.path}): {self.message}{fix}"


def has_errors(diags: list[Diagnostic]) -> bool:
    return any(d.severity == "error" for d in diags)
