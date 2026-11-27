"""Parse a TDL file into a Document, keeping line numbers for diagnostics.

TDL is YAML. The parser checks the document's shape (E1xx). Whether parts, connectors and
connections make sense is checked later, during expansion and placement.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from robotbench.tdl.diagnostics import Diagnostic

VERSION = "0.1"
STATEMENT_KEYS = ("insert", "mount", "join", "stack", "place", "mesh", "use")
OPTION_KEYS = {
    "at",
    "into",
    "on",
    "with",
    "side",
    "angle",
    "spin",
    "flip",
    "slide",
    "drive",
    "pose",
    "as",
    "ports",
    "color",
    "id",
    "step",
}
TOP_KEYS = {
    "tdl",
    "name",
    "description",
    "parts",
    "anchor",
    "connect",
    "subassemblies",
    "electronics",
    "program",
    "notes",
    "imports",
    "ports",
    # How an attachment goes on the robot; read by studio.live.fit_text, not by placement.
    "mount",
}


@dataclass
class PartDecl:
    id: str
    part: str
    color: str | int | None
    path: str
    line: int | None
    hidden: bool = False


@dataclass
class Stmt:
    kind: str
    data: dict
    path: str
    line: int | None
    step: int = 0


@dataclass
class SubDef:
    name: str
    parts: dict[str, PartDecl]
    statements: list[Stmt]
    ports: dict[str, str]
    anchor: str | None
    path: str
    # The names a 'use' inside this subassembly looks up first: the subassemblies and imports
    # of the file that defines it, or of the imported file itself. Names are scoped to the
    # file that declares them, so an imported file's 'tree' doesn't clash with another 'tree'
    # in the file that imports it.
    scope: dict[str, SubDef] | None = field(default=None, repr=False, compare=False)
    # The file an import was read from, so files kept next to it (a .collision.yaml) can be
    # found. Empty for a subassembly written inside a file.
    file: str = ""


@dataclass
class Document:
    name: str = ""
    version: str = VERSION
    parts: dict[str, PartDecl] = field(default_factory=dict)
    anchor: str | None = None
    statements: list[Stmt] = field(default_factory=list)
    subassemblies: dict[str, SubDef] = field(default_factory=dict)
    electronics: dict = field(default_factory=dict)
    program: dict | str | None = None
    source: str = ""
    ports: dict[str, str] = field(default_factory=dict)
    # (path, text) of every file this document imports, directly or through another import.
    deps: list[tuple[str, str]] = field(default_factory=list)


def _line(node: Any, key: Any = None) -> int | None:
    lc = getattr(node, "lc", None)
    if lc is None:
        return None
    try:
        if key is not None:
            return lc.key(key)[0] + 1
        return lc.line + 1
    except (KeyError, TypeError, IndexError, AttributeError):
        return None


def _item_line(seq: Any, i: int) -> int | None:
    lc = getattr(seq, "lc", None)
    try:
        return lc.item(i)[0] + 1 if lc is not None else None
    except (KeyError, TypeError, IndexError, AttributeError):
        return None


def _plain(x: Any) -> Any:
    """Convert ruamel containers to plain dicts and lists."""
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_plain(v) for v in x]
    return x


# A connector reference such as frame_l.hole[3] or hub.left[2]. Inside YAML flow collections
# ([...] and {...}) the brackets would end the scalar, so such references get quoted first.
_REF = re.compile(r"(?<![\"'\w/.-])([A-Za-z_][\w/-]*\.[A-Za-z_]\w*\[\d+(?:\s*,\s*\d+)?\])")


def quote_refs(text: str) -> str:
    out = []
    for line in text.splitlines(keepends=True):
        code, hash_, comment = line.partition(" #")
        out.append(_REF.sub(lambda m: f'"{m.group(1)}"', code) + hash_ + comment)
    return "".join(out)


_stack: set[str] = set()


def parse_text(text: str, source: str = "") -> tuple[Document, list[Diagnostic]]:
    from ruamel.yaml import YAML
    from ruamel.yaml.error import YAMLError

    diags: list[Diagnostic] = []
    doc = Document(source=source)
    try:
        raw = YAML(typ="rt").load(quote_refs(text))
    except YAMLError as e:
        mark = getattr(e, "problem_mark", None)
        line = mark.line + 1 if mark is not None else None
        msg = getattr(e, "problem", None) or str(e).splitlines()[0]
        diags.append(Diagnostic("E101", "", f"YAML syntax error: {msg}.", line=line))
        return doc, diags
    if not isinstance(raw, dict):
        diags.append(Diagnostic("E102", "", "The file must be a YAML mapping with 'parts'."))
        return doc, diags

    for k in raw:
        if str(k) not in TOP_KEYS:
            diags.append(
                Diagnostic(
                    "E102",
                    str(k),
                    f"Unknown top-level field '{k}'.",
                    f"Use one of: {', '.join(sorted(TOP_KEYS))}.",
                    _line(raw, k),
                )
            )
    ver = raw.get("tdl")
    if ver is None:
        diags.append(
            Diagnostic("E102", "tdl", "Missing 'tdl: 0.1'.", "Add 'tdl: 0.1' as the first line.", 1)
        )
    elif str(ver) != VERSION:
        diags.append(
            Diagnostic(
                "E102",
                "tdl",
                f"TDL version {ver} isn't supported; use {VERSION}.",
                line=_line(raw, "tdl"),
            )
        )
    doc.name = str(raw.get("name", "") or "")
    # A file that only imports other files and joins them needs no parts of its own.
    parts_node = raw.get("parts")
    if parts_node is None and raw.get("imports"):
        parts_node = {}
    doc.parts = _parse_parts(parts_node, "parts", raw, diags)
    anchor = raw.get("anchor")
    doc.anchor = str(anchor) if anchor is not None else None
    doc.statements = _parse_statements(raw.get("connect"), "connect", diags)
    subs = raw.get("subassemblies") or {}
    if not isinstance(subs, dict):
        diags.append(
            Diagnostic(
                "E102",
                "subassemblies",
                "'subassemblies' must be a mapping.",
                line=_line(raw, "subassemblies"),
            )
        )
        subs = {}
    for sname, sraw in subs.items():
        path = f"subassemblies.{sname}"
        if not isinstance(sraw, dict):
            diags.append(
                Diagnostic(
                    "E102",
                    path,
                    f"Subassembly '{sname}' must be a mapping.",
                    line=_line(subs, sname),
                )
            )
            continue
        ports = {str(k): str(v) for k, v in (sraw.get("ports") or {}).items()}
        doc.subassemblies[str(sname)] = SubDef(
            str(sname),
            _parse_parts(sraw.get("parts"), f"{path}.parts", sraw, diags),
            _parse_statements(sraw.get("connect"), f"{path}.connect", diags),
            ports,
            str(sraw["anchor"]) if sraw.get("anchor") is not None else None,
            path,
            doc.subassemblies,
        )
    imports = raw.get("imports") or {}
    if not isinstance(imports, dict):
        diags.append(
            Diagnostic(
                "E102",
                "imports",
                "'imports' must map names to TDL files.",
                line=_line(raw, "imports"),
            )
        )
        imports = {}
    for iname, ipath in imports.items():
        path = f"imports.{iname}"
        base = Path(source).parent if source else Path.cwd()
        target = (base / str(ipath)).resolve()
        if str(target) in _stack:
            diags.append(
                Diagnostic("E102", path, f"'{ipath}' imports itself.", line=_line(imports, iname))
            )
            continue
        if not target.exists():
            diags.append(
                Diagnostic(
                    "E102",
                    path,
                    f"Imported file '{ipath}' doesn't exist.",
                    line=_line(imports, iname),
                )
            )
            continue
        sub_text = target.read_text(encoding="utf-8")
        _stack.add(str(target))
        try:
            sub, sub_diags = _parse_import(sub_text, str(target))
        finally:
            _stack.discard(str(target))
        doc.deps.append((str(target), sub_text))
        doc.deps.extend(sub.deps)
        for d in sub_diags:
            d.path = f"{target.name}:{d.path}"
        diags.extend(sub_diags)
        # Names from inside the import stay visible here unless this file declares them too.
        for k, v in sub.subassemblies.items():
            doc.subassemblies.setdefault(k, v)
        doc.subassemblies[str(iname)] = SubDef(
            str(iname),
            sub.parts,
            sub.statements,
            sub.ports,
            sub.anchor,
            path,
            sub.subassemblies,
            file=str(target),
        )
    doc.ports = {str(k): str(v) for k, v in (raw.get("ports") or {}).items()}
    doc.electronics = _plain(raw.get("electronics") or {})
    doc.program = _plain(raw.get("program"))
    return doc, diags


def _parse_parts(node: Any, path: str, parent: Any, diags: list[Diagnostic]) -> dict:
    out: dict[str, PartDecl] = {}
    if node is None:
        if path == "parts":
            diags.append(
                Diagnostic(
                    "E102",
                    "parts",
                    "Missing 'parts'.",
                    "Add a 'parts' mapping of id: {part: <catalog name>}.",
                )
            )
        return out
    if not isinstance(node, dict):
        diags.append(
            Diagnostic(
                "E102",
                path,
                "'parts' must be a mapping of id: {part: ...}.",
                line=_line(parent, path.rsplit(".", 1)[-1]),
            )
        )
        return out
    for pid, spec in node.items():
        p = f"{path}.{pid}"
        line = _line(node, pid)
        pid = str(pid)
        if "." in pid or "/" in pid or not pid:
            diags.append(
                Diagnostic(
                    "E102",
                    p,
                    f"Part id '{pid}' can't contain '.' or '/'.",
                    "Use letters, digits, '_' and '-'.",
                    line,
                )
            )
            continue
        if isinstance(spec, str):
            spec = {"part": spec}
        if not isinstance(spec, dict) or "part" not in spec:
            diags.append(
                Diagnostic("E102", p, f"Part '{pid}' needs 'part: <catalog name>'.", line=line)
            )
            continue
        out[pid] = PartDecl(
            pid, str(spec["part"]), spec.get("color"), p, line, bool(spec.get("hidden", False))
        )
    return out


def _parse_statements(node: Any, path: str, diags: list[Diagnostic]) -> list[Stmt]:
    out: list[Stmt] = []
    if node is None:
        return out
    if not isinstance(node, list):
        diags.append(Diagnostic("E102", path, f"'{path}' must be a list of statements."))
        return out
    step = 0
    for i, item in enumerate(node):
        p = f"{path}[{i}]"
        line = _item_line(node, i)
        if isinstance(item, dict) and set(map(str, item)) == {"step"}:
            step += 1
            continue
        if not isinstance(item, dict):
            diags.append(
                Diagnostic(
                    "E107",
                    p,
                    "A statement must be a mapping such as "
                    "{insert: axle1, into: beam1.hole[3], at: 1}.",
                    line=line,
                )
            )
            continue
        keys = [str(k) for k in item]
        kinds = [k for k in keys if k in STATEMENT_KEYS]
        if len(kinds) != 1:
            what = "no statement keyword" if not kinds else f"several keywords ({', '.join(kinds)})"
            diags.append(
                Diagnostic(
                    "E107",
                    p,
                    f"Statement has {what}.",
                    f"Use exactly one of: {', '.join(STATEMENT_KEYS)}.",
                    line,
                )
            )
            continue
        unknown = [k for k in keys if k not in STATEMENT_KEYS and k not in OPTION_KEYS]
        if unknown:
            diags.append(
                Diagnostic(
                    "E107",
                    p,
                    f"Unknown field(s) {', '.join(unknown)}.",
                    f"Allowed options: {', '.join(sorted(OPTION_KEYS))}.",
                    line,
                )
            )
        data = _plain(item)
        if "step" in data:
            step += 1
            data.pop("step")
        out.append(Stmt(kinds[0], data, p, line, step))
    return out


# Parsed imports by path. An app that places the same model after every edit parses the
# imported files again each time, and YAML parsing is most of a placement's time. An entry
# is used only when the file and every file it imports still have the text it was parsed
# from, and the caller gets a deep copy.
_IMPORTS: dict[str, tuple[str, Document, list[Diagnostic]]] = {}
_IMPORTS_MAX = 64


def _parse_import(text: str, path: str) -> tuple[Document, list[Diagnostic]]:
    import copy

    hit = _IMPORTS.get(path)
    if hit is not None and hit[0] == text:
        try:
            fresh = all(Path(p).read_text(encoding="utf-8") == t for p, t in hit[1].deps)
        except OSError:
            fresh = False
        if fresh:
            return copy.deepcopy((hit[1], hit[2]))
    sub, diags = parse_text(text, path)
    if len(_IMPORTS) >= _IMPORTS_MAX:
        _IMPORTS.pop(next(iter(_IMPORTS)))
    _IMPORTS[path] = (text, sub, diags)
    return copy.deepcopy((sub, diags))


def parse_file(path: str | Path) -> tuple[Document, list[Diagnostic]]:
    p = Path(path)
    return parse_text(p.read_text(encoding="utf-8"), str(p))
