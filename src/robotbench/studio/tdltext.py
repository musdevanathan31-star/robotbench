"""Line edits to TDL text for the builder.

The builder changes a model by editing its text, so comments and the student's own layout
stay as they are. Each change touches the lines of one part, one statement or one top-level
block. Statements the builder writes are one line each, in YAML flow style:

    - {join: [frame.hole[23], motor_left.left[3]], side: "-"}

Connector references with brackets aren't quoted. The TDL parser quotes them before YAML
reads the file (``tdl.parse.quote_refs``).
"""

from __future__ import annotations

import json
import re

_KEYLINE = re.compile(r"^([A-Za-z_][\w-]*)\s*:(.*)$")
_PLAIN = re.compile(r"^[A-Za-z_][\w./\[\]-]*$")
ORDER = ("insert", "mount", "join", "stack", "place", "use", "mesh", "into", "on", "with", "at",
         "side", "angle", "spin", "flip", "slide", "drive", "as", "pose")


class TextError(Exception):
    """The text has a layout the builder can't edit. The message says what to change."""


def _split(text: str) -> list[str]:
    lines = text.splitlines(keepends=True)
    if lines and not lines[-1].endswith(("\n", "\r")):
        lines[-1] += "\n"
    return lines


def _content(line: str) -> bool:
    s = line.strip()
    return bool(s) and not s.startswith("#")


def blocks(lines: list[str]) -> dict[str, tuple[int, int]]:
    """Top-level key -> (index of its line, index after its last content line)."""
    keys = [(m.group(1), i) for i, ln in enumerate(lines) if (m := _KEYLINE.match(ln))]
    out = {}
    for k, (name, start) in enumerate(keys):
        nxt = keys[k + 1][1] if k + 1 < len(keys) else len(lines)
        end = start + 1
        for j in range(start + 1, nxt):
            if _content(lines[j]):
                end = j + 1
        out[name] = (start, end)
    return out


def _inline(line: str) -> str:
    m = _KEYLINE.match(line)
    rest = m.group(2) if m else ""
    return rest.split(" #", 1)[0].strip()


def _open_block(lines: list[str], key: str, what: str) -> tuple[int, int]:
    """Make sure ``key:`` exists as a block and return its span."""
    found = blocks(lines).get(key)
    if found is None:
        if lines and lines[-1].strip():
            lines.append("\n")
        lines.append(f"{key}:\n")
        return len(lines) - 1, len(lines)
    start, end = found
    value = _inline(lines[start])
    if value in ("{}", "[]", "", "~", "null"):
        if value:
            lines[start] = f"{key}:\n"
        return start, end
    raise TextError(
        f"The {what} are written on one line after '{key}:'. Put each on its own line to "
        "use the builder."
    )


def _indent(lines: list[str], start: int, end: int, dash: bool) -> str:
    for j in range(start + 1, end):
        ln = lines[j]
        if not _content(ln):
            continue
        body = ln.lstrip(" ")
        if dash and not body.startswith("-"):
            continue
        return ln[: len(ln) - len(body)]
    return "  "


def fmt_value(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int | float):
        f = float(v)
        return str(int(f)) if f.is_integer() else f"{f:g}"
    if isinstance(v, list | tuple):
        return "[" + ", ".join(fmt_value(x) for x in v) + "]"
    if isinstance(v, dict):
        return "{" + ", ".join(f"{k}: {fmt_value(x)}" for k, x in v.items()) + "}"
    s = str(v)
    if _PLAIN.match(s) and s not in ("true", "false", "null", "yes", "no", "on", "off"):
        return s
    return json.dumps(s)


def format_statement(stmt: dict) -> str:
    keys = sorted(stmt, key=lambda k: ORDER.index(k) if k in ORDER else len(ORDER))
    parts = []
    for k in keys:
        v = stmt[k]
        parts.append(f"{k}: {json.dumps(v) if k == 'side' else fmt_value(v)}")
    return "{" + ", ".join(parts) + "}"


def add_part(text: str, pid: str, part: str, color: str | None = None) -> str:
    lines = _split(text)
    start, end = _open_block(lines, "parts", "parts")
    ind = _indent(lines, start, end, dash=False)
    spec = {"part": part}
    if color:
        spec["color"] = color
    lines.insert(end, f"{ind}{pid}: {fmt_value(spec)}\n")
    return "".join(lines)


def add_statement(text: str, stmt: dict, first: bool = False) -> str:
    """Add a statement at the end of ``connect:``, or at its start with ``first``."""
    lines = _split(text)
    start, end = _open_block(lines, "connect", "statements")
    ind = _indent(lines, start, end, dash=True)
    at = end
    if first:
        at = next((j for j in range(start + 1, end) if _content(lines[j])), end)
    lines.insert(at, f"{ind}- {format_statement(stmt)}\n")
    return "".join(lines)


# --- the attachment's mount -----------------------------------------------------------------
#
# An attachment file can say how it goes on the robot in a top-level ``mount:`` list. Its
# statements are the ones a start position's ``mount`` in positions.yaml holds: connect
# statements in the robot file's names, where ``ATT`` names the attachment.
#
#     mount:
#       - {insert: ATT/hook_pin_a.b, into: left/rear_beam.hole[6]}

MOUNT_NOTE = "  # How this attachment goes on the robot. ATT is this attachment.\n"


def mount_statements(text: str) -> list[str]:
    """The statements under the top-level ``mount:``, as written, one per list item."""
    lines = _split(text)
    found = blocks(lines).get("mount")
    if found is None:
        return []
    start, end = found
    out = []
    for ln in lines[start + 1 : end]:
        body = ln.strip()
        if body.startswith("- "):
            out.append(body[2:].split(" #", 1)[0].strip())
    return out


def set_mount(text: str, statements: list[str]) -> str:
    """Write the ``mount:`` block with these statements (strings or dicts), after the
    ``connect:`` block. An empty list removes the block."""
    lines = _split(text)
    found = blocks(lines).get("mount")
    body = []
    if statements:
        body = ["mount:\n", MOUNT_NOTE]
        for s in statements:
            body.append(f"  - {s if isinstance(s, str) else format_statement(s)}\n")
    if found is not None:
        start, end = found
        lines[start:end] = body
        return "".join(lines)
    if not body:
        return text
    con = blocks(lines).get("connect")
    at = con[1] if con else len(lines)
    if at > 0 and lines[at - 1].strip():
        body = ["\n"] + body
    if at < len(lines) and lines[at].strip():
        body.append("\n")
    lines[at:at] = body
    return "".join(lines)


def set_place(text: str, pid: str, pose: dict) -> str:
    """Set the ``place`` statement of ``pid`` to ``pose``, adding it first in ``connect:``
    when the file has none."""
    from robotbench.tdl.parse import parse_text

    doc = parse_text(text, "")[0]
    stmt = {"place": pid, "pose": pose}
    for st in doc.statements:
        if st.kind == "place" and str(st.data.get("place")) == pid and st.line:
            keep = {k: v for k, v in st.data.items() if k not in ("place", "pose")}
            return replace_statement(text, st.line, {**stmt, **keep})
    return add_statement(text, stmt, first=True)


def _item_span(lines: list[str], line: int) -> tuple[int, int]:
    """Lines of the list item or mapping entry that starts on 1-based ``line``."""
    i = line - 1
    first = lines[i]
    ind = len(first) - len(first.lstrip(" "))
    j = i + 1
    while j < len(lines):
        ln = lines[j]
        if _content(ln):
            ind_j = len(ln) - len(ln.lstrip(" "))
            if ind_j < ind or (ind_j == ind):
                break
        j += 1
    while j > i + 1 and not _content(lines[j - 1]):
        j -= 1
    return i, j


def replace_statement(text: str, line: int, stmt: dict) -> str:
    lines = _split(text)
    i, j = _item_span(lines, line)
    first = lines[i]
    body = first.lstrip(" ")
    ind = first[: len(first) - len(body)]
    if not body.startswith("-"):
        raise TextError(f"Line {line} isn't a statement in the list.")
    lines[i:j] = [f"{ind}- {format_statement(stmt)}\n"]
    return "".join(lines)


def remove_item(text: str, line: int) -> str:
    """Remove the statement or part declaration that starts on 1-based ``line``."""
    lines = _split(text)
    i, j = _item_span(lines, line)
    del lines[i:j]
    return "".join(lines)


def add_import(text: str, name: str, path: str) -> str:
    lines = _split(text)
    start, end = _open_block(lines, "imports", "imports")
    ind = _indent(lines, start, end, dash=False)
    lines.insert(end, f"{ind}{name}: {fmt_value(path)}\n")
    return "".join(lines)


def set_anchor(text: str, pid: str | None) -> str:
    """Set ``anchor:``, adding the line after the parts when there's none. None removes it."""
    lines = _split(text)
    found = blocks(lines).get("anchor")
    if found is None:
        if pid is None:
            return text
        parts = blocks(lines).get("parts")
        at = parts[1] if parts else len(lines)
        lines.insert(at, f"anchor: {pid}\n")
        return "".join(lines)
    start, end = found
    if pid is None:
        del lines[start:end]
    else:
        lines[start:end] = [f"anchor: {pid}\n"]
    return "".join(lines)


def set_electronics(text: str, electronics: dict) -> str:
    """Write the ``electronics:`` block from a dict. Comments inside the block are lost."""
    lines = _split(text)
    found = blocks(lines).get("electronics")
    body = []
    if electronics:
        body.append("electronics:\n")
        body += _dump(electronics, "  ")
    if found is None:
        if not body:
            return text
        if lines and lines[-1].strip():
            lines.append("\n")
        lines += body
    else:
        start, end = found
        lines[start:end] = body
    return "".join(lines)


def _dump(d: dict, ind: str) -> list[str]:
    out = []
    for k, v in d.items():
        if isinstance(v, dict) and v:
            out.append(f"{ind}{k}:\n")
            out += _dump(v, ind + "  ")
        else:
            out.append(f"{ind}{k}: {fmt_value(v)}\n")
    return out
