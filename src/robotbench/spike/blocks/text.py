"""The text form of word-block programs.

One line per block, worded as in the SPIKE App, nested by indentation (two spaces per
level). Reporters go in parentheses and conditions in angle brackets, as in scratchblocks:

    when program starts
      set movement motors to A+B
      set movement speed to 50 %
      move forward for 20 cm
      C run clockwise for 90 degrees
      forever
        if <D is color red ?> then
          stop moving
          play beep 60 for 0.2 seconds

Colors are written by name (red, yellow, green, azure, blue, magenta, black, white, none),
pairs as A+B, steering as a number from -100 to 100, and variables as [name] where a
statement sets them or (name) where an expression reads them.
"""

from __future__ import annotations

import difflib
import re
from dataclasses import dataclass

from robotbench.spike.blocks.model import Block, Program, Var
from robotbench.spike.blocks.spec import (
    BLOCK_BY_OP,
    BLOCKS,
    COLOR_BY_CODE,
    COLOR_BY_NAME,
    SELECTORS,
)

INDENT = "  "


def _is_color(selector: str | None) -> bool:
    return bool(selector) and selector.endswith(("color-selector", "color-selector-vertical"))


def _opens(s: str, i: int) -> bool:
    """True if s[i] opens a bracket group; '<' followed by a space or digit is less-than."""
    c = s[i]
    if c != "<":
        return c in "(["
    return i + 1 < len(s) and s[i + 1] not in " =0123456789-"


class TextError(ValueError):
    def __init__(self, line: int, message: str):
        super().__init__(f"line {line}: {message}")
        self.line = line


# --- rendering --------------------------------------------------------------------------------


def _label(arg, value) -> str:
    if isinstance(value, Block):
        return render_expr(value)
    if isinstance(value, Var):
        return f"({value.name})" if arg.kind not in ("var",) else f"[{value.name}]"
    if arg.kind == "sel":
        sel = SELECTORS.get(arg.selector, {})
        if _is_color(arg.selector):
            return COLOR_BY_CODE.get(str(value), str(value))
        for lab, val in sel.get("options", []):
            if str(val) == str(value):
                return lab.replace(" ", "")
        return _num_text(value)
    if arg.kind == "field":
        for lab, val in arg.options:
            if str(val) == str(value):
                return lab
        return str(value)
    if arg.kind in ("var",):
        return f"[{value}]"
    if arg.kind in ("broadcast", "broadcast_input"):
        return f"[{value}]"
    if arg.kind == "text":
        s = _num_text(value)
        return s if re.fullmatch(r"-?\d+(\.\d+)?", s) else f'"{s}"'
    return _num_text(value)


def _num_text(v) -> str:
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    return "" if v is None else str(v)


def _line(b: Block) -> str:
    spec = b.spec
    if spec is None:
        return f"unsupported {b.op}"
    out = []
    for tok in re.split(r"(%[A-Z_0-9]+)", spec.msg):
        if tok.startswith("%") and len(tok) > 1:
            arg = spec.arg(tok[1:])
            if arg is not None and arg.kind == "stack":
                break  # the line ends where the first statement input starts
            if arg is None:
                continue
            out.append(_label(arg, b.args.get(arg.name, arg.default)))
        else:
            out.append(tok)
    return re.sub(r"\s+", " ", "".join(out)).strip()


def render_expr(b: Block) -> str:
    spec = b.spec
    text = _line(b)
    if b.op == "data_variable":
        v = b.args.get("VARIABLE")
        return f"({v.name if isinstance(v, Var) else v})"
    return f"<{text}>" if spec is not None and spec.kind == "boolean" else f"({text})"


def render_stack(blocks: list[Block], depth: int = 0) -> list[str]:
    lines = []
    if blocks and blocks[0].spec is not None and blocks[0].spec.kind == "hat" and depth == 0:
        return [_line(blocks[0])] + render_stack(blocks[1:], 1)
    for b in blocks:
        lines.append(INDENT * depth + _line(b))
        spec = b.spec
        if spec is None:
            continue
        for a in spec.args:
            if a.kind == "stack":
                if a.name == "SUBSTACK2":
                    lines.append(INDENT * depth + "else")
                lines += render_stack(b.args.get(a.name) or [], depth + 1)
    return lines


def render(prog: Program) -> str:
    out = []
    for k, st in enumerate(prog.stacks):
        if k:
            out.append("")
        out += render_stack(st)
    return "\n".join(out) + "\n"


# --- parsing ----------------------------------------------------------------------------------


def _tokens(s: str) -> list[str]:
    """Words, numbers, quoted strings and bracketed groups (), <>, [] as single tokens."""
    out, i = [], 0
    pairs = {"(": ")", "<": ">", "[": "]"}
    while i < len(s):
        c = s[i]
        if c.isspace():
            i += 1
            continue
        if c in pairs and _opens(s, i):
            close, depth, j = pairs[c], 0, i
            while j < len(s):
                if s[j] == c and (c != "<" or _opens(s, j)):
                    depth += 1
                elif s[j] == close and (close != ">" or s[j - 1] != " "):
                    depth -= 1
                    if depth == 0:
                        break
                j += 1
            out.append(s[i : j + 1])
            i = j + 1
            continue
        if c == '"':
            j = s.index('"', i + 1) if '"' in s[i + 1 :] else len(s) - 1
            out.append(s[i : j + 1])
            i = j + 1
            continue
        j = i
        while j < len(s) and not s[j].isspace():
            j += 1
        out.append(s[i:j])
        i = j
    return out


@dataclass
class _Template:
    spec: object
    parts: list  # literal word lists and arg names, in order


def _templates():
    out = []
    for spec in BLOCKS:
        parts = []
        for tok in re.split(r"(%[A-Z_0-9]+)", spec.msg):
            if tok.startswith("%") and len(tok) > 1:
                arg = spec.arg(tok[1:])
                if arg is not None and arg.kind != "stack":
                    parts.append(arg)
            else:
                parts += tok.split()
        out.append(_Template(spec, parts))
    return out


TEMPLATES = _templates()


def _arg_options(arg) -> list[tuple[list[str], object]]:
    """(label words, value) choices for a selector or field argument."""
    if arg.kind == "field":
        return [(lab.split(), val) for lab, val in arg.options]
    sel = SELECTORS.get(arg.selector, {})
    if _is_color(arg.selector):
        return [([name], code) for name, code in COLOR_BY_NAME.items()]
    return [([lab.replace(" ", "")], val) for lab, val in sel.get("options", [])]


def _value(arg, tok: str, line: int):
    if tok.startswith("(") and tok.endswith(")"):
        inner = tok[1:-1].strip()
        if re.fullmatch(r"-?\d+(\.\d+)?", inner):
            return _number(inner)
        return parse_expr(inner, line, want="reporter")
    if tok.startswith("<") and tok.endswith(">"):
        return parse_expr(tok[1:-1].strip(), line, want="boolean")
    if tok.startswith("[") and tok.endswith("]"):
        return Var(tok[1:-1].strip())
    if tok.startswith('"') and tok.endswith('"'):
        return tok[1:-1]
    if arg.kind in ("num", "posnum", "whole") or (
        arg.kind == "sel" and "options" not in SELECTORS.get(arg.selector, {})
    ):
        try:
            return _number(tok)
        except ValueError:
            if arg.kind == "sel" and SELECTORS.get(arg.selector, {}).get("value") == "matrix":
                return tok
            raise
    return tok


def _number(s: str):
    f = float(s)
    return int(f) if f.is_integer() else f


def _match(tpl: _Template, toks: list[str], line: int):
    """Arguments if the tokens fit the template, else None."""
    args: dict = {}

    def go(pi: int, ti: int) -> bool:
        if pi == len(tpl.parts):
            return ti == len(toks)
        part = tpl.parts[pi]
        if isinstance(part, str):
            if ti < len(toks) and toks[ti].lower() == part.lower():
                return go(pi + 1, ti + 1)
            return False
        arg = part
        if arg.kind in ("sel", "field") and _arg_options(arg):
            for words, val in sorted(_arg_options(arg), key=lambda o: -len(o[0])):
                n = len(words)
                if [t.lower() for t in toks[ti : ti + n]] == [w.lower() for w in words]:
                    args[arg.name] = val
                    if go(pi + 1, ti + n):
                        return True
            if ti < len(toks) and toks[ti][:1] in "(<":
                args[arg.name] = _value(arg, toks[ti], line)
                return go(pi + 1, ti + 1)
            return False
        if ti >= len(toks):
            return False
        if arg.kind == "bool" and not toks[ti].startswith("<"):
            return False
        try:
            args[arg.name] = _value(arg, toks[ti], line)
        except (ValueError, TextError):
            return False
        return go(pi + 1, ti + 1)

    return args if go(0, 0) else None


def parse_line(text: str, line: int = 0, want: str | None = None) -> Block:
    toks = _tokens(text)
    for tpl in TEMPLATES:
        if want and tpl.spec.kind not in ((want,) if want != "reporter" else ("reporter",)):
            continue
        if not want and tpl.spec.kind in ("reporter", "boolean"):
            continue
        args = _match(tpl, toks, line)
        if args is not None:
            for a in tpl.spec.args:
                if a.kind == "var" and isinstance(args.get(a.name), Var):
                    pass
            return Block(tpl.spec.op, args)
    examples = [_line(Block(t.spec.op, {})) for t in TEMPLATES]
    close = difflib.get_close_matches(text, examples, n=2, cutoff=0.4)
    hint = f" Closest blocks: {'; '.join(close)}." if close else ""
    raise TextError(line, f"no block reads '{text}'.{hint}")


def parse_expr(text: str, line: int, want: str) -> Block:
    if (
        want == "reporter"
        and re.fullmatch(r"[A-Za-z_][\w ]*", text)
        and not any(
            _match(t, _tokens(text), line) is not None
            for t in TEMPLATES
            if t.spec.kind == "reporter"
        )
    ):
        return Block("data_variable", {"VARIABLE": Var(text)})
    return parse_line(text, line, want)


def parse(text: str, name: str = "Program") -> Program:
    """Parse the text form into a Program. Raises TextError with the line number."""
    lines = []
    for k, raw in enumerate(text.splitlines(), 1):
        s = raw.split("#", 1)[0].rstrip() if "#" in raw and '"' not in raw else raw.rstrip()
        if not s.strip():
            continue
        indent = len(s) - len(s.lstrip(" "))
        if "\t" in s[: indent + 1]:
            raise TextError(k, "use spaces, not tabs, for indentation")
        lines.append((k, indent, s.strip()))
    prog = Program(name=name)
    pos = 0

    def block_list(level: int) -> list[Block]:
        nonlocal pos
        out: list[Block] = []
        while pos < len(lines):
            k, ind, s = lines[pos]
            if ind < level:
                break
            if ind > level:
                raise TextError(k, "indented more than the block above allows")
            if s == "else":
                break
            pos += 1
            b = parse_line(s, k)
            spec = BLOCK_BY_OP[b.op]
            stacks = [a for a in spec.args if a.kind == "stack"]
            if stacks:
                b.args[stacks[0].name] = block_list(_child_indent(level))
                at_else = pos < len(lines) and lines[pos][2] == "else" and lines[pos][1] == level
                if b.op == "control_if" and at_else:
                    b.op = "control_if_else"
                    spec = BLOCK_BY_OP[b.op]
                    stacks = [a for a in spec.args if a.kind == "stack"]
                if len(stacks) > 1:
                    if pos < len(lines) and lines[pos][2] == "else" and lines[pos][1] == level:
                        pos += 1
                        b.args[stacks[1].name] = block_list(_child_indent(level))
                    else:
                        b.args[stacks[1].name] = []
            out.append(b)
            if spec.kind == "cap" and b.op == "control_forever":
                pass
        return out

    while pos < len(lines):
        k, ind, s = lines[pos]
        if ind != 0:
            raise TextError(k, "a stack must start at the left margin")
        first = parse_line(s, k)
        if first.spec is not None and first.spec.kind == "hat":
            pos += 1
            stack = [first] + block_list(_child_indent(0))
        else:
            stack = block_list(0)
        if not stack:
            raise TextError(k, f"'{s}' isn't allowed here")
        prog.stacks.append(stack)
        for b in _walk(stack):
            for v in b.args.values():
                if isinstance(v, Var) and b.op in (
                    "data_setvariableto",
                    "data_changevariableby",
                    "data_variable",
                ):
                    prog.variables.setdefault(v.name, 0)
    return prog


def _child_indent(level: int) -> int:
    return level + len(INDENT)


def _walk(blocks: list[Block]):
    for b in blocks:
        yield b
        for v in b.args.values():
            if isinstance(v, list):
                yield from _walk(v)
            elif isinstance(v, Block):
                yield from _walk([v])
