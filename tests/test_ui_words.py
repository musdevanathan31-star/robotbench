"""Every word a student sees is one an FLL student already uses at the practice table.

The test reads the page's own strings (index.html text and title, aria-label, placeholder and
alt attributes, the string literals in data/web/*.js that read as words, the Blockly blocks and
toolbox, and the Build part list names) and fails on an engineering, physics, graphics or
software word. Comments and code identifiers such as "set-physics" are allowed.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

WEB = Path(__file__).resolve().parents[1] / "src" / "robotbench" / "data" / "web"
DATA = WEB.parent

BANNED = re.compile(
    r"\b(overlaps?|overlapping|collisions?|body|bodies|geometry|orthographic|simulat\w*|physics"
    r"|poses?|tdl|seeds?|variants?|equipment|referee setup|connectors?|instances?|mesh(es)?|waypoints?|codegen)\b",
    re.IGNORECASE,
)


def _strip_js_comments(src: str) -> str:
    """The source with // and /* */ comments blanked, string literals kept as they are."""
    out, i, n = [], 0, len(src)
    while i < n:
        c = src[i]
        if c in "'\"`":
            j = i + 1
            while j < n and src[j] != c:
                j += 2 if src[j] == "\\" else 1
            out.append(src[i : j + 1])
            i = j + 1
        elif src.startswith("//", i) and (i == 0 or src[i - 1] not in ":\\"):
            j = src.find("\n", i)
            i = n if j < 0 else j
        elif src.startswith("/*", i):
            j = src.find("*/", i)
            i = n if j < 0 else j + 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


_STRING = re.compile(r"'((?:\\.|[^'\\\n])*)'|\"((?:\\.|[^\"\\\n])*)\"|`((?:\\.|[^`\\])*)`", re.S)


def js_strings(src: str) -> list[str]:
    """String literals that read as words: two words with a space, or a capitalized word.
    Template literal ${...} parts are blanked."""
    out = []
    for m in _STRING.finditer(_strip_js_comments(src)):
        s = next(g for g in m.groups() if g is not None)
        s = re.sub(r"\$\{[^}]*\}", " ", s)
        if re.search(r"[A-Za-z]{2,} [A-Za-z]", s) or re.match(r"[A-Z][a-z]+\b", s):
            out.append(s)
    return out


def html_strings(src: str) -> list[str]:
    """Text between tags and the attributes a screen reader or hover shows."""
    src = re.sub(r"<script.*?</script>|<style.*?</style>|<!--.*?-->", "", src, flags=re.S)
    out = []
    for m in re.finditer(r"\b(?:title|aria-label|placeholder|alt|label)=\"([^\"]*)\"|>([^<>]+)<", src):
        s = (m.group(1) or m.group(2) or "").strip()
        if s:
            out.append(s)
    return out


def banned_in(strings: list[str]) -> list[str]:
    return [f"{BANNED.search(s).group(0)!r} in {s[:120]!r}" for s in strings if BANNED.search(s)]


def test_finder_catches_banned_words_and_skips_code():
    js = """
      // the physics session sends a body list
      /* overlap checks */
      const id = "set-physics";
      el.title = "Show free connectors";
      msg(`Waiting for the simulation, ${n} s`);
      msg("Ready");
    """
    found = banned_in(js_strings(js))
    assert len(found) == 2
    assert "connectors" in found[0] and "simulation" in found[1]
    html = '<!-- physics --><button title="Orthographic view">Top</button><p>Mesh loading</p>'
    assert len(banned_in(html_strings(html))) == 2


def test_index_html_words():
    assert banned_in(html_strings((WEB / "index.html").read_text(encoding="utf-8"))) == []


@pytest.mark.parametrize("name", sorted(p.name for p in WEB.glob("*.js")))
def test_js_words(name):
    assert banned_in(js_strings((WEB / name).read_text(encoding="utf-8"))) == []


def test_block_and_toolbox_words():
    from robotbench.spike.editor import blockly_definitions
    from robotbench.studio.programs import toolbox

    found = []

    def walk(o):
        if isinstance(o, dict):
            for k, v in o.items():
                if k not in ("type", "kind", "name", "check", "variable") or isinstance(v, (dict, list)):
                    walk(v)
                elif k == "name" and " " in str(v):
                    walk(str(v))
        elif isinstance(o, list):
            for v in o:
                walk(v)
        elif isinstance(o, str) and BANNED.search(o):
            found.append(o)

    walk(blockly_definitions())
    walk(toolbox())
    assert found == []


def test_part_list_words():
    from robotbench.studio.buildinfo import CATEGORIES, short_label

    from robotbench.parts.catalog import _yaml

    catalog = _yaml("catalog.yaml")
    labels = [short_label(name, e.get("title", "")) for name, e in catalog.items() if isinstance(e, dict)]
    assert banned_in(labels + [name for name, _ in CATEGORIES]) == []
