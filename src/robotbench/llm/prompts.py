"""The prompt pack: rules, the TDL reference, a short part list and worked examples."""

from __future__ import annotations

from importlib import resources


def _data(name: str) -> str:
    return resources.files("robotbench.data").joinpath(name).read_text(encoding="utf-8")


def examples() -> list[tuple[str, str]]:
    """(file name, TDL text) of the worked examples, simplest first."""
    folder = resources.files("robotbench.data").joinpath("prompt_examples")
    if not folder.is_dir():
        return []
    items = sorted(p for p in folder.iterdir() if p.name.endswith(".tdl.yaml"))
    return [(p.name, p.read_text(encoding="utf-8")) for p in items]


def system_prompt(parts: bool = True, worked: bool = True) -> str:
    from robotbench.llm.catalog_docs import reference
    from robotbench.parts.catalog import default_catalog

    out = [_data("prompt_rules.md"), "", _data("tdl.md")]
    if parts:
        out += ["", reference(default_catalog(), short=True)]
    if worked:
        ex = examples()
        if ex:
            out += ["", "# Worked examples", ""]
            for name, text in ex:
                out += [f"## {name}", "", "```yaml", text.rstrip(), "```", ""]
    return "\n".join(out)
