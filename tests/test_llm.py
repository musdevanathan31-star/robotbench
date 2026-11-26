import json
from pathlib import Path

import numpy as np
import pytest

from .conftest import DATA

ROOT = DATA.parent.parent
EXAMPLES = ROOT / "examples"


def test_packaged_reference_matches_docs():
    packaged = ROOT / "src" / "robotbench" / "data" / "tdl.md"
    assert packaged.read_text(encoding="utf-8") == (ROOT / "docs" / "tdl.md").read_text(
        encoding="utf-8"
    ), "copy docs/tdl.md to src/robotbench/data/tdl.md"


def test_schema_accepts_examples():
    from ruamel.yaml import YAML

    from robotbench.tdl.parse import quote_refs
    from robotbench.tdl.schema import TDL

    for f in [EXAMPLES / "reduction.tdl.yaml", EXAMPLES / "mechanisms" / "four-bar.tdl.yaml"]:
        data = YAML(typ="safe").load(quote_refs(f.read_text(encoding="utf-8")))
        TDL.model_validate(data)


def test_schema_rejects_unknown_field():
    from pydantic import ValidationError

    from robotbench.tdl.schema import TDL

    with pytest.raises(ValidationError):
        TDL.model_validate({"tdl": "0.1", "parts": {}, "bogus": 1})


def test_compress_names():
    from robotbench.llm.catalog_docs import _compress

    names = [f"hole[{i}]" for i in range(1, 16)] + ["center"]
    assert _compress(names) == "center, hole[1..15]"


@pytest.mark.library
@pytest.mark.parametrize("name", ["reduction.tdl.yaml", "mechanisms/four-bar.tdl.yaml"])
def test_import_round_trip(ldraw, name):
    from robotbench.export.ldraw import to_mpd
    from robotbench.ldraw.model import load_text
    from robotbench.tdl.assemble import load, loads
    from robotbench.tdl.importer import import_model

    a = load(EXAMPLES / name)
    b = loads(import_model(load_text(to_mpd(a), "x.mpd", library=ldraw)))
    assert b.ok, [str(d) for d in b.diagnostics]

    def key(asm):
        return sorted(
            (
                i.part.name,
                tuple(np.round(i.matrix[:3, 3], 2)),
                tuple(np.round(i.matrix[:3, :3], 3).ravel()),
            )
            for i in asm.placed()
        )

    assert key(a) == key(b)


@pytest.mark.library
def test_eval_scoring(ldraw, tmp_path):
    from robotbench.llm.evals import score_answer

    text = (EXAMPLES / "reduction.tdl.yaml").read_text(encoding="utf-8")
    task = {
        "id": "motor-15to1",
        "checks": {
            "uses": {"spike-large-motor": 1},
            "ports": {"A": "spike-large-motor"},
            "speeds": [{"motor": "A", "value": 70, "tol": 0.02}],
            "meshes": 2,
        },
    }
    r = score_answer(task, text)
    assert r.passed, (r.checks, r.notes)
    task["checks"]["speeds"][0]["value"] = 100
    assert not score_answer(task, text).passed
    assert not score_answer(task, None).passed


@pytest.mark.library
def test_eval_tasks_file():
    from robotbench.llm.evals import load_tasks

    tasks = load_tasks(ROOT / "evals" / "tasks.yaml")
    assert len(tasks) == 40
    assert len({t["id"] for t in tasks}) == 40


@pytest.mark.library
def test_mcp_validate_tool(ldraw):
    pytest.importorskip("mcp")
    import asyncio

    from robotbench.llm.mcp_server import build_server

    server = build_server()
    text = (EXAMPLES / "reduction.tdl.yaml").read_text(encoding="utf-8")

    async def go():
        names = [t.name for t in await server.list_tools()]
        res = await server.call_tool("validate", {"tdl": text})
        return names, res

    names, res = asyncio.run(go())
    assert {"list_parts", "get_part", "validate", "describe", "render_views"} <= set(names)
    payload = json.loads(res.content[0].text)
    assert payload["ok"] and payload["placed"] == 11


def test_prompt_rules_present():
    from importlib import resources

    text = resources.files("robotbench.data").joinpath("prompt_rules.md").read_text(encoding="utf-8")
    assert "E401" in text and Path is not None
