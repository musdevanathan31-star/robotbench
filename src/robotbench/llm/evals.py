"""Eval harness: score TDL answers against the checks in evals/tasks.yaml.

Answers are files named ``<task id>.tdl.yaml`` in one folder. ``generate`` writes such a
folder by asking a model through the Anthropic API, with the prompt pack as the system
prompt and up to ``rounds`` rounds of validate feedback. ``score`` assembles every answer,
runs the mechanism checks and compares the results with each task's checks.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class TaskResult:
    id: str
    passed: bool
    checks: dict[str, bool] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)


def load_tasks(path: str | Path) -> list[dict]:
    from ruamel.yaml import YAML

    return YAML(typ="safe").load(Path(path).read_text(encoding="utf-8"))


def _metrics(text: str):
    from robotbench.solve.mechanism import body_speeds
    from robotbench.tdl.assemble import loads
    from robotbench.tdl.check import run_checks

    asm = loads(text)
    mech = run_checks(asm) if asm.placed() else None
    return asm, mech, body_speeds


def score_answer(task: dict, text: str | None) -> TaskResult:
    res = TaskResult(task["id"], False)
    if text is None:
        res.notes.append("no answer")
        res.checks["valid"] = False
        return res
    try:
        asm, mech, body_speeds = _metrics(text)
    except Exception as e:  # a crash in the library counts against the answer and is noted
        res.notes.append(f"crash: {e!r}")
        res.checks["valid"] = False
        return res
    errors = [d for d in asm.diagnostics if d.severity == "error"]
    res.checks["valid"] = not errors
    if errors:
        res.notes.append("; ".join(f"{d.code} {d.message}" for d in errors[:3]))
    checks = task.get("checks", {}) or {}
    names = [i.part.name for i in asm.instances.values()]
    if "uses" in checks:
        ok = all(names.count(p) >= n for p, n in checks["uses"].items())
        res.checks["uses"] = ok
        if not ok:
            res.notes.append(f"parts used: {sorted(set(names))}")
    if mech is not None:
        if "dof" in checks:
            res.checks["dof"] = mech.dof == checks["dof"]
            if not res.checks["dof"]:
                res.notes.append(f"dof {mech.dof}, wanted {checks['dof']}")
        if "meshes" in checks:
            res.checks["meshes"] = len(mech.meshes) >= checks["meshes"]
        ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
        if "ports" in checks:
            ok = True
            for port, part in checks["ports"].items():
                iid = ports.get(port)
                inst = asm.instances.get(str(iid)) if iid is not None else None
                ok &= inst is not None and inst.part.name == part
            res.checks["ports"] = ok
        for k, sp in enumerate(checks.get("speeds", [])):
            iid = ports.get(sp["motor"])
            ok = False
            if iid is not None and str(iid) in asm.instances:
                inst = asm.instances[str(iid)]
                speeds = (
                    body_speeds(
                        mech, {str(iid): float(inst.part.params.get("max_speed_dps", 1000))}
                    )
                    or {}
                )
                mags = [float(np.linalg.norm(w)) for w in speeds.values() if w is not None]
                ok = any(abs(m - sp["value"]) <= sp["value"] * sp.get("tol", 0.02) for m in mags)
                if not ok:
                    res.notes.append(f"speeds {sorted(round(m, 1) for m in mags if m > 0.01)}")
            res.checks[f"speed{k}"] = ok
    else:
        for key in ("dof", "meshes", "ports"):
            if key in checks:
                res.checks[key] = False
    if "max_parts" in checks:
        res.checks["max_parts"] = len(asm.instances) <= checks["max_parts"]
    if "max_size" in checks and asm.placed():
        from robotbench.tdl.render import to_model

        bb = to_model(asm).bbox()
        size = sorted(((bb[1] - bb[0]) / 20).tolist(), reverse=True)
        want = sorted(checks["max_size"], reverse=True)
        res.checks["max_size"] = all(s <= w + 0.25 for s, w in zip(size, want, strict=True))
        if not res.checks["max_size"]:
            res.notes.append(f"size {[round(s, 1) for s in size]} studs")
    res.passed = all(res.checks.values())
    return res


def score(tasks_path: str | Path, answers: str | Path) -> dict:
    tasks = load_tasks(tasks_path)
    folder = Path(answers)
    results = []
    for t in tasks:
        f = folder / f"{t['id']}.tdl.yaml"
        text = f.read_text(encoding="utf-8") if f.exists() else None
        results.append(score_answer(t, text))
    passed = sum(r.passed for r in results)
    return {
        "answers": str(folder),
        "tasks": len(results),
        "passed": passed,
        "pass_rate": passed / max(len(results), 1),
        "results": [r.__dict__ for r in results],
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
    }


def _extract_yaml(text: str) -> str:
    if "```" in text:
        parts = text.split("```")
        blocks = [p for i, p in enumerate(parts) if i % 2 == 1]
        if blocks:
            b = max(blocks, key=len)
            return b.split("\n", 1)[1] if b.startswith(("yaml", "yml")) else b
    return text


def generate(
    tasks_path: str | Path,
    out: str | Path,
    model: str,
    rounds: int = 3,
    only: list[str] | None = None,
) -> None:
    """Ask a model through the Anthropic API for each task, with validate feedback."""
    import anthropic

    from robotbench.llm.prompts import system_prompt
    from robotbench.tdl.assemble import loads

    client = anthropic.Anthropic()
    system = system_prompt()
    folder = Path(out)
    folder.mkdir(parents=True, exist_ok=True)
    for t in load_tasks(tasks_path):
        if only and t["id"] not in only:
            continue
        messages = [
            {
                "role": "user",
                "content": t["prompt"] + "\n\nAnswer with one TDL file in a ```yaml block.",
            }
        ]
        text = ""
        for _ in range(rounds):
            reply = client.messages.create(
                model=model, max_tokens=8000, system=system, messages=messages
            )
            body = "".join(b.text for b in reply.content if b.type == "text")
            text = _extract_yaml(body)
            asm = loads(text)
            errs = [d for d in asm.diagnostics if d.severity == "error"]
            if not errs:
                break
            messages += [
                {"role": "assistant", "content": body},
                {
                    "role": "user",
                    "content": "validate reported:\n"
                    + "\n".join(str(d) for d in errs[:10])
                    + "\nFix the file and send it again.",
                },
            ]
        (folder / f"{t['id']}.tdl.yaml").write_text(text, encoding="utf-8")


def write_report(result: dict, path: str | Path) -> None:
    Path(path).write_text(json.dumps(result, indent=1), encoding="utf-8")
