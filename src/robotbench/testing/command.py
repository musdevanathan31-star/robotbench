"""``robotbench spike test FILE``: run a test file and write its report."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Annotated

import typer

FILE_ARG = typer.Argument(exists=True, dir_okay=False, help="Test file (.yaml)")
RUNS_OPT = typer.Option(help="Runs with random changes (default: from the file)")
WORKERS_OPT = typer.Option(help="Worker processes (default: one per CPU core)")
OUT_OPT = typer.Option("--out", "-o", help="Report file (default: NAME.report.json)")
FIND_OPT = typer.Option(
    "--find-what-breaks", help="Also run each change alone at A lot, 5 runs each"
)
REPLAY_OPT = typer.Option(help="Run this run number from the report again")


def spike_test(
    file: Annotated[Path, FILE_ARG],
    runs: Annotated[int | None, RUNS_OPT] = None,
    workers: Annotated[int | None, WORKERS_OPT] = None,
    out: Annotated[Path | None, OUT_OPT] = None,
    find: Annotated[bool, FIND_OPT] = False,
    replay: Annotated[int | None, REPLAY_OPT] = None,
) -> None:
    """Run a test: once in perfect conditions, then many times with random changes."""
    from robotbench.testing import run as runner
    from robotbench.testing.testfile import TestFileError, load

    try:
        spec = load(file)
    except (TestFileError, ValueError) as e:
        typer.echo(f"{file}: {e}", err=True)
        raise typer.Exit(2) from None
    stem = file.name.removesuffix(".yaml").removesuffix(".test")
    out = out or file.with_name(stem + ".report.json")

    if replay is not None:
        if not out.is_file():
            typer.echo(f"No report at {out}. Run the test first.", err=True)
            raise typer.Exit(2)
        report = json.loads(out.read_text(encoding="utf-8"))
        recs = ([report["perfect"]] if report.get("perfect") else []) + report["runs"]
        rec = next((r for r in recs if r["index"] == replay), None)
        if rec is None:
            typer.echo(f"No run {replay} in {out}.", err=True)
            raise typer.Exit(2)
        again = runner.replay(spec, rec)
        _line(again)
        same = again.get("end") == rec.get("end")
        typer.echo(
            "Same end position as the report."
            if same
            else f"Different end position from the report: {rec.get('end')}."
        )
        return

    total = (spec.runs if runs is None else runs) + 1
    typer.echo(f"{spec.name}: {spec.settings.summary()}. Running {total} times.")
    report = runner.run_test(spec, runs=runs, workers=workers, on_result=_line)
    s = report["summary"]
    typer.echo("")
    if s["perfect"]:
        typer.echo(f"Perfect conditions  {s['perfect']['text']}")
    typer.echo(f"Random changes      {s['random']['text']}")
    if s["random"]["score"]:
        sc = s["random"]["score"]
        typer.echo(
            f"Score               lowest {sc['lowest']:g}, middle {sc['middle']:g}, "
            f"highest {sc['highest']:g}"
        )
    for c in s["checks"]:
        extra = f", {c['skipped']} skipped" if c["skipped"] else ""
        typer.echo(f"  {c['label']}  {c['passed']} of {c['runs']} passed{extra}")
    if report["waiting_for_physics"]:
        typer.echo(
            "Waiting for physics, so these had no effect: "
            + ", ".join(report["waiting_for_physics"])
            + "."
        )
    for n in report["notes"]:
        typer.echo(n)
    if s.get("advice"):
        typer.echo(s["advice"])
    if find:
        typer.echo("")
        typer.echo("Find what breaks it")
        fw = runner.find_what_breaks(spec, workers=workers)
        report["find_what_breaks"] = fw
        for row in fw["find_what_breaks"]:
            typer.echo(f"  {row['text']}")
        for row in fw["not_run"]:
            typer.echo(f"  {row['text']}")
    runner.save(report, out)
    typer.echo(f"Wrote {out} in {report['elapsed_seconds']:.0f} s.")


def _line(rec: dict) -> None:
    name = (
        "Perfect conditions"
        if rec["label"] == "perfect"
        else (
            f"Run {rec['index']}"
            if rec["label"] == "random"
            else f"{rec['label']} run {rec['index']}"
        )
    )
    if rec.get("error"):
        typer.echo(f"  {name}: error, {rec['error']}")
        return
    end = rec.get("end") or {}
    typer.echo(
        f"  {name}: {'pass' if rec['passed'] else 'fail'}, ended at "
        f"({end.get('x_mm', 0):.0f}, {end.get('y_mm', 0):.0f}) mm, seed {rec['seed']}"
    )
