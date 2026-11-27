"""``robotbench spike test FILE``: run a test file and write its report.

Exit codes: 0 when the test ran, 2 when the test file or report can't be read, and 3 when
the perfect run fails, so the random runs didn't run.
"""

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
PERFECT_FAILED = 3  # exit code when the perfect run fails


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
    sides = 1 + len(spec.compare)
    typer.echo(
        f"{spec.name}: {spec.settings.summary()}. Running {total} times"
        + (f" for each of {sides} programs." if sides > 1 else ".")
    )
    report = runner.run_test(spec, runs=runs, workers=workers, on_result=_line)
    s = report["summary"]
    typer.echo("")
    if report.get("gate"):
        typer.echo(report["gate"])
        runner.save(report, out)
        typer.echo(f"Wrote {out} in {report['elapsed_seconds']:.0f} s.")
        raise typer.Exit(PERFECT_FAILED)
    if report.get("side_by_side"):
        typer.echo(report["side_by_side"])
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
        if fw.get("gate"):
            typer.echo(f"  {fw['gate']}")
        for row in fw["find_what_breaks"]:
            far = f". {row['far_text']}" if row.get("far_text") else ""
            typer.echo(f"  {row['text']}{far}.")
            if row.get("tip"):
                typer.echo(f"    {row['tip']}")
            if row.get("watch") is not None:
                typer.echo(f"    Run {row['watch']} ended farthest off, seed {_seed(row)}.")
        for row in fw["not_run"]:
            typer.echo(f"  {row['text']}")
    runner.save(report, out)
    typer.echo(f"Wrote {out} in {report['elapsed_seconds']:.0f} s.")


def _seed(row: dict):
    return next((r["seed"] for r in row["records"] if r["index"] == row["watch"]), None)


def _line(rec: dict) -> None:
    side, _, label = rec["label"].rpartition(":")
    name = (
        "Perfect conditions"
        if label == "perfect"
        else (f"Run {rec['index']}" if label == "random" else f"{label} run {rec['index']}")
    )
    if side:
        name = f"Program {int(side) + 1}, {name[0].lower()}{name[1:]}"
    if rec.get("error"):
        typer.echo(f"  {name}: error, {rec['error']}")
        return
    end = rec.get("end") or {}
    typer.echo(
        f"  {name}: {'pass' if rec['passed'] else 'fail'}, ended at "
        f"({end.get('x_mm', 0):.0f}, {end.get('y_mm', 0):.0f}) mm, seed {rec['seed']}"
    )
