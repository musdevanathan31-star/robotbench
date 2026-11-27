"""Command line: robotbench mission run | mission video (docs/build/missions.md)."""

from __future__ import annotations

import tempfile
from pathlib import Path
from typing import Annotated

import typer

mission_app = typer.Typer(
    no_args_is_help=True, help="Run BIOGLOW start positions headlessly and make videos of them."
)


@mission_app.command("run")
def mission_run(
    name: Annotated[
        str, typer.Argument(help='A start position, such as "M01 push bar", or "all".')
    ],
    project: Annotated[
        Path | None, typer.Option(help="A BIOGLOW project. Default: a new one in a temp folder.")
    ] = None,
    out: Annotated[Path, typer.Option("--out", "-o", help="Folder for the runs.")] = Path(
        "mission-runs"
    ),
    seed: Annotated[int, typer.Option(help="The run's seed.")] = 1,
    seconds: Annotated[float, typer.Option(help="The program's time limit.")] = 30.0,
    random_changes: Annotated[bool, typer.Option(help="Turn on Random changes.")] = False,
    workers: Annotated[int, typer.Option(help="Worker processes for all, at most 6.")] = 6,
    score_every: Annotated[
        float, typer.Option(help="Seconds between score samples for the video, 0 for none.")
    ] = 0.25,
    spread: Annotated[
        int,
        typer.Option(
            help="Also run each start position this many times, moved at random as a hand "
            "placement would be. The moves come from the seed, so they repeat."
        ),
    ] = 0,
    spread_mm: Annotated[
        float, typer.Option(help="How far --spread moves the robot in x and in y, in mm.")
    ] = 5.0,
    spread_deg: Annotated[
        float, typer.Option(help="How far --spread turns the robot, in degrees.")
    ] = 2.0,
) -> None:
    """Run start positions the way the Program tab runs them, and save each run."""
    import time

    from robotbench.studio import missionrun as mr

    out.mkdir(parents=True, exist_ok=True)
    tmp = None
    if project is None:
        tmp = Path(tempfile.mkdtemp(prefix="bioglow-missions-"))
        root = mr.new_bioglow_project(tmp)
        typer.echo(f"New BIOGLOW project: {root}")
    else:
        root = project
    every = score_every or None
    t0 = time.perf_counter()
    if name.strip().lower() == "all":
        names = [p["name"] for p in mr.positions(root)]
        typer.echo(f"Running {len(names)} start positions, {min(workers, 6)} at a time.")

        def done(r):
            m = r.get("mission") or {}
            line = f"  {m.get('position')}: {m.get('points')} of {m.get('full_points')}"
            if m.get("spread"):
                line += f", hand placement {mr.spread_cell(m)}"
            typer.echo(line + f" in {m.get('wall_s')} s")

        results = mr.run_many(
            root,
            names,
            out,
            seed,
            seconds,
            random_changes,
            workers,
            every,
            on_result=done,
            spread=spread,
            spread_mm=spread_mm,
            spread_deg=spread_deg,
        )
        path = mr.write_summary(results, out, seed)
        typer.echo("")
        typer.echo(mr.summary_table(results))
        typer.echo(f"Summary: {path}")
    else:
        pos = mr.find_position(root, name)
        r = mr.run_one(
            root,
            pos["name"],
            out,
            seed,
            seconds,
            random_changes,
            every,
            spread,
            spread_mm,
            spread_deg,
        )
        typer.echo(mr.summary_table([r]))
        typer.echo(f"Saved in {out / mr.slug(pos['name'])}")
        if spread:
            typer.echo(f"Hand placement runs in {out / (mr.slug(pos['name']) + '-spread')}")
    typer.echo(f"Took {time.perf_counter() - t0:.0f} s.")


@mission_app.command("video")
def mission_video(
    run: Annotated[
        Path,
        typer.Argument(
            help="A run folder with trace.json and result.json, or a folder of runs from "
            "mission run all."
        ),
    ],
    out: Annotated[
        Path | None,
        typer.Option("--out", "-o", help="The MP4 file, or a folder for a folder of runs."),
    ] = None,
    seconds: Annotated[
        float | None, typer.Option(help="Render only the first seconds of the run.")
    ] = None,
    fps: Annotated[int, typer.Option(help="Frames per second.")] = 30,
    hold: Annotated[float, typer.Option(help="Seconds to hold the final score.")] = 2.0,
    scoring: Annotated[
        bool, typer.Option(help="For a folder of runs, only the runs that score their mission.")
    ] = False,
) -> None:
    """Render a saved run, or every run in a folder, as a 1280 x 720 MP4."""
    import json
    import time

    from robotbench.studio import missionvideo as mv

    if (run / "trace.json").exists() or (run / "trace.json.gz").exists():
        t0 = time.perf_counter()
        path = mv.make_video(run, out, seconds=seconds, fps=fps, hold=hold)
        typer.echo(f"{path} in {time.perf_counter() - t0:.0f} s")
        return
    folders = sorted(p.parent for p in run.glob("*/trace.json"))
    if not folders:
        raise typer.BadParameter(f"There's no run in {run}.")
    for f in folders:
        if scoring:
            res = json.loads((f / "result.json").read_text(encoding="utf-8"))
            if not (res.get("mission") or {}).get("points"):
                continue
        t0 = time.perf_counter()
        target = (out / f"{f.name}.mp4") if out is not None else None
        path = mv.make_video(f, target, seconds=seconds, fps=fps, hold=hold)
        typer.echo(f"{path} in {time.perf_counter() - t0:.0f} s")
