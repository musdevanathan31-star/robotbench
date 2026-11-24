"""Command line: technik ldraw fetch | ldraw info | render."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Annotated

import typer

app = typer.Typer(no_args_is_help=True, add_completion=False)
ldraw_app = typer.Typer(no_args_is_help=True, help="Download and inspect the LDraw library.")
app.add_typer(ldraw_app, name="ldraw")


@ldraw_app.command("fetch")
def ldraw_fetch(
    unofficial: Annotated[bool, typer.Option(help="Also fetch ldrawunf.zip (91 MB).")] = False,
    force: Annotated[bool, typer.Option(help="Download again even if the file exists.")] = False,
) -> None:
    """Download complete.zip (about 147 MB) into the cache and index it."""
    from rich.progress import BarColumn, DownloadColumn, Progress, TransferSpeedColumn

    from technik.ldraw import library as lib

    jobs = [(lib.OFFICIAL_URL, lib.OFFICIAL_ZIP)]
    if unofficial:
        jobs.append((lib.UNOFFICIAL_URL, lib.UNOFFICIAL_ZIP))
    for url, fname in jobs:
        dest = lib.ldraw_dir() / fname
        if dest.exists() and not force:
            typer.echo(f"{dest} already exists. Use --force to download it again.")
            continue
        cols = ("{task.description}", BarColumn(), DownloadColumn(), TransferSpeedColumn())
        with Progress(*cols) as bar:
            task = bar.add_task(fname, total=None)
            lib.download(
                url,
                dest,
                lambda done, total, task=task: bar.update(
                    task, completed=done, total=total or None
                ),
            )
    t = time.perf_counter()
    library = lib.Library(lib.default_roots(unofficial=True))
    typer.echo(
        f"Indexed {library.count(lib.Kind.PART)} parts, {library.count(lib.Kind.SUBPART)} "
        f"subparts and {library.count(lib.Kind.PRIMITIVE)} primitives in "
        f"{time.perf_counter() - t:.1f} s."
    )


@ldraw_app.command("info")
def ldraw_info() -> None:
    """Show which library files are in use and how many parts they hold."""
    from technik.ldraw import library as lib

    library = lib.default_library()
    for s in library.sources:
        typer.echo(f"source: {s.path}")
    typer.echo(f"parts: {library.count(lib.Kind.PART)}")
    typer.echo(f"LDConfig.ldr: {'found' if library.ldconfig else 'missing'}")


@app.command()
def render(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help=".ldr or .mpd file")],
    out: Annotated[Path, typer.Option("--out", "-o", help="PNG file to write")] = Path("out.png"),
    view: Annotated[str, typer.Option(help="iso, front, back, left, right, top or bottom")] = "iso",
    size: Annotated[str, typer.Option(help="Image size as WIDTHxHEIGHT")] = "1280x960",
    edges: Annotated[bool, typer.Option(help="Draw instruction-style outlines")] = True,
    perspective: Annotated[bool, typer.Option(help="Perspective instead of orthographic")] = False,
    cables: Annotated[bool, typer.Option(help="Show the coiled cables on electronics")] = False,
    timing: Annotated[bool, typer.Option(help="Print time spent in each stage")] = False,
) -> None:
    """Render an LDraw model to a PNG file."""
    from technik.render.offscreen import render_file

    w, _, h = size.lower().partition("x")
    stats = render_file(
        model,
        out,
        view=view,
        size=(int(w), int(h)),
        edges=edges,
        perspective=perspective,
        cables=cables,
    )
    typer.echo(f"Wrote {out} ({stats['instances']} parts, {stats['triangles']:,} triangles).")
    if timing:
        for k, v in stats["timing"].items():
            typer.echo(f"  {k:<10} {v:6.2f} s")


if __name__ == "__main__":
    app()
