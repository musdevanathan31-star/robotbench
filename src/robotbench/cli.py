"""Command line: robotbench ldraw fetch | ldraw info | render."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Annotated

import typer

app = typer.Typer(no_args_is_help=True, add_completion=False)
ldraw_app = typer.Typer(no_args_is_help=True, help="Download and inspect the LDraw library.")
app.add_typer(ldraw_app, name="ldraw")
catalog_app = typer.Typer(no_args_is_help=True, help="List catalog parts and their connectors.")
app.add_typer(catalog_app, name="catalog")
eval_app = typer.Typer(no_args_is_help=True, help="Run and score the LLM eval set.")
app.add_typer(eval_app, name="eval")
spike_app = typer.Typer(no_args_is_help=True, help="Run SPIKE programs on a virtual hub.")
app.add_typer(spike_app, name="spike")
from robotbench.environment.cli import environment_app  # noqa: E402

app.add_typer(environment_app, name="environment")
from robotbench.studio.missioncli import mission_app  # noqa: E402

app.add_typer(mission_app, name="mission")


@ldraw_app.command("fetch")
def ldraw_fetch(
    unofficial: Annotated[bool, typer.Option(help="Also fetch ldrawunf.zip (91 MB).")] = False,
    shadow: Annotated[
        bool, typer.Option(help="Also fetch the LDCad shadow library (connection data).")
    ] = True,
    force: Annotated[bool, typer.Option(help="Download again even if the file exists.")] = False,
) -> None:
    """Download complete.zip (about 147 MB) and the LDCad shadow library, and index them."""
    from rich.progress import BarColumn, DownloadColumn, Progress, TransferSpeedColumn

    from robotbench.ldraw import library as lib

    jobs = [(lib.OFFICIAL_URL, lib.OFFICIAL_ZIP)]
    if unofficial:
        jobs.append((lib.UNOFFICIAL_URL, lib.UNOFFICIAL_ZIP))
    if shadow:
        jobs.append((lib.SHADOW_URL, lib.SHADOW_ZIP))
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
    from robotbench.ldraw import library as lib

    library = lib.default_library()
    for s in library.sources:
        typer.echo(f"source: {s.path}")
    typer.echo(f"parts: {library.count(lib.Kind.PART)}")
    typer.echo(f"LDConfig.ldr: {'found' if library.ldconfig else 'missing'}")


@app.command()
def render(
    model: Annotated[
        Path, typer.Argument(exists=True, dir_okay=False, help=".ldr, .mpd or .tdl.yaml file")
    ],
    out: Annotated[Path, typer.Option("--out", "-o", help="PNG file to write")] = Path("out.png"),
    view: Annotated[
        str,
        typer.Option(
            help="iso, iso-back, front, back, left, right, top, bottom, AZ,EL in degrees "
            "(azimuth from the front toward the right, elevation above the horizon), or sheet "
            "for four views in one image"
        ),
    ] = "iso",
    size: Annotated[str, typer.Option(help="Image size as WIDTHxHEIGHT")] = "1280x960",
    step: Annotated[
        int | None,
        typer.Option(
            help="TDL only: show the model after this build step, with the parts added in "
            "that step in color and earlier parts faded"
        ),
    ] = None,
    edges: Annotated[bool, typer.Option(help="Draw instruction-style outlines")] = True,
    perspective: Annotated[bool, typer.Option(help="Perspective instead of orthographic")] = False,
    cables: Annotated[bool, typer.Option(help="Show the coiled cables on electronics")] = False,
    timing: Annotated[bool, typer.Option(help="Print time spent in each stage")] = False,
    highlight: Annotated[
        str, typer.Option(help="TDL part ids to show in color, comma-separated; others gray")
    ] = "",
    engine: Annotated[
        str, typer.Option(help="builtin (pygfx), blender (Cycles) or leocad (LeoCAD)")
    ] = "builtin",
    samples: Annotated[int, typer.Option(help="Cycles samples for --engine blender")] = 128,
) -> None:
    """Render an LDraw or TDL model to a PNG file."""
    from robotbench.render.offscreen import render_file

    w, _, h = size.lower().partition("x")
    if engine == "leocad":
        from robotbench.render.leocad import render_leocad

        render_leocad(model, out, view=view, size=(int(w), int(h)), perspective=perspective)
        typer.echo(f"Wrote {out} with LeoCAD.")
        return
    if engine == "blender":
        from robotbench.render.blender import render_blender
        from robotbench.tdl.render import is_tdl, to_model

        if is_tdl(model):
            from robotbench.tdl.assemble import load

            m = to_model(load(model), cables=cables)
        else:
            from robotbench.ldraw import model as ldmodel

            m = ldmodel.load(model, cables=cables)
        info = render_blender(m, out, view=view, size=(int(w), int(h)), samples=samples)
        typer.echo(f"Wrote {out} with Blender Cycles on {info['device']}.")
        return
    if step is not None:
        from robotbench.render.instructions import part_steps, step_model
        from robotbench.render.offscreen import render_model, save_png
        from robotbench.tdl.assemble import load

        asm = load(model)
        m = step_model(asm, step, part_steps(asm))
        img = render_model(m, view=view, size=(int(w), int(h)), perspective=perspective)
        save_png(img, out)
        typer.echo(f"Wrote {out}.")
        return
    if highlight:
        from robotbench.render.instructions import selection_model
        from robotbench.render.offscreen import render_model, render_views, save_png
        from robotbench.tdl.assemble import load

        asm = load(model)
        m = selection_model(asm, {x.strip() for x in highlight.split(",")})
        size_t = (int(w), int(h))
        if view == "sheet":
            img = render_views(m, size=size_t, title=f"{asm.name}: {highlight}")
        else:
            img = render_model(m, view=view, size=size_t, perspective=perspective)
        save_png(img, out)
        typer.echo(f"Wrote {out}.")
        return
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


@app.command()
def validate(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="TDL file")],
    as_json: Annotated[bool, typer.Option("--json", help="Print diagnostics as JSON")] = False,
    collisions: Annotated[bool, typer.Option(help="Check for overlapping parts")] = True,
) -> None:
    """Check a TDL file and print diagnostics. Exits with 1 when there are errors."""
    import json

    from robotbench.tdl.cache import load_analyzed

    asm, _ = load_analyzed(model, collisions=collisions)
    diags = asm.diagnostics
    if as_json:
        typer.echo(json.dumps([d.to_dict() for d in diags], indent=1))
    else:
        for d in diags:
            typer.echo(str(d))
        n_err = sum(d.severity == "error" for d in diags)
        placed = len(asm.placed())
        typer.echo(
            f"{model}: {len(asm.instances)} parts, {placed} placed, {n_err} errors, "
            f"{len(diags) - n_err} warnings."
        )
    if not asm.ok:
        raise typer.Exit(1)


@app.command()
def instructions(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="TDL file")],
    out: Annotated[Path, typer.Option("--out", "-o", help="PDF file to write")] = Path(
        "instructions.pdf"
    ),
    view: Annotated[str, typer.Option(help="Camera view for the step pages")] = "iso",
) -> None:
    """Write build-step pages and a parts list as a PDF."""
    from robotbench.render.instructions import build_pdf, part_steps
    from robotbench.tdl.assemble import load

    asm = load(model)
    build_pdf(asm, out, view=view)
    n = len(set(part_steps(asm).values()))
    typer.echo(f"Wrote {out} ({n} steps and a parts page).")


@app.command()
def animate(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="TDL file")],
    out: Annotated[Path, typer.Option("--out", "-o", help=".glb file to write")] = Path(
        "animation.glb"
    ),
    speed: Annotated[
        list[str] | None,
        typer.Option(
            help="Input speed as NAME=DEG_PER_S (motor id, port letter, or the part "
            "of a drive joint). Motors default to full speed."
        ),
    ] = None,
    seconds: Annotated[float, typer.Option(help="Length of the animation")] = 2.0,
    fps: Annotated[int, typer.Option(help="Frames per second")] = 30,
    html: Annotated[bool, typer.Option(help="Also write a viewer page next to the .glb")] = True,
) -> None:
    """Simulate the mechanism and write an animated glTF file and a viewer page."""
    from robotbench.export.gltf import export_glb, write_viewer
    from robotbench.solve.kinematics import simulate
    from robotbench.tdl.assemble import load
    from robotbench.tdl.check import run_checks

    asm = load(model)
    mech = run_checks(asm, collisions=False)
    ports = ((asm.document.electronics or {}).get("ports") or {}) if asm.document else {}
    inputs: dict[str, float] = {}
    for inst in asm.placed():
        if inst.part.kind == "motor":
            inputs[inst.id] = float(inst.part.params.get("max_speed_dps", 1000))
    for item in speed or []:
        name, _, val = item.partition("=")
        name = str(ports.get(name, name))
        inputs[name] = float(val)
    if not inputs:
        drives = [c for c in asm.connections if c.drive]
        if drives:
            inputs[drives[0].female] = 90.0
    frames = simulate(mech, inputs, seconds=seconds, fps=fps)
    export_glb(asm, out, frames)
    typer.echo(
        f"Wrote {out} ({len(frames.times)} frames, inputs {inputs}, "
        f"largest joint gap {frames.max_drift:.3f} LDU)."
    )
    if html:
        page = write_viewer(out, out.with_suffix(".html"), asm.name or model.stem)
        typer.echo(f"Wrote {page}.")


@app.command()
def describe(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="TDL file")],
) -> None:
    """Print a plain-text account of a TDL model: parts, bodies, motion, gears and speeds."""
    from robotbench.tdl.cache import load_analyzed
    from robotbench.tdl.check import describe as describe_text

    asm, mech = load_analyzed(model)
    typer.echo(describe_text(asm, mech))


@app.command()
def export(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="TDL file")],
    out: Annotated[
        Path,
        typer.Option(
            "--out", "-o", help=".mpd or .ldr (LDraw), .glb (glTF), or .html (3D viewer page)"
        ),
    ],
) -> None:
    """Export a TDL model to LDraw, glTF, or a 3D viewer page that opens from disk."""
    from robotbench.export.ldraw import write_mpd
    from robotbench.tdl.assemble import load

    asm = load(model)
    for d in asm.diagnostics:
        if d.severity == "error":
            typer.echo(str(d))
    suffix = out.suffix.lower()
    if suffix in (".mpd", ".ldr"):
        write_mpd(asm, out)
    elif suffix in (".glb", ".html"):
        from robotbench.export.gltf import export_glb, write_viewer

        glb = out.with_suffix(".glb")
        export_glb(asm, glb, name=asm.name or model.stem)
        if suffix == ".html":
            write_viewer(glb, out, title=asm.name or model.stem)
    else:
        typer.echo(f"Unsupported export format {suffix}.")
        raise typer.Exit(2)
    typer.echo(f"Wrote {out} ({len(asm.placed())} parts).")


@catalog_app.command("list")
def catalog_list(kind: Annotated[str, typer.Option(help="Only parts of this kind")] = "") -> None:
    """List catalog parts with their LDraw numbers."""
    from robotbench.parts.catalog import Catalog

    cat = Catalog()
    for name, e in cat.entries.items():
        if kind and e.get("kind") != kind:
            continue
        typer.echo(f"{name:<32} {e['ldraw']:<12} {e.get('kind', ''):<10} {e.get('title', '')}")


@catalog_app.command("show")
def catalog_show(name: str) -> None:
    """Print a part's connectors with positions in LDU."""
    from robotbench.parts.catalog import Catalog

    cat = Catalog()
    try:
        p = cat.get(name)
    except KeyError:
        typer.echo(f"Unknown part {name!r}. Close names: {', '.join(cat.suggest(name)) or 'none'}")
        raise typer.Exit(1) from None
    typer.echo(f"{p.name}: {p.title} (ldraw {p.ldraw[:-4]}, kind {p.kind})")
    for c in p.connectors:
        alias = f" ({', '.join(c.aliases)})" if c.aliases else ""
        pos = " ".join(f"{v:7.1f}" for v in c.center)
        ax = " ".join(f"{v:5.2f}" for v in c.axis)
        typer.echo(f"  {c.name + alias:<28} {c.kind:<10} at {pos}  axis {ax}  {c.studs:g} studs")


@catalog_app.command("sheets")
def catalog_sheets(
    names: Annotated[list[str] | None, typer.Argument(help="Parts to draw; all if empty")] = None,
    out: Annotated[Path, typer.Option("--out", "-o")] = Path("out/sheets"),
) -> None:
    """Render connector check sheets as PNG files."""
    from robotbench.parts.catalog import Catalog
    from robotbench.render.sheets import write_sheets

    paths = write_sheets(Catalog(), out, names or None)
    typer.echo(f"Wrote {len(paths)} sheets to {out}")


@catalog_app.command("docs")
def catalog_docs(
    out: Annotated[Path | None, typer.Option("--out", "-o", help="Markdown file")] = None,
    short: Annotated[bool, typer.Option(help="Names and connector lists only")] = False,
    sheets: Annotated[str, typer.Option(help="Folder of check sheets to link")] = "",
) -> None:
    """Write the part reference for LLMs as Markdown."""
    from robotbench.llm.catalog_docs import reference
    from robotbench.parts.catalog import Catalog

    text = reference(Catalog(), short=short, sheets=sheets or None)
    if out is None:
        typer.echo(text)
    else:
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="utf-8")
        typer.echo(f"Wrote {out}.")


@app.command()
def schema(
    out: Annotated[Path | None, typer.Option("--out", "-o", help="JSON file")] = None,
) -> None:
    """Print the JSON Schema of TDL files."""
    import json

    from robotbench.tdl.schema import json_schema

    text = json.dumps(json_schema(), indent=1)
    if out is None:
        typer.echo(text)
    else:
        out.write_text(text, encoding="utf-8")
        typer.echo(f"Wrote {out}.")


@app.command()
def prompt(
    out: Annotated[Path | None, typer.Option("--out", "-o", help="Markdown file")] = None,
) -> None:
    """Print the prompt pack: rules, TDL reference, part list and worked examples."""
    from robotbench.llm.prompts import system_prompt

    text = system_prompt()
    if out is None:
        typer.echo(text)
    else:
        out.write_text(text, encoding="utf-8")
        typer.echo(f"Wrote {out} ({len(text):,} characters).")


@app.command("import")
def import_ldraw(
    model: Annotated[Path, typer.Argument(exists=True, dir_okay=False, help=".ldr or .mpd")],
    out: Annotated[Path, typer.Option("--out", "-o", help="TDL file to write")],
) -> None:
    """Convert an LDraw model to TDL by matching connectors that coincide."""
    from robotbench.ldraw import model as ldmodel
    from robotbench.tdl.assemble import loads
    from robotbench.tdl.importer import import_model

    text = import_model(ldmodel.load(model), name=model.stem)
    out.write_text(text, encoding="utf-8")
    asm = loads(text)
    errs = sum(d.severity == "error" for d in asm.diagnostics)
    typer.echo(
        f"Wrote {out} ({len(asm.instances)} parts, {len(asm.connections)} connections, "
        f"{errs} errors)."
    )


@app.command()
def generate(
    kind: Annotated[str, typer.Argument(help="beam, axle, pin or gear")],
    size: Annotated[float, typer.Argument(help="Length in studs, or teeth for a gear")],
    thin: Annotated[bool, typer.Option(help="Thin beam")] = False,
    out: Annotated[
        Path | None, typer.Option(help="Folder (default: the generated parts cache)")
    ] = None,
) -> None:
    """Generate a part with its connectors and add it to the catalog."""
    from robotbench.generate import parts as g
    from robotbench.paths import generated_dir

    if kind == "beam":
        p = g.beam(int(size), "thin" if thin else "thick")
    elif kind == "axle":
        p = g.axle(size)
    elif kind == "pin":
        p = g.pin(length=int(size))
    elif kind == "gear":
        p = g.gear(int(size))
    else:
        typer.echo(f"Unknown kind {kind!r}; use beam, axle, pin or gear.")
        raise typer.Exit(2)
    path = p.write(out or generated_dir())
    typer.echo(f"Wrote {path} and its connectors. Use it in TDL as part: {p.name}")


@app.command()
def mcp() -> None:
    """Run the MCP server on stdio."""
    from robotbench.llm.mcp_server import main

    main()


@eval_app.command("score")
def eval_score(
    answers: Annotated[Path, typer.Argument(help="Folder of <task id>.tdl.yaml answers")],
    tasks: Annotated[Path, typer.Option(help="Task file")] = Path("evals/tasks.yaml"),
    report: Annotated[Path | None, typer.Option(help="Write the full result as JSON")] = None,
) -> None:
    """Score a folder of answers against the eval checks."""
    from robotbench.llm.evals import score, write_report

    res = score(tasks, answers)
    for r in res["results"]:
        mark = "pass" if r["passed"] else "FAIL"
        failed = [k for k, v in r["checks"].items() if not v]
        note = f" ({', '.join(failed)}; {' | '.join(r['notes'])})" if failed else ""
        typer.echo(f"{mark}  {r['id']}{note}")
    typer.echo(f"{res['passed']}/{res['tasks']} passed ({res['pass_rate']:.0%}).")
    if report:
        write_report(res, report)


@eval_app.command("run")
def eval_run(
    model: Annotated[str, typer.Option(help="Anthropic model id")] = "claude-sonnet-5-5",
    out: Annotated[Path, typer.Option(help="Folder for answers")] = Path("evals/answers/run"),
    tasks: Annotated[Path, typer.Option(help="Task file")] = Path("evals/tasks.yaml"),
    rounds: Annotated[int, typer.Option(help="Validate-and-fix rounds per task")] = 3,
) -> None:
    """Generate answers with a model through the Anthropic API, then score them."""
    from robotbench.llm.evals import generate

    generate(tasks, out, model, rounds)
    eval_score(out, tasks, out / "report.json")


@app.command()
def studio(
    project: Annotated[Path | None, typer.Argument(help="Project folder to open")] = None,
    port: Annotated[int, typer.Option(help="Port to listen on")] = 8780,
    no_browser: Annotated[bool, typer.Option("--no-browser", help="Don't open a browser")] = False,
    host: Annotated[
        str,
        typer.Option(
            help="Address to listen on. 0.0.0.0 serves other computers on the network, "
            "with an access key in the printed link"
        ),
    ] = "127.0.0.1",
) -> None:
    """Start the studio app in the browser."""
    from robotbench.studio.server import run

    run(project, port, not no_browser, host)


@spike_app.command("serve")
def spike_serve(
    model: Annotated[Path | None, typer.Option(help="TDL model the hub drives")] = None,
    program: Annotated[Path | None, typer.Option(help="Program to start with")] = None,
    port: Annotated[int, typer.Option(help="Port on localhost")] = 8770,
) -> None:
    """Start the block editor at http://127.0.0.1:PORT."""
    from robotbench.spike.editor import serve

    text = ""
    if program is not None:
        from robotbench.spike.blocks.run import load_program
        from robotbench.spike.blocks.text import render

        prog = load_program(program)
        text = render(prog) if not isinstance(prog, str) else ""
    typer.echo(f"Block editor at http://127.0.0.1:{port}  (Ctrl+C to stop)")
    serve(model, text, port)


@spike_app.command("run")
def spike_run(
    program: Annotated[
        Path,
        typer.Argument(
            exists=True, dir_okay=False, help="SPIKE 3 Python program, .llsp3 or blocks"
        ),
    ],
    model: Annotated[Path | None, typer.Option(help="TDL model the hub drives")] = None,
    seconds: Annotated[float, typer.Option(help="Simulated time limit")] = 60.0,
    out: Annotated[Path | None, typer.Option("--out", "-o", help="Animated .glb")] = None,
    physics: Annotated[bool, typer.Option(help="Simulate dynamics with MuJoCo")] = False,
    mat: Annotated[Path | None, typer.Option(help="Floor mat image for --physics")] = None,
    mat_size: Annotated[str, typer.Option(help="Mat size in mm, WIDTHxHEIGHT")] = "1200x900",
    fixed: Annotated[bool, typer.Option(help="With --physics, hold the anchor part still")] = False,
    ideal: Annotated[
        bool, typer.Option(help="With --physics, no gear backlash and grippy tires")
    ] = False,
) -> None:
    """Run a program against a virtual hub and print each motor's final position."""
    from robotbench.spike.runner import make_hub, run_program

    mw, _, mh = mat_size.lower().partition("x")
    realism = None
    if ideal:
        from robotbench.physics.world import IDEAL

        realism = IDEAL
    hub = make_hub(
        model,
        physics=physics,
        mat=mat,
        mat_size_mm=(float(mw), float(mh)),
        free=not fixed,
        realism=realism,
    )
    suffix = program.suffix.lower()
    if suffix in (".llsp3", ".llsp", ".blocks", ".txt"):
        from robotbench.spike.blocks.run import run_blocks_file

        run_blocks_file(program, hub, seconds)
    else:
        run_program(program.read_text(encoding="utf-8"), hub, str(program), seconds)
    typer.echo(f"Simulated {hub.time:.2f} s.")
    for p, m in hub.motors.items():
        typer.echo(f"  motor {p} ({m.part_id}): {m.position:.1f} degrees")
    for t, e in hub.trace.events:
        typer.echo(f"  {t:6.2f} s  {e}")
    if out is not None and hub.world is not None and hub.trace.poses:
        import numpy as np

        from robotbench.export.gltf import export_glb, write_viewer
        from robotbench.solve.kinematics import Frames

        poses = np.array([np.repeat(np.eye(4)[None], hub.world.n, 0)] + hub.trace.poses)
        times = np.array([0.0] + hub.trace.pose_times)
        export_glb(hub.asm, out, Frames(times, poses, hub.world.mech))
        write_viewer(out, out.with_suffix(".html"), hub.asm.name or program.stem)
        typer.echo(f"Wrote {out} and {out.with_suffix('.html')}.")


from robotbench.testing.command import spike_test  # noqa: E402

spike_app.command("test")(spike_test)

if __name__ == "__main__":
    app()
