"""``robotbench environment``: commands for FLL environment folders."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated

import typer

environment_app = typer.Typer(no_args_is_help=True, help="Check FLL environment folders.")


def report(folder: Path, models: bool = False) -> tuple[str, int]:
    """The text ``environment check`` prints, and the number of errors."""
    from robotbench.environment.load import EnvironmentError_, check, load
    from robotbench.environment.rules import rule_list

    try:
        loaded = load(folder)
    except EnvironmentError_ as e:
        return f"error: {e}", 1
    env = loaded.env
    problems = check(loaded, validate_models=models)
    W, H = env.table.inside_mm
    lines = [
        f"{env.season}, version {env.version}" + (f" ({env.update})" if env.update else ""),
        f"Table {W:g} x {H:g} mm inside, mat {env.mat.size_mm[0]:g} x "
        f"{env.mat.size_mm[1]:g} mm, mat image: {env.mat.image or 'none'}",
        f"{len(env.models)} models ({sum(not m.transcribed for m in env.models)} not "
        f"transcribed), {len(env.areas)} areas, {len(env.docks)} docks, "
        f"{len(env.variants)} variants, {len(env.missions)} missions",
        f"Content hash {loaded.content_hash()}",
        "",
        "Rules:",
    ]
    for name, at, value in rule_list(env):
        when = "not checked by the app" if at == "not checked" else f"checked at {at}"
        lines.append(f"  {name} ({when})" + (f": {value}" if value else ""))
    lines.append("")
    lines.append("Missions:")
    for m in env.missions:
        flag = ", No Equipment Constraint" if m.no_equipment else ""
        n = len(m.score)
        lines.append(f"  {m.id} {m.name}: {n} condition{'s' if n != 1 else ''}{flag}")
    errors = sum(p.severity == "error" for p in problems)
    warnings = sum(p.severity == "warning" for p in problems)
    lines.append("")
    lines.append(f"{errors} errors, {warnings} warnings")
    lines += [f"  {p}" for p in problems]
    return "\n".join(lines), errors


@environment_app.command("check")
def check_cmd(
    folder: Annotated[Path, typer.Argument(file_okay=False, help="Environment folder")],
    models: Annotated[
        bool, typer.Option(help="Also assemble each model file (needs the LDraw library).")
    ] = False,
) -> None:
    """Read an environment folder and list its problems."""
    text, errors = report(folder, models)
    typer.echo(text)
    raise typer.Exit(1 if errors else 0)
