"""MCP server: lets a model list parts, write TDL, validate it, read describe and look at it.

Run it with ``robotbench mcp`` (stdio transport). The tools take TDL as text, so a client can
write a model, validate it, read the description, look at four views, and fix it within
one session.
"""

from __future__ import annotations

import io
import json

from mcp.server.mcpserver import Image, MCPServer

INSTRUCTIONS = (
    "Build LEGO Technic and SPIKE Prime models in TDL, a YAML format that names parts and "
    "connects named connectors. Read the tdl_reference resource first. Use list_parts and "
    "get_part to choose parts and connector names, validate after every few statements, "
    "and use describe and render_views to check the model against the request."
)


def _assemble(tdl: str):
    from robotbench.tdl.assemble import loads
    from robotbench.tdl.check import run_checks

    asm = loads(tdl)
    mech = run_checks(asm) if asm.placed() else None
    return asm, mech


def build_server() -> MCPServer:
    server = MCPServer("robotbench", instructions=INSTRUCTIONS)

    @server.tool()
    def list_parts(kind: str = "") -> str:
        """Catalog parts with their connector names. kind filters by part kind (beam, axle,
        pin, gear, connector, frame, wheel, motor, sensor, hub, ...)."""
        from robotbench.llm.catalog_docs import part_entry
        from robotbench.parts.catalog import default_catalog

        cat = default_catalog()
        names = [n for n, e in cat.entries.items() if not kind or e.get("kind") == kind]
        return "\n".join(part_entry(cat, n, short=True) for n in names)

    @server.tool()
    def get_part(name: str) -> str:
        """Full entry for one part: title, size, and every connector with its kind,
        position and axis in studs."""
        from robotbench.llm.catalog_docs import part_entry
        from robotbench.parts.catalog import default_catalog

        cat = default_catalog()
        try:
            return part_entry(cat, name)
        except KeyError:
            return f"Unknown part {name!r}. Close names: {', '.join(cat.suggest(name)) or 'none'}"

    @server.tool()
    def validate(tdl: str) -> str:
        """Check a TDL model. Returns JSON diagnostics (code, path, line, message, fix) and a
        summary. An empty diagnostics list means the model is valid."""
        asm, _ = _assemble(tdl)
        return json.dumps(
            {
                "ok": asm.ok,
                "parts": len(asm.instances),
                "placed": len(asm.placed()),
                "diagnostics": [d.to_dict() for d in asm.diagnostics],
            },
            indent=1,
        )

    @server.tool()
    def describe(tdl: str) -> str:
        """Plain-text account of a model: parts, rigid bodies, degrees of freedom, gear
        meshes with ratios, and the speed of every turning part per motor."""
        from robotbench.tdl.check import describe as text

        asm, mech = _assemble(tdl)
        if mech is None:
            return "Nothing is placed; run validate."
        return text(asm, mech)

    @server.tool()
    def render_views(tdl: str, highlight: str = "") -> Image:
        """Four views of the model (iso, iso-back, front, top) in one PNG. highlight is a
        comma-separated list of part ids to show in color, with the rest in gray."""
        from PIL import Image as PILImage

        from robotbench.render.instructions import selection_model
        from robotbench.render.offscreen import render_views as views
        from robotbench.tdl.render import to_model

        asm, _ = _assemble(tdl)
        if highlight:
            model = selection_model(asm, {h.strip() for h in highlight.split(",")})
        else:
            model = to_model(asm)
        img = views(model, size=(1200, 900), title=asm.name or "")
        buf = io.BytesIO()
        PILImage.fromarray(img).save(buf, format="PNG")
        return Image(data=buf.getvalue(), format="png")

    @server.resource("robotbench://tdl-reference")
    def tdl_reference() -> str:
        """The TDL language reference."""
        from importlib import resources

        return resources.files("robotbench.data").joinpath("tdl.md").read_text(encoding="utf-8")

    @server.resource("robotbench://prompt")
    def prompt_pack() -> str:
        """Rules, worked examples and common mistakes for writing TDL."""
        from robotbench.llm.prompts import system_prompt

        return system_prompt()

    return server


def main() -> None:
    build_server().run()
