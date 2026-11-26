"""Block editor: a local web page with Blockly, a Run button and the 3D view.

``robotbench serve`` starts a small HTTP server on localhost. The page loads Blockly and
three.js from unpkg. Block definitions are generated from ``blocks.spec``, with our own
wording and plain colors (no LEGO artwork). Run sends the workspace to the server, which
converts it to a Program, runs it on the virtual hub with the model, and returns the
animation as a .glb, the motor positions and the program's text form.
"""

from __future__ import annotations

import base64
import io
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib import resources
from pathlib import Path

from robotbench.spike.blocks.model import Block, Program, Var
from robotbench.spike.blocks.spec import BLOCK_BY_OP, BLOCKS, COLOR_OPTIONS, SELECTORS

COLOURS = {
    "movement": "#d6589f",
    "motors": "#2f8fd8",
    "light": "#7b5cd6",
    "sound": "#c93fc0",
    "events": "#e6a500",
    "control": "#e08a00",
    "sensors": "#1e9bc2",
    "operators": "#3fa34d",
    "variables": "#e8632c",
}
NUMERIC_SELECTORS = {"steering", "number"}


def _options(arg) -> list[list[str]]:
    if arg.kind == "field":
        return [[lab, str(val)] for lab, val in arg.options]
    sel = SELECTORS.get(arg.selector, {})
    if arg.selector and arg.selector.endswith(("color-selector", "color-selector-vertical")):
        opts = [o for o in COLOR_OPTIONS if o[1] != "-1" or "vertical" not in arg.selector]
        return [[lab, str(val)] for lab, val in opts]
    return [[lab, str(val)] for lab, val in sel.get("options", [])]


def blockly_definitions() -> list[dict]:
    defs = []
    for spec in BLOCKS:
        parts = spec.msg.replace("%%", "%")
        args = []
        k = 0
        msg = ""
        for tok in __import__("re").split(r"(%[A-Z_0-9]+)", parts):
            if tok.startswith("%") and len(tok) > 1 and spec.arg(tok[1:]) is not None:
                a = spec.arg(tok[1:])
                k += 1
                msg += f"%{k}"
                if a.kind == "stack":
                    args.append({"type": "input_statement", "name": a.name})
                elif a.kind == "bool":
                    args.append({"type": "input_value", "name": a.name, "check": "Boolean"})
                elif a.kind in ("num", "posnum", "whole", "text"):
                    args.append({"type": "input_value", "name": a.name})
                elif a.kind == "var":
                    args.append({"type": "field_variable", "name": a.name, "variable": "count"})
                elif a.kind in ("broadcast", "broadcast_input"):
                    args.append({"type": "field_input", "name": a.name, "text": "message1"})
                elif (
                    a.kind == "sel"
                    and SELECTORS.get(a.selector, {}).get("value") in NUMERIC_SELECTORS
                ):
                    args.append({"type": "field_number", "name": a.name, "value": a.default})
                elif a.kind == "sel" and SELECTORS.get(a.selector, {}).get("value") == "matrix":
                    args.append({"type": "field_input", "name": a.name, "text": str(a.default)})
                else:
                    args.append(
                        {
                            "type": "field_dropdown",
                            "name": a.name,
                            "options": _options(a) or [[str(a.default), str(a.default)]],
                        }
                    )
            else:
                msg += tok.replace("%", "%%") if tok == "%" else tok
        d = {
            "type": spec.op,
            "message0": msg.strip(),
            "args0": args,
            "colour": COLOURS.get(spec.cat, "#888888"),
            "inputsInline": True,
        }
        if spec.kind == "hat":
            d["nextStatement"] = None
        elif spec.kind == "cap":
            d["previousStatement"] = None
        elif spec.kind == "reporter":
            d["output"] = None
        elif spec.kind == "boolean":
            d["output"] = "Boolean"
        else:
            d["previousStatement"] = None
            d["nextStatement"] = None
        defs.append(d)
    return defs


def toolbox() -> dict:
    cats: dict[str, list] = {}
    for spec in BLOCKS:
        cats.setdefault(spec.cat, []).append(spec)
    contents = []
    for cat, specs in cats.items():
        items = []
        for s in specs:
            item = {"kind": "block", "type": s.op}
            inputs = {}
            for a in s.args:
                if a.kind in ("num", "posnum", "whole"):
                    inputs[a.name] = {
                        "shadow": {"type": "math_number", "fields": {"NUM": a.default or 0}}
                    }
                elif a.kind == "text":
                    inputs[a.name] = {
                        "shadow": {"type": "text", "fields": {"TEXT": a.default or ""}}
                    }
            if inputs:
                item["inputs"] = inputs
            items.append(item)
        if cat == "variables":
            contents.append(
                {
                    "kind": "category",
                    "name": cat.title(),
                    "custom": "VARIABLE",
                    "colour": COLOURS[cat],
                }
            )
            continue
        contents.append(
            {"kind": "category", "name": cat.title(), "colour": COLOURS.get(cat), "contents": items}
        )
    return {"kind": "categoryToolbox", "contents": contents}


# --- Blockly JSON <-> Program -----------------------------------------------------------------


def _from_value(inp: dict | None, variables: dict):
    if not inp:
        return None
    b = inp.get("block") or inp.get("shadow")
    if b is None:
        return None
    if b["type"] == "math_number":
        v = b.get("fields", {}).get("NUM", 0)
        f = float(v)
        return int(f) if f.is_integer() else f
    if b["type"] == "text":
        return b.get("fields", {}).get("TEXT", "")
    return _from_block(b, variables)


def _from_block(b: dict, variables: dict) -> Block:
    op = b["type"]
    spec = BLOCK_BY_OP.get(op)
    blk = Block(op, {}, str(b.get("id") or ""))
    fields = b.get("fields", {})
    inputs = b.get("inputs", {})
    if spec is None:
        return blk
    for a in spec.args:
        if a.kind == "stack":
            blk.args[a.name] = _from_chain(inputs.get(a.name, {}).get("block"), variables)
        elif a.kind in ("bool", "num", "posnum", "whole", "text"):
            blk.args[a.name] = _from_value(inputs.get(a.name), variables)
        elif a.kind == "var":
            v = fields.get(a.name, {})
            vid = v.get("id") if isinstance(v, dict) else v
            blk.args[a.name] = Var(variables.get(vid, str(vid)))
        else:
            val = fields.get(a.name, a.default)
            if a.kind == "sel" and SELECTORS.get(a.selector, {}).get("value") in NUMERIC_SELECTORS:
                val = float(val)
                val = int(val) if val.is_integer() else val
            blk.args[a.name] = val
    return blk


def _from_chain(b: dict | None, variables: dict) -> list[Block]:
    out = []
    while b:
        out.append(_from_block(b, variables))
        b = (b.get("next") or {}).get("block")
    return out


def from_blockly(state: dict) -> Program:
    variables = {v["id"]: v["name"] for v in state.get("variables", [])}
    tops = state.get("blocks", {}).get("blocks", [])
    tops = sorted(tops, key=lambda b: (b.get("y", 0), b.get("x", 0)))
    prog = Program(name="Editor program")
    for t in tops:
        prog.stacks.append(_from_chain(t, variables))
    for name in variables.values():
        prog.variables.setdefault(name, 0)
    return prog


def _to_value(v, variables: dict) -> dict:
    if isinstance(v, Block):
        return {"block": _to_block(v, variables)}
    if isinstance(v, Var):
        return {
            "block": {
                "type": "data_variable",
                "fields": {"VARIABLE": {"id": variables.setdefault(v.name, v.name)}},
            }
        }
    if isinstance(v, int | float):
        return {"shadow": {"type": "math_number", "fields": {"NUM": v}}}
    return {"shadow": {"type": "text", "fields": {"TEXT": "" if v is None else str(v)}}}


def _to_block(b: Block, variables: dict) -> dict:
    spec = b.spec
    d: dict = {"type": b.op, "fields": {}, "inputs": {}}
    if b.id:
        d["id"] = b.id
    if spec is None:
        return d
    for a in spec.args:
        v = b.args.get(a.name, a.default)
        if a.kind == "stack":
            chain = _to_chain(v or [], variables)
            if chain:
                d["inputs"][a.name] = {"block": chain}
        elif a.kind == "bool":
            if isinstance(v, Block):
                d["inputs"][a.name] = {"block": _to_block(v, variables)}
        elif a.kind in ("num", "posnum", "whole", "text"):
            d["inputs"][a.name] = _to_value(v, variables)
        elif a.kind == "var":
            name = v.name if isinstance(v, Var) else str(v)
            d["fields"][a.name] = {"id": variables.setdefault(name, name)}
        else:
            d["fields"][a.name] = v.name if isinstance(v, Var) else v
    return d


def _to_chain(blocks: list[Block], variables: dict) -> dict | None:
    head = None
    for b in reversed(blocks):
        node = _to_block(b, variables)
        if head is not None:
            node["next"] = {"block": head}
        head = node
    return head


def to_blockly(prog: Program) -> dict:
    variables: dict[str, str] = {n: n for n in prog.variables}
    tops = []
    for k, st in enumerate(prog.stacks):
        chain = _to_chain(st, variables)
        if chain:
            chain["x"], chain["y"] = 40, 40 + 260 * k
            tops.append(chain)
    return {
        "blocks": {"languageVersion": 0, "blocks": tops},
        "variables": [{"name": n, "id": i} for n, i in variables.items()],
    }


# --- server ---------------------------------------------------------------------------------


class _State:
    model: Path | None = None
    seconds: float = 20.0
    program: str = ""


def run_request(text_or_state, model: Path | None, seconds: float) -> dict:
    from robotbench.export.gltf import export_glb
    from robotbench.solve.kinematics import Frames
    from robotbench.spike.blocks.interp import run_program
    from robotbench.spike.blocks.text import parse, render
    from robotbench.spike.runner import make_hub

    prog = parse(text_or_state) if isinstance(text_or_state, str) else from_blockly(text_or_state)
    hub = make_hub(model)
    run_program(prog, hub, seconds)
    out = {
        "text": render(prog),
        "time": round(hub.time, 2),
        "motors": {p: round(m.position, 1) for p, m in hub.motors.items()},
        "events": [[round(t, 2), e] for t, e in hub.trace.events],
    }
    if hub.world is not None and hub.trace.poses:
        import tempfile

        import numpy as np

        poses = np.array([np.repeat(np.eye(4)[None], hub.world.n, 0)] + hub.trace.poses)
        times = np.array([0.0] + hub.trace.pose_times)
        with tempfile.TemporaryDirectory() as d:
            p = export_glb(hub.asm, Path(d) / "run.glb", Frames(times, poses, hub.world.mech))
            out["glb"] = base64.b64encode(p.read_bytes()).decode()
    return out


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code: int, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802
        if self.path in ("/", "/index.html"):
            page = resources.files("robotbench.data").joinpath("editor.html").read_text("utf-8")
            self._send(200, page.encode(), "text/html; charset=utf-8")
        elif self.path == "/setup.json":
            from robotbench.spike.blocks.text import parse

            body = {
                "definitions": blockly_definitions(),
                "toolbox": toolbox(),
                "workspace": to_blockly(parse(_State.program)) if _State.program else None,
                "model": str(_State.model) if _State.model else None,
            }
            self._send(200, json.dumps(body).encode(), "application/json")
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):  # noqa: N802
        n = int(self.headers.get("Content-Length", 0))
        data = json.loads(self.rfile.read(n) or b"{}")
        try:
            if self.path == "/run":
                res = run_request(
                    data.get("text") or data.get("workspace"),
                    _State.model,
                    float(data.get("seconds", _State.seconds)),
                )
            elif self.path == "/to-text":
                from robotbench.spike.blocks.text import render

                res = {"text": render(from_blockly(data["workspace"]))}
            elif self.path == "/from-text":
                from robotbench.spike.blocks.text import parse

                res = {"workspace": to_blockly(parse(data["text"]))}
            else:
                self._send(404, b"not found", "text/plain")
                return
            self._send(200, json.dumps(res).encode(), "application/json")
        except Exception as e:  # report every failure to the page instead of dropping it
            self._send(400, json.dumps({"error": str(e)}).encode(), "application/json")


def serve(
    model: Path | None,
    program: str = "",
    port: int = 8770,
    seconds: float = 20.0,
    block: bool = True,
) -> ThreadingHTTPServer:
    _State.model = model
    _State.program = program
    _State.seconds = seconds
    server = ThreadingHTTPServer(("127.0.0.1", port), _Handler)
    if block:
        server.serve_forever()
    else:
        threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


_ = io  # kept for callers that stream results
