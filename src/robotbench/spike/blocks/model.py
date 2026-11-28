"""Word-block programs as a tree, and conversion to and from Scratch 3 project.json.

A program is a list of stacks. A stack is a list of blocks run in order, and the first
block of a top-level stack is usually a hat. Each block holds its arguments by name: a
number or string literal, a selector or field value, a variable name, a nested reporter
block, or a list of blocks for a statement input.
"""

from __future__ import annotations

import json
import random
import string
import zipfile
from dataclasses import dataclass, field
from io import BytesIO
from pathlib import Path
from typing import Any

from robotbench.spike.blocks.spec import (
    BLOCK_BY_OP,
    EXT_ORDER,
    KIND_SHADOW,
    PRIMITIVE_BY_CODE,
    PRIMITIVES,
    SELECTORS,
    extension_of,
)


@dataclass
class Var:
    name: str
    id: str = ""


@dataclass
class Block:
    op: str
    args: dict[str, Any] = field(default_factory=dict)
    id: str = ""
    raw: dict | None = None  # the original JSON for opcodes outside the table

    @property
    def spec(self):
        return BLOCK_BY_OP.get(self.op)


# My Blocks are Scratch procedures. In the tree they are written as:
#   Block(PROC_DEF, {"PROCCODE": "gyro turn %s", "ARGNAMES": ["degrees"]})  first block of a stack
#   Block(PROC_CALL, {"PROCCODE": "gyro turn %s", "ARGS": [90]})
#   Block(PROC_ARG, {"VALUE": "degrees"})  reads an input inside the definition
BLANK_SVG = "deadc057000000000000000000000000"
PROC_DEF = "procedures_definition"
PROC_CALL = "procedures_call"
PROC_ARG = "argument_reporter_string_number"
PROC_OPS = (PROC_DEF, PROC_CALL, PROC_ARG, "argument_reporter_boolean")


def proc_arg_count(proccode: str) -> int:
    return sum(proccode.count(t) for t in ("%s", "%n", "%b"))


@dataclass
class Program:
    stacks: list[list[Block]] = field(default_factory=list)
    variables: dict[str, Any] = field(default_factory=dict)  # name -> initial value
    name: str = "Project"


# --- reading project.json ---------------------------------------------------------------------


class _Reader:
    def __init__(self, blocks: dict):
        self.blocks = blocks

    def value(self, inp) -> Any:
        """A primitive, a shadow's value, or a reporter Block for an input array."""
        if not isinstance(inp, list) or not inp:
            return None
        kind = inp[0]
        if kind == 1:
            return self.leaf(inp[1])
        if kind in (2, 3):
            return self.leaf(inp[1])
        return None

    def leaf(self, ref) -> Any:
        if ref is None:
            return None
        if isinstance(ref, list):
            code = ref[0]
            if code == 12:
                return Var(ref[1], ref[2] if len(ref) > 2 else "")
            if code == 11:
                return ref[1]  # broadcast name
            if code in PRIMITIVE_BY_CODE:
                return _num(ref[1]) if code != 10 else str(ref[1])
            return ref[1] if len(ref) > 1 else None
        b = self.blocks.get(ref)
        if b is None:
            return None
        op = b["opcode"]
        if op in PRIMITIVES:
            fname = PRIMITIVES[op][1]
            v = b.get("fields", {}).get(fname, [None])[0]
            return str(v) if op == "text" else _num(v)
        if b.get("shadow"):
            fields = b.get("fields", {})
            if fields:
                return next(iter(fields.values()))[0]
            return None
        return self.block(ref)

    def block(self, bid: str) -> Block:
        b = self.blocks[bid]
        op = b["opcode"]
        spec = BLOCK_BY_OP.get(op)
        blk = Block(op, {}, bid)
        inputs = b.get("inputs", {})
        fields = b.get("fields", {})
        if op in PROC_OPS:
            return self.proc(blk, b)
        if spec is None:
            blk.raw = b
            for name, inp in inputs.items():
                if name.startswith("SUBSTACK"):
                    blk.args[name] = self.stack(inp[1] if len(inp) > 1 else None)
                else:
                    blk.args[name] = self.value(inp)
            for name, f in fields.items():
                blk.args[name] = f[0]
            return blk
        for a in spec.args:
            if a.kind == "stack":
                inp = inputs.get(a.name)
                blk.args[a.name] = self.stack(inp[1] if inp and len(inp) > 1 else None)
            elif a.kind in ("field",):
                blk.args[a.name] = fields.get(a.name, [a.default])[0]
            elif a.kind in ("var", "broadcast"):
                f = fields.get(a.name)
                blk.args[a.name] = Var(f[0], f[1] if len(f) > 1 else "") if f else None
            else:
                blk.args[a.name] = self.value(inputs.get(a.name))
        return blk

    def proc(self, blk: Block, b: dict) -> Block:
        if blk.op == PROC_DEF:
            ref = b.get("inputs", {}).get("custom_block", [None, None])[1]
            m = self.blocks.get(ref, {}).get("mutation", {}) if isinstance(ref, str) else {}
            blk.args = {
                "PROCCODE": m.get("proccode", ""),
                "ARGNAMES": json.loads(m.get("argumentnames", "[]")),
            }
        elif blk.op == PROC_CALL:
            m = b.get("mutation", {})
            ids = json.loads(m.get("argumentids", "[]"))
            inputs = b.get("inputs", {})
            blk.args = {
                "PROCCODE": m.get("proccode", ""),
                "ARGS": [self.value(inputs.get(i)) for i in ids],
            }
        else:
            blk.args = {"VALUE": b.get("fields", {}).get("VALUE", [""])[0]}
        return blk

    def stack(self, bid: str | None) -> list[Block]:
        out = []
        while bid:
            out.append(self.block(bid))
            bid = self.blocks[bid].get("next")
        return out


def _num(v):
    if v is None or v == "":
        return ""
    try:
        f = float(v)
    except (TypeError, ValueError):
        return v
    return int(f) if f.is_integer() else f


def from_project(project: dict, name: str = "Project") -> Program:
    target = next((t for t in project["targets"] if not t.get("isStage")), project["targets"][0])
    blocks = {k: v for k, v in target.get("blocks", {}).items() if isinstance(v, dict)}
    r = _Reader(blocks)
    tops = [(k, v) for k, v in blocks.items() if v.get("topLevel") and not v.get("shadow")]
    tops.sort(key=lambda kv: (kv[1].get("y", 0), kv[1].get("x", 0)))
    prog = Program(name=name)
    for t in project["targets"]:
        for _vid, (vname, val, *_rest) in (t.get("variables") or {}).items():
            prog.variables[vname] = val
    for bid, _ in tops:
        prog.stacks.append(r.stack(bid))
    return prog


# --- writing project.json ---------------------------------------------------------------------

_ID = string.ascii_letters + string.digits + "!#%()*+,-./:;=?@[]^_`{|}~"


def _new_id(rng: random.Random) -> str:
    return "".join(rng.choice(_ID) for _ in range(20))


class _Writer:
    def __init__(self, seed: int = 1):
        self.rng = random.Random(seed)
        self.blocks: dict[str, dict] = {}
        self.vars: dict[str, str] = {}
        self.broadcasts: dict[str, str] = {}
        self.exts: set[str] = set()
        self.proc_ids: dict[str, list[str]] = {}  # proccode -> argument ids

    def var_id(self, name: str) -> str:
        return self.vars.setdefault(name, _new_id(self.rng))

    def shadow(self, op: str, fields: dict, parent: str) -> str:
        sid = _new_id(self.rng)
        self.blocks[sid] = {
            "opcode": op,
            "next": None,
            "parent": parent,
            "inputs": {},
            "fields": fields,
            "shadow": True,
            "topLevel": False,
        }
        return sid

    def stack(
        self, blocks: list[Block], parent: str | None, top: tuple | None = None
    ) -> str | None:
        first = prev = None
        for i, b in enumerate(blocks):
            bid = self.block(b, prev if prev else parent)
            if top is not None and i == 0:
                self.blocks[bid].update({"topLevel": True, "x": top[0], "y": top[1]})
            if prev:
                self.blocks[prev]["next"] = bid
            first = first or bid
            prev = bid
        return first

    def block(self, b: Block, parent: str | None) -> str:
        bid = _new_id(self.rng)
        node = {
            "opcode": b.op,
            "next": None,
            "parent": parent,
            "inputs": {},
            "fields": {},
            "shadow": False,
            "topLevel": False,
        }
        self.blocks[bid] = node
        ext = extension_of(b.op)
        if ext:
            self.exts.add(ext)
        if b.op in PROC_OPS:
            self.proc(b, bid, node)
            return bid
        spec = b.spec
        if spec is None:
            raw = b.raw or {}
            node["inputs"] = raw.get("inputs", {})
            node["fields"] = raw.get("fields", {})
            return bid
        for a in spec.args:
            v = b.args.get(a.name, a.default)
            if a.kind == "stack":
                sub = self.stack(v or [], bid)
                if sub:
                    node["inputs"][a.name] = [2, sub]
            elif a.kind == "field":
                node["fields"][a.name] = [v, None]
            elif a.kind == "var":
                name = v.name if isinstance(v, Var) else str(v)
                node["fields"][a.name] = [name, self.var_id(name)]
            elif a.kind == "broadcast":
                name = v.name if isinstance(v, Var) else str(v)
                bid_ = self.broadcasts.setdefault(name, _new_id(self.rng))
                node["fields"][a.name] = [name, bid_]
            elif a.kind == "broadcast_input":
                name = v.name if isinstance(v, Var) else str(v)
                bid_ = self.broadcasts.setdefault(name, _new_id(self.rng))
                node["inputs"][a.name] = [1, [11, name, bid_]]
            elif a.kind == "bool":
                if isinstance(v, Block):
                    node["inputs"][a.name] = [2, self.block(v, bid)]
            elif a.kind == "sel":
                fname = SELECTORS.get(a.selector, {}).get("field", f"field_{a.selector}")
                shadow = self.shadow(a.selector, {fname: [_s(v), None]}, bid)
                if isinstance(v, Block):
                    node["inputs"][a.name] = [3, self.block(v, bid), shadow]
                else:
                    node["inputs"][a.name] = [1, shadow]
            else:
                shadow_op = KIND_SHADOW.get(a.kind, "text")
                code, fname = PRIMITIVES[shadow_op]
                if isinstance(v, Block):
                    sh = [code, _s(a.default)]
                    node["inputs"][a.name] = [3, self.block(v, bid), sh]
                elif isinstance(v, Var):
                    node["inputs"][a.name] = [
                        3,
                        [12, v.name, self.var_id(v.name)],
                        [code, _s(a.default)],
                    ]
                else:
                    node["inputs"][a.name] = [1, [code, _s(v)]]
        return bid

    def arg_ids(self, proccode: str) -> list[str]:
        if proccode not in self.proc_ids:
            self.proc_ids[proccode] = [_new_id(self.rng) for _ in range(proc_arg_count(proccode))]
        return self.proc_ids[proccode]

    def proc(self, b: Block, bid: str, node: dict) -> None:
        """Write a My Block definition, call or input reporter in the SPIKE App's format."""
        if b.op in (PROC_ARG, "argument_reporter_boolean"):
            node["fields"]["VALUE"] = [str(b.args.get("VALUE", "")), None]
            return
        proccode = str(b.args["PROCCODE"])
        ids = self.arg_ids(proccode)
        if b.op == PROC_DEF:
            names = [str(n) for n in b.args.get("ARGNAMES", [])]
            pid = _new_id(self.rng)
            self.blocks[pid] = {
                "opcode": "procedures_prototype",
                "next": None,
                "parent": bid,
                "inputs": {},
                "fields": {},
                "shadow": True,
                "topLevel": False,
                "mutation": {
                    "tagName": "mutation",
                    "children": [],
                    "proccode": proccode,
                    "argumentids": json.dumps(ids),
                    "argumentnames": json.dumps(names),
                    "argumentdefaults": json.dumps([""] * len(ids)),
                    "warp": "false",
                },
            }
            for aid, name in zip(ids, names, strict=True):
                rid = self.shadow(PROC_ARG, {"VALUE": [name, None]}, pid)
                self.blocks[pid]["inputs"][aid] = [1, rid]
            node["inputs"]["custom_block"] = [1, pid]
            return
        node["mutation"] = {
            "tagName": "mutation",
            "children": [],
            "proccode": proccode,
            "argumentids": json.dumps(ids),
            "warp": "false",
        }
        for aid, v in zip(ids, b.args.get("ARGS", []), strict=False):
            if isinstance(v, Block):
                node["inputs"][aid] = [3, self.block(v, bid), [10, ""]]
            elif isinstance(v, Var):
                node["inputs"][aid] = [3, [12, v.name, self.var_id(v.name)], [10, ""]]
            else:
                node["inputs"][aid] = [1, [10, _s(v)]]


def _height(blocks: list[Block]) -> int:
    """Rough drawn height of a stack in the app, for spacing top-level stacks apart."""
    h = 0
    for b in blocks:
        h += 56
        for v in b.args.values():
            if isinstance(v, list) and v and isinstance(v[0], Block):
                h += _height(v) + 40
    return h


def _s(v) -> str:
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    return "" if v is None else str(v)


def to_project(prog: Program) -> dict:
    w = _Writer()
    for vname in prog.variables:
        w.var_id(vname)
    y = 0
    for st in prog.stacks:
        w.stack(st, None, top=(0, y))
        y += max(400, _height(st) + 120)
    variables = {vid: [name, prog.variables.get(name, 0)] for name, vid in w.vars.items()}
    exts = [e for e in EXT_ORDER if e in w.exts] + sorted(w.exts - set(EXT_ORDER))

    # The SPIKE app refuses a project ("No valid projects") whose targets have no costume.
    # These are the empty costumes the app writes itself.
    def costume(name, cx, cy):
        return {
            "assetId": BLANK_SVG,
            "name": name,
            "bitmapResolution": 1,
            "md5ext": f"{BLANK_SVG}.svg",
            "dataFormat": "svg",
            "rotationCenterX": cx,
            "rotationCenterY": cy,
        }

    stage = {
        "isStage": True,
        "name": "Stage",
        "variables": {},
        "lists": {},
        "broadcasts": {v: k for k, v in w.broadcasts.items()},
        "blocks": {},
        "comments": {},
        "currentCostume": 0,
        "costumes": [costume("backdrop1", 47, 55)],
        "sounds": [],
        "volume": 100,
        "layerOrder": 0,
        "tempo": 60,
        "videoTransparency": 50,
        "videoState": "on",
        "textToSpeechLanguage": None,
    }
    sprite = {
        "isStage": False,
        "name": "robotbench",
        "variables": variables,
        "lists": {},
        "broadcasts": {},
        "blocks": w.blocks,
        "comments": {},
        "currentCostume": 0,
        "costumes": [costume("robotbench", 240, 180)],
        "sounds": [],
        "volume": 100,
        "layerOrder": 1,
        "visible": True,
        "x": 0,
        "y": 0,
        "size": 100,
        "direction": 90,
        "draggable": False,
        "rotationStyle": "all around",
    }
    return {
        "targets": [stage, sprite],
        "monitors": [],
        "extensions": exts,
        "meta": {"semver": "3.0.0", "vm": "0.2.0", "agent": "robotbench"},
    }


# --- .llsp3 files -----------------------------------------------------------------------------


def read_llsp3(path: str | Path) -> Program:
    with zipfile.ZipFile(path) as z:
        manifest = json.loads(z.read("manifest.json")) if "manifest.json" in z.namelist() else {}
        if "scratch.sb3" not in z.namelist():
            if manifest.get("type") == "python" or "projectbody.json" in z.namelist():
                raise ValueError("This is a SPIKE Python project, not a word-block project.")
            raise ValueError("No scratch.sb3 in the file.")
        sb3 = zipfile.ZipFile(BytesIO(z.read("scratch.sb3")))
        project = json.loads(sb3.read("project.json"))
    return from_project(project, manifest.get("name", Path(path).stem))


def python_source(path: str | Path) -> str | None:
    """The program text of a SPIKE Python .llsp3, or None for a word-block project."""
    with zipfile.ZipFile(path) as z:
        if "projectbody.json" in z.namelist():
            return json.loads(z.read("projectbody.json")).get("main", "")
    return None


def write_llsp3(prog: Program, path: str | Path) -> Path:
    from datetime import UTC, datetime

    project = to_project(prog)
    sb = BytesIO()
    with zipfile.ZipFile(sb, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("project.json", json.dumps(project))
        z.writestr(f"{BLANK_SVG}.svg", "", compress_type=zipfile.ZIP_STORED)
    data = sb.getvalue()
    now = datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")
    rng = random.Random(2)
    manifest = {
        "type": "word-blocks",
        "autoDelete": False,
        "created": now,
        "id": "".join(rng.choice(string.ascii_letters + string.digits) for _ in range(12)),
        "lastsaved": now,
        "size": len(data),
        "name": prog.name,
        "slotIndex": 0,
        "workspaceX": 120,
        "workspaceY": 120,
        "zoomLevel": 0.675,
        "showAllBlocks": False,
        "version": 38,
        "hardware": {_new_id(rng): {"type": "flipper"}},
        "extensions": project["extensions"],
        "state": {
            "playMode": "download",
            "canvasDrawerTab": "monitorTab",
            "canvasDrawerOpen": False,
        },
        "extraFiles": [],
    }
    out = Path(path)
    # The app stores the outer files uncompressed and deflates only project.json.
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:
        z.writestr("manifest.json", json.dumps(manifest))
        z.writestr("scratch.sb3", data)
        z.writestr("icon.svg", '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 60 60"/>')
    return out
