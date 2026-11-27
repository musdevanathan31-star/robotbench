"""The field editor: a coach's page for a season field (an environment folder).

Routes, all under ``routes(studio)``:

    GET  /fields                     the page (``?p=<project token>`` edits that project's field)
    GET  /api/fields                 season fields that came with the app, the coach's own
                                     fields, and the project's field
    GET  /api/fields/data?f=<id>     one field: table, mat, areas, models, rules, missions
    GET  /api/fields/mat?f=<id>      its mat picture
    GET  /api/fields/footprint?f=<id>&m=<model id>   a model seen from above, model mm
    POST /api/fields/copy            {f, p?, name?} copy a field into the project or the
                                     coach's fields folder
    POST /api/fields/new             {name} an empty field in the coach's fields folder
    POST /api/fields/save            {f, changes} see environment.edit.apply_changes
    POST /api/fields/twopoint        {model_a, model_b, mat_a, mat_b}
    POST /api/fields/mat             {f, kind: flat | photo, data (base64), corners?}
    POST /api/fields/score           {f, moves, joints, contacts, tokens}

A field is named by an id the server hands out, so no request names a folder. Fields under
examples/environments came with the app and can't be changed in place. The editor offers a
copy instead.
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import io
from pathlib import Path

import numpy as np
from starlette.requests import Request
from starlette.responses import FileResponse, HTMLResponse, JSONResponse, Response
from starlette.routing import Route

from robotbench.environment import edit
from robotbench.environment.load import EnvironmentError_, load
from robotbench.studio import project as projects

PROJECT_FIELD = "field"  # folder a project's own copy of its field goes in

EMPTY_FIELD = """environment: "0.1"
season: {name}
version: 1
table: {{inside_mm: [2362, 1143], wall_height_mm: 64, wall_thickness_mm: 38,
        mat_align: bottom-center}}
mat: {{image: null, size_mm: [2000, 1143]}}
areas: {{}}
models: []
rules:
  match_seconds: 150
  inspection: {{height_limit_mm: 305}}
  precision_tokens:
    start: 6
    points: {{0: 0, 1: 10, 2: 15, 3: 25, 4: 35, 5: 50, 6: 50}}
missions: []
"""

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Season field</title>
<link rel="icon" href="data:,">
<link rel="stylesheet" href="/web/studio.css">
<link rel="stylesheet" href="/web/fieldeditor.css">
</head>
<body>
<main id="fe"></main>
<script type="module" src="/web/fieldeditor.js"></script>
</body>
</html>
"""


def _fid(path: Path) -> str:
    return hashlib.sha1(str(Path(path).resolve()).lower().encode()).hexdigest()[:12]


class Fields:
    """The field ids handed out, and where the coach's own fields go."""

    def __init__(self, studio):
        self.st = studio
        self.known: dict[str, Path] = {}
        self._starts: dict[str, object] = {}

    def mine_dir(self) -> Path:
        if self.st.projects_dir is not None:
            return Path(self.st.projects_dir).parent / "fields"
        from robotbench.studio.server import DEFAULT_PROJECTS

        return Path(DEFAULT_PROJECTS).parent / "fields"

    def add(self, path: Path) -> str:
        fid = _fid(path)
        self.known[fid] = Path(path).resolve()
        return fid

    def folder(self, fid: str) -> Path:
        p = self.known.get(fid)
        if p is None:
            raise EnvironmentError_("This field isn't open in this app. Go back and pick it again.")
        return p

    def built_in(self, path: Path) -> bool:
        base = edit.examples_fields().resolve()
        return Path(path).resolve() == base or base in Path(path).resolve().parents

    def row(self, r: dict) -> dict:
        return {**{k: r[k] for k in ("name", "models")}, "id": self.add(Path(r["path"])),
                "built_in": self.built_in(Path(r["path"]))}


def _project(st, token: str | None):
    if not token:
        return None
    root = st.roots.get(token)
    return projects.open_project(root) if root is not None else None


def field_data(folder: Path, fid: str, editable: bool) -> dict:
    loaded = load(folder)
    env = loaded.env
    raw_areas = {}
    for name, a in env.areas.items():
        raw_areas[name] = {
            "kind": a.kind,
            "name": a.name,
            "home": a.home,
            "points": [list(p) for p in a.points] if a.points is not None else None,
            "model": a.model,
        }
    pt = env.rules.precision_tokens
    image = env.mat.image and (folder / env.mat.image).exists()
    return {
        "id": fid,
        "name": env.season,
        "editable": editable,
        "table": {"inside_mm": list(env.table.inside_mm), "offset": list(env.mat_offset())},
        "mat": {"size_mm": list(env.mat.size_mm), "image": bool(image)},
        "areas": raw_areas,
        "models": [
            {
                "id": m.id,
                "name": m.name,
                "mission": m.mission,
                "at": list(m.at) if m.at else None,
                "loose": m.mount == "loose",
                "dock": m.mount == "dock",
                "joints": list(m.joints),
                "bodies": list(m.bodies),
                "has_file": loaded.path(m.file).exists(),
            }
            for m in env.models
        ],
        "rules": {
            "match_seconds": env.rules.match_seconds,
            "height_limit_mm": env.rules.inspection.height_limit_mm,
            "tokens_start": pt.start if pt else None,
            "token_points": {str(k): v for k, v in pt.points.items()} if pt else None,
        },
        "missions": [
            {"id": m.id, "name": m.name, "models": m.models, "scored": bool(m.score)}
            for m in env.missions
        ],
        "problems": [str(p) for p in loaded.problems if p.severity == "error"][:20],
    }


def _start(fields: Fields, folder: Path):
    """The field before a match, measured once per folder content."""
    from robotbench.environment.field import start_state

    loaded = load(folder)
    key = (str(folder), loaded.content_hash())
    if key not in fields._starts:
        fields._starts[key] = start_state(loaded)
    return loaded, fields._starts[key]


def check_score(fields: Fields, folder: Path, body: dict) -> dict:
    """Score the field after the coach's hand changes."""
    import copy

    from robotbench.environment import geometry as geo
    from robotbench.environment.scoring import score, summary

    loaded, start = _start(fields, folder)
    st = copy.deepcopy(start)
    moves = body.get("moves") or {}
    for name, b in st.bodies.items():
        mid = name.split(".", 1)[0]
        mv = moves.get(name) or moves.get(mid)
        if not mv:
            continue
        dx, dy, dh = (float(v) for v in (list(mv) + [0, 0, 0])[:3])
        flip = len(mv) > 3 and bool(mv[3])
        m = loaded.env.model(mid)
        cx, cy = (m.at[0], m.at[1]) if m and m.at else (b.position[0], b.position[1])
        r = geo.rotation_z(dh)
        p = np.asarray(b.position, float)
        rel = r @ (p - np.array([cx, cy, 0.0]))
        newp = rel + np.array([cx + dx, cy + dy, 0.0])
        rot = r @ np.asarray(b.rotation, float)
        if flip:
            rot = rot @ np.diag([1.0, -1.0, -1.0])
        b.position = tuple(float(v) for v in newp)
        b.rotation = rot
    for k, v in (body.get("joints") or {}).items():
        if k in st.joints:
            st.joints[k] = float(v)
    if body.get("contacts") is not None:
        st.contacts = {frozenset(map(str, pair)) for pair in body["contacts"] if len(pair) == 2}
    tokens = body.get("tokens")
    res = score(loaded.env, st, tokens_left=int(tokens) if tokens is not None else None)
    out = summary(res)
    out["token_points"] = res.token_points
    out["contacts"] = sorted(sorted(p) for p in st.contacts)
    out["bodies"] = sorted(st.bodies)
    out["joints"] = st.joints
    return out


def routes(studio) -> list[Route]:
    fields = Fields(studio)
    studio.fields = fields

    async def page(request: Request) -> Response:
        html = PAGE
        if studio.server_mode:
            html = html.replace("<body>", '<body data-server="1">', 1)
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    def err(e: Exception) -> JSONResponse:
        return JSONResponse({"error": str(e)})

    async def listing(request: Request) -> Response:
        seasons = await asyncio.to_thread(edit.season_fields, edit.examples_fields())
        mine = await asyncio.to_thread(edit.season_fields, fields.mine_dir())
        out = {"seasons": [fields.row(r) for r in seasons],
               "mine": [fields.row(r) for r in mine], "project": None}
        try:
            proj = _project(studio, request.query_params.get("p"))
        except projects.ProjectError as e:
            return err(e)
        if proj is not None:
            env = proj.environment()
            row = {"name": proj.name, "field": None}
            if env is not None and (Path(env) / "environment.yaml").exists():
                row["field"] = {"id": fields.add(Path(env)), "built_in": fields.built_in(env)}
            out["project"] = row
        return JSONResponse(out)

    async def data(request: Request) -> Response:
        try:
            folder = fields.folder(request.query_params.get("f", ""))
            d = await asyncio.to_thread(
                field_data, folder, _fid(folder), not fields.built_in(folder)
            )
        except EnvironmentError_ as e:
            return err(e)
        return JSONResponse(d)

    async def mat(request: Request) -> Response:
        try:
            folder = fields.folder(request.query_params.get("f", ""))
            env = load(folder).env
        except EnvironmentError_ as e:
            return Response(str(e), status_code=404)
        if not env.mat.image or not (folder / env.mat.image).exists():
            return Response("No mat picture.", status_code=404)
        return FileResponse(folder / env.mat.image, headers={"Cache-Control": "no-cache"})

    async def footprint(request: Request) -> Response:
        from robotbench.environment.footprint import footprint as fp

        try:
            folder = fields.folder(request.query_params.get("f", ""))
            loaded = load(folder)
            m = loaded.env.model(request.query_params.get("m", ""))
            if m is None or not loaded.path(m.file).exists():
                return JSONResponse({"parts": [], "outline": [], "box": [-20, -20, 20, 20]})
            out = await asyncio.to_thread(fp, loaded.path(m.file))
        except Exception as e:  # a model that doesn't build still gets a mark on the map
            return JSONResponse({"parts": [], "outline": [], "box": [-20, -20, 20, 20],
                                 "error": f"This model can't be drawn ({e})."})
        return JSONResponse(out)

    async def copy_(request: Request) -> Response:
        body = await request.json()
        try:
            src = fields.folder(str(body.get("f") or ""))
            proj = _project(studio, body.get("p"))
            if proj is not None:
                dest = proj.root / PROJECT_FIELD
                if dest.exists():
                    dest = projects.unique_folder(proj.root, PROJECT_FIELD)
            else:
                parent = fields.mine_dir()
                parent.mkdir(parents=True, exist_ok=True)
                dest = projects.unique_folder(parent, str(body.get("name") or src.name))
            await asyncio.to_thread(edit.copy_field, src, dest)
            if proj is not None:
                proj.settings["environment"] = dest.name
                proj.save_settings()
                sess = studio.sessions.get(body.get("p"))
                if sess is not None:
                    sess.project.settings["environment"] = dest.name
        except (EnvironmentError_, projects.ProjectError, OSError) as e:
            return err(e)
        return JSONResponse({"id": fields.add(dest)})

    async def new(request: Request) -> Response:
        body = await request.json()
        name = str(body.get("name") or "").strip()
        if not name:
            return err(EnvironmentError_("Type a name for the field."))
        try:
            parent = fields.mine_dir()
            parent.mkdir(parents=True, exist_ok=True)
            dest = projects.unique_folder(parent, name)
            dest.mkdir()
            (dest / "models").mkdir()
            safe = name.replace('"', "'")
            (dest / "environment.yaml").write_text(
                EMPTY_FIELD.format(name=f'"{safe}"'), encoding="utf-8"
            )
        except (OSError, projects.ProjectError) as e:
            return err(e)
        return JSONResponse({"id": fields.add(dest)})

    def writable(fid: str) -> Path:
        folder = fields.folder(fid)
        if fields.built_in(folder):
            raise EnvironmentError_("This season field came with the app. Make a copy to change it.")
        return folder

    async def save(request: Request) -> Response:
        body = await request.json()
        try:
            folder = writable(str(body.get("f") or ""))
            await asyncio.to_thread(edit.save_changes, folder, body.get("changes") or {})
        except (EnvironmentError_, ValueError) as e:
            return err(e)
        return JSONResponse({"ok": True})

    async def twopoint(request: Request) -> Response:
        b = await request.json()
        try:
            tp = edit.two_point_pose(b["model_a"], b["model_b"], b["mat_a"], b["mat_b"])
        except (KeyError, ValueError, TypeError) as e:
            return err(ValueError(str(e) or "Click two marks on the model and two on the mat."))
        return JSONResponse({"at": list(tp.at), "warning": tp.warning(),
                             "model_mm": tp.model_mm, "mat_mm": tp.mat_mm})

    async def mat_upload(request: Request) -> Response:
        from PIL import Image

        b = await request.json()
        try:
            folder = writable(str(b.get("f") or ""))
            raw = base64.b64decode(str(b.get("data") or "").split(",")[-1])
            img = Image.open(io.BytesIO(raw))
            size = load(folder).env.mat.size_mm
            if b.get("kind") == "photo":
                corners = [tuple(map(float, c)) for c in b.get("corners") or []]
                if len(corners) != 4:
                    raise ValueError("Click the four corners of the mat.")
                out = await asyncio.to_thread(edit.straighten, img, corners, size)
            else:
                w, h = int(size[0] * 2), int(size[1] * 2)
                out = img.convert("RGB").resize((w, h))
            await asyncio.to_thread(out.save, folder / "mat.png")
            await asyncio.to_thread(edit.save_changes, folder, {"mat": {"image": "mat.png"}})
        except (EnvironmentError_, ValueError, OSError) as e:
            return err(e)
        return JSONResponse({"ok": True})

    async def score_(request: Request) -> Response:
        b = await request.json()
        try:
            folder = fields.folder(str(b.get("f") or ""))
            out = await asyncio.to_thread(check_score, fields, folder, b)
        except EnvironmentError_ as e:
            return err(e)
        return JSONResponse(out)

    return [
        Route("/fields", page),
        Route("/api/fields", listing),
        Route("/api/fields/data", data),
        Route("/api/fields/mat", mat),
        Route("/api/fields/footprint", footprint),
        Route("/api/fields/copy", copy_, methods=["POST"]),
        Route("/api/fields/new", new, methods=["POST"]),
        Route("/api/fields/save", save, methods=["POST"]),
        Route("/api/fields/twopoint", twopoint, methods=["POST"]),
        Route("/api/fields/mat", mat_upload, methods=["POST"]),
        Route("/api/fields/score", score_, methods=["POST"]),
    ]
