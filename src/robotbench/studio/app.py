"""The Starlette app behind ``robotbench studio``.

Routes:

    GET  /                       the page (start screen, or a project with ?p=<token>)
    GET  /web/<file>             the page's scripts and styles from robotbench/data/web
    GET  /mesh/<key>.glb         one part in one color, see studio.meshes
    GET  /api/start              library state, recent projects, starting robots, and the
                                 token of the project given on the command line
    POST /api/new                {name, parent, robot} -> {token} or {error}
    POST /api/open               {path} -> {token} or {error}
    POST /api/forget             {path} removes a project from the recent list
    GET  /fields and /api/fields/...  the field editor, see studio.field_editor
    WS   /ws?p=<token>&tab=<id>  the session, message format in docs/build/shell.md

In server mode (``robotbench studio --host 0.0.0.0``) every request needs the access key. The
printed link carries it as ``?key=<key>``; the first request with it gets a cookie and a
redirect to the same address without the key. Projects then come from one projects folder
on the server, and no request can name a folder.
"""

from __future__ import annotations

import asyncio
import contextlib
import hashlib
import json
import secrets
import threading
from http.cookies import SimpleCookie
from importlib import resources
from pathlib import Path
from urllib.parse import parse_qsl, urlencode

from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import (
    FileResponse,
    HTMLResponse,
    JSONResponse,
    PlainTextResponse,
    RedirectResponse,
    Response,
)
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles
from starlette.websockets import WebSocket, WebSocketDisconnect

from robotbench.studio import field_editor, match_tab, program_tab, tests_tab
from robotbench.studio import project as projects
from robotbench.studio.meshes import MeshStore
from robotbench.studio.session import Client, Session
from robotbench.studio.sheets import sheet_route


class _WebFiles(StaticFiles):
    """The page's own files, checked with the server on every load so an update shows."""

    def file_response(self, *args, **kwargs) -> Response:
        resp = super().file_response(*args, **kwargs)
        resp.headers["Cache-Control"] = "no-cache"
        return resp


def web_dir() -> Path:
    return Path(str(resources.files("robotbench.data").joinpath("web")))



def _default_projects():
    from robotbench.studio.server import DEFAULT_PROJECTS

    return DEFAULT_PROJECTS

KEY_COOKIE = "robotbench_key"
NO_KEY = (
    "This page needs the link with its access key. "
    "Ask the person who started robotbench studio for the link."
)


class AccessKey:
    """ASGI middleware for server mode: a request needs the key in its cookie, or in
    ``?key=`` on a page load, which sets the cookie and redirects without the key."""

    def __init__(self, app, key: str):
        self.app = app
        self.key = key

    def _ok(self, value: str | None) -> bool:
        return bool(value) and secrets.compare_digest(str(value), self.key)

    async def __call__(self, scope, receive, send):
        if scope["type"] not in ("http", "websocket"):
            await self.app(scope, receive, send)
            return
        query = parse_qsl(scope.get("query_string", b"").decode("latin-1"))
        given = next((v for k, v in query if k == "key"), None)
        raw = b"; ".join(v for k, v in scope.get("headers") or [] if k == b"cookie")
        jar = SimpleCookie()
        with contextlib.suppress(Exception):
            jar.load(raw.decode("latin-1"))
        cookie = jar[KEY_COOKIE].value if KEY_COOKIE in jar else None
        if scope["type"] == "http" and self._ok(given):
            rest = urlencode([(k, v) for k, v in query if k != "key"])
            resp = RedirectResponse(scope["path"] + (f"?{rest}" if rest else ""), status_code=303)
            resp.set_cookie(KEY_COOKIE, self.key, httponly=True, samesite="strict")
            await resp(scope, receive, send)
            return
        if self._ok(cookie):
            await self.app(scope, receive, send)
            return
        if scope["type"] == "websocket":
            await receive()  # websocket.connect
            await send({"type": "websocket.close", "code": 4403})
            return
        await PlainTextResponse(NO_KEY, status_code=403)(scope, receive, send)


def token_for(root: Path) -> str:
    return hashlib.sha1(str(Path(root).resolve()).lower().encode()).hexdigest()[:12]


class Studio:
    """State shared by every request: the catalog, the mesh cache and the open sessions."""

    def __init__(self, catalog=None, meshes: MeshStore | None = None):
        self._catalog = catalog
        self._meshes = meshes
        self.sessions: dict[str, Session] = {}
        self.roots: dict[str, Path] = {}
        self.library_error: str | None = None
        # Placements made before a browser asked, keyed by (file path, text).
        self.prewarmed: dict[tuple[str, str], object] = {}
        self._lock = threading.Lock()
        # Server mode: the access key every request needs, and the one folder that holds
        # every project. None when the app serves only this computer.
        self.server_key: str | None = None
        self.projects_dir: Path | None = None
        # The token of the project given on the command line. The page at / opens it
        # instead of the start screen, except after "Close project".
        self.start_token: str | None = None

    @property
    def server_mode(self) -> bool:
        return self.server_key is not None

    def server_projects(self) -> list[dict]:
        """The projects in the projects folder, newest change first, for server mode."""
        out = []
        folder = self.projects_dir
        if folder is None or not folder.is_dir():
            return out
        for p in folder.iterdir():
            if p.is_dir() and projects.is_project(p):
                changed = (p / projects.PROJECT_FILE).stat().st_mtime
                with contextlib.suppress(OSError):
                    changed = max(changed, max(f.stat().st_mtime for f in p.iterdir()))
                out.append(
                    {"name": p.name, "path": "", "found": True, "opened": changed,
                     "token": self.add_root(p)}
                )
        out.sort(key=lambda r: -r["opened"])
        return out

    @property
    def catalog(self):
        with self._lock:
            if self._catalog is None:
                from robotbench.parts.catalog import default_catalog

                self._catalog = default_catalog()
            return self._catalog

    @property
    def meshes(self) -> MeshStore:
        cat = self.catalog
        with self._lock:
            if self._meshes is None:
                self._meshes = MeshStore(cat)
            return self._meshes

    def prewarm(self, root: Path) -> threading.Thread:
        """Place the project's robot and write its meshes in a background thread, so the
        browser's first request finds the work done."""

        def work():
            from robotbench.studio.scene import place_text

            try:
                robot = projects.open_project(root).robot
                text = robot.read_text(encoding="utf-8")
                res = place_text(text, robot, self.catalog, self.meshes)
                self.prewarmed[(str(robot), text)] = res
                self.meshes.warm({i["mesh"] for i in res.instances})
            except Exception:  # the session places it again and reports the problem
                pass

        t = threading.Thread(target=work, name="studio-prewarm", daemon=True)
        t.start()
        with contextlib.suppress(Exception):
            proj = projects.open_project(root)
            env = proj.environment()
            if env is not None:
                threading.Thread(
                    target=self._quiet_field,
                    args=(env, proj.docks()),
                    name="studio-prewarm-field",
                    daemon=True,
                ).start()
        return t

    def _quiet_field(self, folder: Path, docks: dict | None = None) -> None:
        with contextlib.suppress(Exception):
            self.field_scene(folder, docks)

    def field_scene(self, folder: Path, docks: dict | None = None) -> dict:
        from robotbench.studio import field

        return field.studio_scene(folder, self.meshes, docks)

    def library_ok(self) -> bool:
        try:
            self.catalog.library  # noqa: B018 - loading it is the check
        except FileNotFoundError as e:
            self.library_error = str(e)
            return False
        return True

    def add_root(self, root: Path) -> str:
        tok = token_for(root)
        self.roots[tok] = Path(root).resolve()
        return tok

    def session(self, token: str) -> Session:
        if token not in self.sessions:
            root = self.roots.get(token)
            if root is None:
                raise projects.ProjectError("This project isn't open in this app.")
            proj = projects.open_project(root)
            self.sessions[token] = Session(proj, self.catalog, self.meshes, self.prewarmed)
        return self.sessions[token]


def create_app(studio: Studio | None = None, project_dir: Path | None = None) -> Starlette:
    st = studio or Studio()
    if project_dir is not None:
        st.add_root(project_dir)

    async def page(request: Request) -> Response:
        html = (web_dir() / "index.html").read_text(encoding="utf-8")
        if st.server_mode:
            html = html.replace("<body>", '<body data-server="1">', 1)
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    async def mesh(request: Request) -> Response:
        key = request.path_params["key"]
        path = await asyncio.to_thread(st.meshes.path, key)
        if path is None:
            return Response(f"No part for {key}.", status_code=404)
        return FileResponse(
            path, media_type="model/gltf-binary", headers={"Cache-Control": "max-age=86400"}
        )

    async def start(request: Request) -> Response:
        ok = await asyncio.to_thread(st.library_ok)
        starters = [
            {"key": k, "label": v[0]} for k, v in projects.STARTERS.items() if k != "bioglow"
        ]
        # Season fields, each with the Advanced Driving Base on it.
        seasons = await asyncio.to_thread(projects.season_starters)
        if st.server_mode:
            return JSONResponse(
                {
                    "library": ok,
                    "library_error": None,
                    "server": True,
                    "recent": await asyncio.to_thread(st.server_projects),
                    "starters": starters,
                    "seasons": seasons,
                    "default_parent": "",
                    "opened": [],
                }
            )
        recent = projects.recent()
        for r in recent:
            if r["found"]:
                r["token"] = st.add_root(Path(r["path"]))
        return JSONResponse(
            {
                "library": ok,
                "library_error": st.library_error,
                "recent": recent,
                "starters": starters,
                "seasons": seasons,
                "default_parent": str(_default_projects()),
                "start": st.start_token if st.start_token in st.roots else None,
                "opened": [
                    {"token": t, "path": str(p)}
                    for t, p in st.roots.items()
                    if projects.is_project(p)
                ],
            }
        )

    async def new(request: Request) -> Response:
        body = await request.json()
        parent = Path(str(body.get("parent") or "")).expanduser()
        if st.server_mode:
            parent = st.projects_dir  # a client never picks a folder on the server
        try:
            if not parent.exists() and (body.get("make_parent") or st.server_mode):
                parent.mkdir(parents=True)
            proj = await asyncio.to_thread(
                projects.new_project,
                parent,
                str(body.get("name") or ""),
                str(body.get("robot") or "advanced-driving-base"),
            )
        except (projects.ProjectError, OSError) as e:
            return JSONResponse({"error": str(e)})
        return JSONResponse({"token": st.add_root(proj.root), "path": str(proj.root)})

    async def open_(request: Request) -> Response:
        if st.server_mode:
            return JSONResponse({"error": "Pick a project from the list."})
        body = await request.json()
        try:
            proj = await asyncio.to_thread(projects.open_project, str(body.get("path") or ""))
        except projects.ProjectError as e:
            return JSONResponse({"error": str(e)})
        return JSONResponse({"token": st.add_root(proj.root), "path": str(proj.root)})

    async def forget(request: Request) -> Response:
        if st.server_mode:
            return JSONResponse({"error": "The list shows every project in the projects folder."})
        body = await request.json()
        projects.forget(str(body.get("path") or ""))
        return JSONResponse({"ok": True})

    async def ws(websocket: WebSocket) -> None:
        await websocket.accept()
        token = websocket.query_params.get("p", "")
        tab = websocket.query_params.get("tab", "") or "tab"

        async def send(msg: dict) -> None:
            await websocket.send_text(json.dumps(msg, separators=(",", ":")))

        client = Client(tab, send)
        try:
            sess = await asyncio.to_thread(st.session, token)
        except (projects.ProjectError, OSError) as e:
            await client.send({"type": "error", "fatal": True, "message": str(e)})
            await websocket.close()
            return
        if sess.free_for(tab):
            await sess.attach(client)
        else:
            other = sess.foreign_lock()
            msg = "This project is open in another tab."
            if other is not None and sess.owner is None:
                msg = "This project is open in another robotbench studio window."
            await client.send({"type": "locked", "message": msg})
        try:
            while True:
                msg = json.loads(await websocket.receive_text())
                kind = msg.get("type")
                if kind == "ping":
                    await client.send({"type": "pong", "t": msg.get("t")})
                elif kind == "take_over":
                    await sess.take_over(client)
                elif kind == "released":
                    client.released.set()
                elif kind == "edit":
                    await sess.edit(client, str(msg["file"]), str(msg["text"]), msg.get("id"))
                elif kind in program_tab.MESSAGES:
                    await program_tab.handle(sess, client, msg)
                elif kind in tests_tab.MESSAGES:
                    await tests_tab.handle(sess, client, msg)
                elif kind in match_tab.MESSAGES:
                    await match_tab.handle(sess, client, msg)
                elif kind == "build" and client is sess.owner:
                    await sess.build.handle(client, msg)
                elif kind == "open_file" and client is sess.owner:
                    await sess.open_file(str(msg["file"]))
                elif client is not sess.owner and kind in ("open_file",):
                    await client.send(
                        {"type": "locked", "message": "This project is open in another tab."}
                    )
        except WebSocketDisconnect:
            pass
        finally:
            sess.detach(client)

    routes = [
        Route("/", page),
        Route("/mesh/{key}.glb", mesh),
        Route("/sheet/{name}.png", sheet_route(st)),
        Route("/api/start", start),
        Route("/api/new", new, methods=["POST"]),
        Route("/api/open", open_, methods=["POST"]),
        Route("/api/forget", forget, methods=["POST"]),
        WebSocketRoute("/ws", ws),
        *program_tab.routes(),
        *field_editor.routes(st),
        Mount("/web", _WebFiles(directory=str(web_dir())), name="web"),
    ]
    app = Starlette(routes=routes)
    app.state.studio = st
    if st.server_mode:
        app.add_middleware(AccessKey, key=st.server_key)
    return app


def server_studio(projects_dir: Path, key: str | None = None) -> Studio:
    """A Studio for server mode: projects only from ``projects_dir``, and an access key."""
    st = Studio()
    st.server_key = key or secrets.token_urlsafe(16)
    st.projects_dir = Path(projects_dir).resolve()
    return st
