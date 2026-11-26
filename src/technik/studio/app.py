"""The Starlette app behind ``technik studio``.

Routes:

    GET  /                       the page (start screen, or a project with ?p=<token>)
    GET  /web/<file>             the page's scripts and styles from technik/data/web
    GET  /mesh/<key>.glb         one part in one color, see studio.meshes
    GET  /api/start              library state, recent projects, starting robots
    POST /api/new                {name, parent, robot} -> {token} or {error}
    POST /api/open               {path} -> {token} or {error}
    POST /api/forget             {path} removes a project from the recent list
    WS   /ws?p=<token>&tab=<id>  the session, message format in docs/build/shell.md
"""

from __future__ import annotations

import asyncio
import contextlib
import hashlib
import json
import threading
from importlib import resources
from pathlib import Path

from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, HTMLResponse, JSONResponse, Response
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles
from starlette.websockets import WebSocket, WebSocketDisconnect

from technik.studio import program_tab, tests_tab
from technik.studio import project as projects
from technik.studio.meshes import MeshStore
from technik.studio.session import Client, Session
from technik.studio.sheets import sheet_route


class _WebFiles(StaticFiles):
    """The page's own files, checked with the server on every load so an update shows."""

    def file_response(self, *args, **kwargs) -> Response:
        resp = super().file_response(*args, **kwargs)
        resp.headers["Cache-Control"] = "no-cache"
        return resp


def web_dir() -> Path:
    return Path(str(resources.files("technik.data").joinpath("web")))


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

    @property
    def catalog(self):
        with self._lock:
            if self._catalog is None:
                from technik.parts.catalog import default_catalog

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
            from technik.studio.scene import place_text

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
        from technik.studio import field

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
        recent = projects.recent()
        for r in recent:
            if r["found"]:
                r["token"] = st.add_root(Path(r["path"]))
        return JSONResponse(
            {
                "library": ok,
                "library_error": st.library_error,
                "recent": recent,
                "starters": [{"key": k, "label": v[0]} for k, v in projects.STARTERS.items()],
                "default_parent": str(Path.home() / "Documents" / "technik" / "projects"),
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
        try:
            if not parent.exists() and body.get("make_parent"):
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
        body = await request.json()
        try:
            proj = await asyncio.to_thread(projects.open_project, str(body.get("path") or ""))
        except projects.ProjectError as e:
            return JSONResponse({"error": str(e)})
        return JSONResponse({"token": st.add_root(proj.root), "path": str(proj.root)})

    async def forget(request: Request) -> Response:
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
                msg = "This project is open in another technik studio window."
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
        Mount("/web", _WebFiles(directory=str(web_dir())), name="web"),
    ]
    app = Starlette(routes=routes)
    app.state.studio = st
    return app
