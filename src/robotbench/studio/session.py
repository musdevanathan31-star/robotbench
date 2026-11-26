"""One session per open project: its files, the last placement, and the tab that holds it.

A project opens in one browser tab at a time. The tab that holds the session is the owner.
Another tab that connects gets a "locked" message and can ask to take over. The server then
asks the owner to send its unsaved edits and let go, and gives the session to the new tab
when the owner confirms, closes, or doesn't answer within ``RELEASE_TIMEOUT`` seconds.

The owner's tab id is also written to ``.studio-lock.json`` in the project folder, with the
server's process id, so a second ``robotbench studio`` on the same project can tell the
student where the project is open.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import os
import time
from pathlib import Path

from robotbench.studio.buildsession import BuildTools
from robotbench.studio.meshes import MeshStore
from robotbench.studio.project import Project, ProjectError
from robotbench.studio.scene import Placement, place_text

LOCK_FILE = ".studio-lock.json"
RELEASE_TIMEOUT = 3.0


def _pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    if os.name == "nt":
        import ctypes

        kernel = ctypes.windll.kernel32
        handle = kernel.OpenProcess(0x1000, False, pid)  # PROCESS_QUERY_LIMITED_INFORMATION
        if not handle:
            return False
        code = ctypes.c_ulong()
        kernel.GetExitCodeProcess(handle, ctypes.byref(code))
        kernel.CloseHandle(handle)
        return code.value == 259  # STILL_ACTIVE
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


class Client:
    """One browser tab's connection. ``send`` takes a dict and sends it as JSON."""

    def __init__(self, tab: str, send):
        self.tab = tab
        self._send = send
        self.released = asyncio.Event()

    async def send(self, msg: dict) -> None:
        with contextlib.suppress(Exception):
            await self._send(msg)


class Session:
    def __init__(self, project: Project, catalog, meshes: MeshStore, prewarmed: dict | None = None):
        self.project = project
        self.catalog = catalog
        self.meshes = meshes
        self.prewarmed = prewarmed if prewarmed is not None else {}
        self.owner: Client | None = None
        self.file = "robot.tdl.yaml"
        self.texts: dict[str, str] = {}
        self.shown: Placement | None = None  # what the owner's 3D view shows
        self.last_good: dict[str, Placement] = {}
        self.seq = 0
        self._dirty = asyncio.Event()
        self._worker: asyncio.Task | None = None
        self._takeover: asyncio.Lock = asyncio.Lock()
        self.build = BuildTools(self)

    # --- lock -------------------------------------------------------------------------

    @property
    def lock_path(self) -> Path:
        return self.project.root / LOCK_FILE

    def foreign_lock(self) -> dict | None:
        """The lock of another running studio server on this project, if there is one."""
        try:
            data = json.loads(self.lock_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        pid = int(data.get("pid", 0))
        if pid == os.getpid() or not _pid_alive(pid):
            return None
        return data

    def _write_lock(self, tab: str) -> None:
        data = {"pid": os.getpid(), "tab": tab, "time": time.time()}
        with contextlib.suppress(OSError):
            self.lock_path.write_text(json.dumps(data), encoding="utf-8")

    def _clear_lock(self) -> None:
        with contextlib.suppress(OSError):
            data = json.loads(self.lock_path.read_text(encoding="utf-8"))
            if int(data.get("pid", 0)) == os.getpid():
                self.lock_path.unlink()

    # --- owners -----------------------------------------------------------------------

    def free_for(self, tab: str) -> bool:
        if self.owner is not None and self.owner.tab != tab:
            return False
        return self.foreign_lock() is None

    async def attach(self, client: Client) -> None:
        old = self.owner
        self.owner = client
        self._write_lock(client.tab)
        if old is not None and old is not client:
            await old.send({"type": "released", "message": "This project is open in another tab."})
        await client.send(self.project_message())
        await self.open_file(self.file)

    async def take_over(self, client: Client) -> None:
        """Ask the owner to send its unsaved edits and let go, then attach ``client``."""
        async with self._takeover:
            old = self.owner
            if old is not None and old is not client:
                old.released.clear()
                await old.send({"type": "release"})
                with contextlib.suppress(TimeoutError):
                    await asyncio.wait_for(old.released.wait(), RELEASE_TIMEOUT)
            await self.attach(client)

    def detach(self, client: Client) -> None:
        client.released.set()
        if self.owner is client:
            self.owner = None
            self._clear_lock()

    def project_message(self) -> dict:
        return {
            "type": "project",
            "name": self.project.name,
            "root": str(self.project.root),
            "files": self.project.model_files(),
            "file": self.file,
        }

    # --- files and edits ----------------------------------------------------------------

    def read(self, rel: str) -> str:
        if rel not in self.texts:
            self.texts[rel] = self.project.path(rel).read_text(encoding="utf-8")
        return self.texts[rel]

    async def open_file(self, rel: str) -> None:
        try:
            text = self.read(rel)
        except (OSError, ProjectError) as e:
            await self._to_owner({"type": "error", "message": f"Can't open {rel}: {e}"})
            return
        self.file = rel
        self.shown = None
        await self._to_owner({"type": "file", "file": rel, "text": text})
        self.request_placement()

    async def edit(self, client: Client, rel: str, text: str, edit_id) -> None:
        if client is not self.owner:
            await client.send(
                {
                    "type": "save_failed",
                    "file": rel,
                    "id": edit_id,
                    "message": "This project is open in another tab.",
                }
            )
            return
        try:
            path = self.project.path(rel)
            tmp = path.with_name(path.name + ".saving")
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, path)
        except (OSError, ProjectError) as e:
            await client.send(
                {"type": "save_failed", "file": rel, "id": edit_id, "message": str(e)}
            )
            return
        self.texts[rel] = text
        self.build.typed(rel, text)
        await client.send({"type": "saved", "file": rel, "id": edit_id})
        # Any model file can be imported by the one on screen, so every saved edit places
        # the file on screen again.
        self.request_placement()

    # --- placement ----------------------------------------------------------------------

    def request_placement(self) -> None:
        self._dirty.set()
        if self._worker is None or self._worker.done():
            self._worker = asyncio.create_task(self._place_loop())

    async def _place_loop(self) -> None:
        # Edits that arrive while a placement runs are placed together once it finishes.
        while self._dirty.is_set():
            self._dirty.clear()
            rel = self.file
            await self._to_owner({"type": "placing", "file": rel})
            try:
                text = self.read(rel)
                path = self.project.path(rel)
                res = self.prewarmed.pop((str(path), text), None)
                if res is None:
                    res = await asyncio.to_thread(place_text, text, path, self.catalog, self.meshes)
            except Exception as e:  # a bug in placement must not stop the session
                await self._to_owner({"type": "error", "message": f"Placement failed: {e}"})
                continue
            if rel != self.file:
                continue
            await self._publish(rel, res)
            self.build.spawn(self.build.after_place(rel, res, self.seq))

    async def _publish(self, rel: str, res: Placement) -> None:
        self.seq += 1
        info = {
            "file": rel,
            "seq": self.seq,
            "name": res.name,
            "diagnostics": res.diagnostics,
            "errors": res.errors,
            "warnings": res.warnings,
            "parts": res.parts,
            "seconds": round(res.seconds, 3),
        }
        good = self.last_good.get(rel)
        if not res.ok and good is not None:
            line = next((d.get("line") for d in res.diagnostics if d.get("line")), None)
            msg = "Showing the last model that placed."
            if line:
                msg += f" Fix line {line} to update."
            await self._to_owner({"type": "diagnostics", "kept_last": True, "message": msg, **info})
            return
        if res.ok:
            self.last_good[rel] = res
        old = self.shown
        self.shown = res
        if old is not None and old.layout() == res.layout():
            before = old.matrices()
            moved = {k: v for k, v in res.matrices().items() if before.get(k) != v}
            await self._to_owner({"type": "transforms", "m": moved, **info})
        else:
            await self._to_owner({"type": "scene", "instances": res.instances, **info})

    async def _to_owner(self, msg: dict) -> None:
        if self.owner is not None:
            await self.owner.send(msg)
