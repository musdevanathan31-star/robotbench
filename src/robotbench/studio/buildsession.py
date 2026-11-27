"""The Build tab's side of a session: builder actions, checks, describe, ports and Try.

The page sends ``{"type": "build", "op": ...}`` messages. Message format: docs/build/builder.md.
A builder action edits the file's text on the server, writes the file, sends the new text
to the page and hands the placement it already made to the session's placement loop, so the
model isn't placed twice.
"""

from __future__ import annotations

import asyncio
import contextlib
import os
import re
import threading
from pathlib import Path

from robotbench.studio import buildinfo, tdltext
from robotbench.studio.builder import Builder
from robotbench.studio.scene import place_text

ACTIONS = {
    "add_first", "connect", "pin", "rotate", "flip", "spin", "fit", "set_with",
    "delete_part", "set_port", "undo", "redo", "import_model", "put_on_robot",
    "take_off_robot",
}
ROBOT_ACTIONS = {"put_on_robot", "take_off_robot"}  # attachment files only
ATTACHMENT = """tdl: 0.1
name: {name}

# An attachment, in the robot's coordinates.

parts: {{}}
"""


class Latest:
    """Runs jobs one at a time in a daemon thread. A job submitted while another runs
    replaces any job still waiting, so only the newest one runs next. ``done`` is called on
    the event loop with the result, or with the exception the job raised.

    A daemon thread, rather than the event loop's executor, so a long check doesn't hold up
    the server when it stops."""

    def __init__(self):
        self._job = None
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None

    def submit(self, fn, done) -> None:
        loop = asyncio.get_running_loop()
        with self._lock:
            self._job = (fn, done, loop)
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="studio-checks", daemon=True)
                self._thread.start()

    def _run(self) -> None:
        while True:
            with self._lock:
                job, self._job = self._job, None
                if job is None:
                    self._thread = None
                    return
            fn, done, loop = job
            try:
                result = fn()
            except Exception as e:
                result = e
            with contextlib.suppress(RuntimeError):  # the loop has closed
                loop.call_soon_threadsafe(done, result)


class BuildTools:
    def __init__(self, session):
        self.s = session
        self.builders: dict[str, Builder] = {}
        self.trying = None  # (file, TryRun)
        self._try_task: asyncio.Task | None = None
        self._palette = None
        self._tasks: set[asyncio.Task] = set()
        self._overlaps: dict[str, buildinfo.OverlapState] = {}
        self._checker = Latest()
        self._describer = Latest()
        self._shown_asm = None  # (file, seq, assembly) of the newest placement
        self._floor: tuple[str, float | None] | None = None  # (robot text, lowest point)

    def spawn(self, coro) -> asyncio.Task:
        """Run ``coro`` in the background, keeping a reference until it ends."""
        t = asyncio.create_task(coro)
        self._tasks.add(t)
        t.add_done_callback(self._tasks.discard)
        return t

    # --- builders -------------------------------------------------------------------------

    def builder(self, rel: str) -> Builder:
        b = self.builders.get(rel)
        if b is None:
            path = self.s.project.path(rel)
            cat, meshes = self.s.catalog, self.s.meshes

            def place(text: str, path: Path = path):
                return place_text(text, path, cat, meshes)

            floor = self.robot_floor if rel.startswith("attachments/") else None
            b = Builder(self.s.read(rel), place, cat, floor=floor)
            self.builders[rel] = b
        return b

    def robot_floor(self) -> float | None:
        """The robot's lowest point in glTF meters (+Y up), measured the way
        ``live.load_robot`` measures it. An attachment file is in the robot's coordinates,
        so the builder compares a new part with this to keep it above the wheels. None when
        the robot can't be placed."""
        from robotbench.studio import live

        try:
            path = self.s.project.robot
            text = Path(path).read_text(encoding="utf-8")
        except (OSError, AttributeError):
            return None
        if self._floor is not None and self._floor[0] == text:
            return self._floor[1]
        try:
            res = place_text(text, Path(path), self.s.catalog, self.s.meshes)
            low = None if res.assembly is None else live.lowest_point(res.assembly, self.s.catalog)
        except Exception:  # a robot that doesn't place gives no floor to compare with
            low = None
        self._floor = (text, low)
        return low

    def typed(self, rel: str, text: str) -> None:
        b = self.builders.get(rel)
        if b is not None:
            b.typed(text)

    def placed(self, rel: str, res) -> None:
        """A placement the session made, kept so the builder can reuse it."""
        b = self.builders.get(rel)
        if b is not None and res.assembly is not None:
            b.remember(self.s.read(rel), res)

    # --- messages -------------------------------------------------------------------------

    async def handle(self, client, msg: dict) -> None:
        op = msg.get("op")
        if op == "palette":
            await client.send({"type": "palette", "groups": await asyncio.to_thread(self.palette)})
        elif op == "part":
            info = await asyncio.to_thread(self.part_info, str(msg.get("part", "")))
            await client.send(info)
        elif op == "act":
            await self.act(client, str(msg.get("action", "")), msg.get("args") or {})
        elif op == "fits":
            b = self.builder(self.s.file)
            await client.send({"type": "fits", **await asyncio.to_thread(b.fits)})
        elif op == "describe":
            self.request_describe()
        elif op == "try":
            await self.try_motor(client, msg)
        elif op == "new_file":
            await self.new_file(client, str(msg.get("folder", "attachments")), str(msg.get("name", "")))
        elif op == "ghost":
            await self.ghost(client, str(msg.get("file", "robot.tdl.yaml")))
        elif op == "library":
            kind = str(msg.get("kind", "import"))
            await client.send({"type": "library", "kind": kind, "items": library_items(kind)})
        elif op == "import":
            await self.import_from_library(client, str(msg.get("key", "")))
        elif op == "add_attachment":
            await self.add_attachment(client, str(msg.get("key", "")))
        elif op == "field_plan":
            plan = self.field_plan(str(msg.get("file") or self.s.file), bool(msg.get("choose")))
            await client.send(plan)
        elif op == "use_at_position":
            from robotbench.studio import project as projects

            rel = str(msg.get("file") or self.s.file)
            problem = await asyncio.to_thread(self.use_at_position, rel, str(msg.get("name", "")))
            if problem:
                await client.send({"type": "field_plan", "file": rel, "position": None,
                                   "choices": [], "message": problem})
                return
            tab = getattr(self.s, "program_tab", None)
            await client.send({"type": "positions",
                               "positions": projects.read_positions(self.s.project.root),
                               "position": tab.position if tab is not None else None})
            await client.send(self.field_plan(rel))

    async def import_from_library(self, client, key: str) -> None:
        src = library_source(key)
        if src is None:
            await client.send({"type": "act_result", "ok": False,
                               "message": "That model isn't in the library."})
            return
        name = re.sub(r"\W", "_", key.split(":", 1)[1]).strip("_")
        dest = await asyncio.to_thread(copy_model, src, self.s.project.root / "library" / name)
        here = self.s.project.path(self.s.file).parent
        rel = os.path.relpath(dest, here).replace("\\", "/")
        await self.act(client, "import_model", {"path": rel, "name": name})

    async def add_attachment(self, client, key: str) -> None:
        src = library_source(key)
        if src is None:
            await client.send({"type": "act_result", "ok": False,
                               "message": "That attachment isn't in the library."})
            return
        dest = await asyncio.to_thread(copy_model, src, self.s.project.root / "attachments")
        await client.send(self.s.project_message() | {"file": self.s.file})
        await self.s.open_file(dest.relative_to(self.s.project.root).as_posix())

    def palette(self) -> list[dict]:
        if self._palette is None:
            self._palette = buildinfo.palette(self.s.catalog)
        return self._palette

    def part_info(self, name: str) -> dict:
        from robotbench.export.gltf import gltf_matrix
        from robotbench.ldraw.colors import ColorTable, lookup

        try:
            part = self.s.catalog.get(name)
        except KeyError:
            return {"type": "part_info", "part": name, "error": f"There's no part '{name}'."}
        table = ColorTable(self.s.catalog.library.ldconfig)
        main = lookup(table, part.color or "light-bluish-gray") or 71
        bodies = []
        for body in part.bodies:
            color = lookup(table, body.color) if body.color is not None else main
            m = gltf_matrix(body.matrix)
            bodies.append(
                {
                    "mesh": self.s.meshes.register(body.ldraw, color or main),
                    "m": [round(float(v), 6) for v in m.T.ravel()],
                }
            )
        return {
            "type": "part_info",
            "part": name,
            "title": part.title,
            "kind": part.kind,
            "bodies": bodies,
            "connectors": buildinfo.part_connectors(part),
        }

    async def act(self, client, action: str, args: dict) -> None:
        rel = self.s.file
        if client is not self.s.owner:
            await client.send({"type": "act_result", "ok": False,
                               "message": "This project is open in another tab."})
            return
        if action not in ACTIONS:
            await client.send({"type": "act_result", "ok": False,
                               "message": f"Unknown action '{action}'."})
            return
        if action in ROBOT_ACTIONS and not rel.startswith("attachments/"):
            await client.send({"type": "act_result", "action": action, "ok": False,
                               "message": "Open an attachment to put it on the robot."})
            return
        b = self.builder(rel)
        disk = self.s.read(rel)
        if disk != b.text:
            b.typed(disk)
        fn = getattr(b, action)
        kwargs = _args(action, args)
        tmp = None
        if action == "put_on_robot":
            kwargs["mounted"], tmp = self.mounted_placer(rel)
        try:
            out = await asyncio.to_thread(fn, **kwargs)
        except TypeError as e:
            await client.send({"type": "act_result", "action": action, "ok": False,
                               "message": f"Bad request: {e}"})
            return
        except Exception as e:  # a bug in an action must not stop the session
            await client.send({"type": "act_result", "action": action, "ok": False,
                               "message": f"That didn't work: {e}"})
            return
        finally:
            if tmp is not None:
                with contextlib.suppress(OSError):
                    tmp.unlink()
        if out.changed:
            ok = await self.write(client, rel, out.text)
            if not ok:
                return
            if out.placement is not None:
                path = self.s.project.path(rel)
                self.s.prewarmed[(str(path), out.text)] = out.placement
            self.s.request_placement()
        await client.send(
            {
                "type": "act_result",
                "action": action,
                "ok": out.ok,
                "message": out.message,
                "diagnostic": out.diagnostic,
                "confirm": out.confirm,
                "part": out.part,
                "history": {"undo": b.can_undo(), "redo": b.can_redo()},
                "fits": _quick_fits(b),
                "join": b.last is not None and bool({"join", "stack"} & set(b.last.stmt)),
            }
        )
        if out.changed and b.last is not None and b.last.axes and b.last.fits is None:
            self.spawn(self._send_fits(client, b))

    def mounted_placer(self, rel: str):
        """A function that places the robot with the attachment ``rel`` mounted, from the
        attachment's text and mount statements (``Builder.put_on_robot``), and the scratch
        file it writes the text to. The scratch file sits next to the attachment, so the
        attachment's own imports resolve, and its name doesn't end in .tdl.yaml, so the
        project doesn't list it."""
        from robotbench.studio import live

        robot = self.s.project.robot
        root = self.s.project.root
        path = self.s.project.path(rel)
        tmp = path.with_name(f".{path.name}.mounting")
        cat, meshes = self.s.catalog, self.s.meshes
        cache: dict[str, object] = {}

        def mounted(text: str, statements: list[str]):
            body = tdltext.set_mount(text, [])
            if not tmp.exists() or tmp.read_text(encoding="utf-8") != body:
                tmp.write_text(body, encoding="utf-8")
            full = live.fit_text(robot, ((str(tmp), tuple(statements)),), root)
            key = body + "\0" + full
            if key not in cache:
                cache[key] = place_text(full, robot, cat, meshes)
            return cache[key]

        return mounted, tmp

    async def _send_fits(self, client, b: Builder) -> None:
        with contextlib.suppress(Exception):
            info = await asyncio.to_thread(b.fits)
            await client.send({"type": "fits", **info})

    async def write(self, client, rel: str, text: str) -> bool:
        try:
            path = self.s.project.path(rel)
            tmp = path.with_name(path.name + ".saving")
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, path)
        except OSError as e:
            await client.send({"type": "act_result", "ok": False, "message": f"Not saved: {e}"})
            return False
        self.s.texts[rel] = text
        await client.send({"type": "text", "file": rel, "text": text})
        return True

    # --- after each placement ---------------------------------------------------------------

    async def after_place(self, rel: str, res, seq: int = 0) -> None:
        """Send the connectors, checks, describe summary and ports of a new placement.
        ``seq`` is the placement's number, so the page can drop answers that come late."""
        asm = res.assembly
        if asm is None or self.s.owner is None:
            return
        self.placed(rel, res)
        if self.trying is not None and self.trying[0] == rel:
            self.trying = None
        try:
            info = await asyncio.to_thread(self._info, rel, asm)
        except Exception as e:  # a bug here must not stop the session
            info = {"error": f"Checks failed: {e}"}
        await self.s._to_owner({"type": "build_info", "file": rel, "seq": seq, **info})
        # Validation beyond placement and the overlap check take seconds on a large robot,
        # so they run in a background thread and only the newest placement is checked.
        state = self._overlaps.setdefault(rel, buildinfo.OverlapState())
        self._checker.submit(
            lambda: buildinfo.checks(asm, state),
            lambda rows: self._send_later({"type": "build_checks", "file": rel, "seq": seq,
                                           "checks": rows}),
        )
        self._shown_asm = (rel, seq, asm)

    def _send_later(self, msg: dict) -> None:
        if isinstance(msg.get("checks"), Exception) or isinstance(msg.get("describe"), Exception):
            err = msg.get("checks") or msg.get("describe")
            msg = {**msg, "checks": None, "describe": None, "error": f"Checks failed: {err}"}
        self.spawn(self.s._to_owner(msg))

    def request_describe(self) -> None:
        if self._shown_asm is None:
            return
        rel, seq, asm = self._shown_asm
        self._describer.submit(
            lambda: buildinfo.describe(asm),
            lambda d: self._send_later({"type": "build_describe", "file": rel, "seq": seq,
                                        "describe": d}),
        )

    def _info(self, rel: str, asm) -> dict:
        b = self.builder(rel)
        checks = buildinfo.placement_rows(asm)
        devices = b.devices()
        labels = buildinfo.device_names(asm)
        for d in devices:
            d["label"] = labels.get(d["id"]) or buildinfo.short_label(d["part"]).lower()
        motors = [d for d in devices if d["kind"] == "motor"]
        problems = []
        if len(motors) > 4:
            problems.append(f"The model has {len(motors)} motors. A match allows 4.")
        return {
            "connectors": buildinfo.free_connectors(asm),
            "checks": checks,
            "devices": devices,
            "device_problems": problems,
            "history": {"undo": b.can_undo(), "redo": b.can_redo()},
            "fits": _quick_fits(b),
            "empty": not asm.instances,
            "mounted": bool(tdltext.mount_statements(b.text)),
            "used": sorted({i.part.name for i in asm.instances.values() if not i.auto}),
            "names": {i.id: buildinfo.part_name(i) for i in asm.instances.values()},
        }

    # --- Try --------------------------------------------------------------------------------

    async def try_motor(self, client, msg: dict) -> None:
        """Try a motor. With an attachment open, the run is the robot with the attachment
        mounted (``attachment_run``), its moved parts go out as ``try_pose`` rather than
        ``pose``, and every stop sends ``try_wobble``. Extra commands for that: ``open``
        (send ``try_scene``), ``to`` (``angle``), ``start``, ``sweep`` and ``tip`` (``id``
        and ``point``, glTF meters)."""
        from robotbench.studio.trymotor import TryRun

        cmd = str(msg.get("cmd", ""))
        motor = str(msg.get("motor", ""))
        rel = self.s.file
        if self._try_task is not None and not self._try_task.done():
            self._try_task.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await self._try_task
        if cmd == "stop":
            await client.send({"type": "try_state", "running": None})
            return
        attach = rel.startswith("attachments/")
        if attach:
            run = await self.attachment_run(client, rel, resend=cmd == "open")
            if run is None:
                return
        else:
            shown = self.s.shown
            if shown is None or shown.assembly is None:
                await client.send({"type": "try_state", "running": None,
                                   "message": "Place the model first."})
                return
            if (self.trying is None or self.trying[0] != rel
                    or self.trying[1].asm is not shown.assembly):
                run = await asyncio.to_thread(TryRun, shown.assembly)
                self.trying = (rel, run)
            run = self.trying[1]
        pose = "try_pose" if attach else "pose"
        if cmd == "open":
            if not attach:
                await client.send({"type": "try_state", "running": None, "angles": run.angle})
            return
        if cmd in ("reset", "start"):
            moved = await asyncio.to_thread(run.reset)
            await client.send({"type": pose, "m": moved})
            await client.send({"type": "try_state", "running": None, "angles": run.angle})
            if attach:
                await self.send_wobble(client, run, motor)
            return
        if cmd == "tip":
            ok = await asyncio.to_thread(run.set_tip, str(msg.get("id", "")),
                                         msg.get("point") or [0, 0, 0])
            if not ok:
                await client.send({"type": "try_state", "running": None,
                                   "message": "Click a part of the attachment that the "
                                   "motor moves."})
                return
            await self.send_wobble(client, run, motor)
            return
        if motor not in run.motor_ids:
            await client.send({"type": "try_state", "running": None,
                               "message": "That isn't a motor in this model."})
            return
        if not await asyncio.to_thread(run.can_turn, motor):
            await client.send({"type": "try_state", "running": None, "locked": motor,
                               "message": f"{_motor_words(self, motor)} can't turn. Something "
                               "in the mechanism stops it."})
            return
        speed = float(msg.get("speed") or 180)
        if cmd == "to":
            try:
                target = float(msg.get("angle", 0))
            except (TypeError, ValueError):
                target = 0.0
            moves = [target - run.angle.get(motor, 0.0)]
            speed = max(speed, 360.0)
        elif cmd == "sweep":
            moves = [90.0, -90.0]
        else:
            moves = [{"+90": 90.0, "-90": -90.0, "run": None, "back": None}.get(cmd, 90.0)]
        if cmd == "back":
            speed = -abs(speed)
        self._try_task = asyncio.create_task(
            self._stream(client, run, motor, moves, speed, pose, attach))

    async def _stream(self, client, run, motor, moves, speed, pose="pose", wobble=False) -> None:
        loop = asyncio.get_running_loop()
        await client.send({"type": "try_state", "running": motor})
        try:
            for degrees in moves:
                if degrees is not None and abs(degrees) < 1e-6:
                    continue
                frames = run.frames(motor, degrees, speed)
                t0 = loop.time()
                k = 0
                while True:
                    moved = await asyncio.to_thread(next, frames, None)
                    if moved is None:
                        break
                    k += 1
                    await client.send({"type": pose, "m": moved})
                    wait = t0 + k / 30 - loop.time()
                    if wait > 0:
                        await asyncio.sleep(wait)
        finally:
            await client.send({"type": "try_state", "running": None, "angles": run.angle})
            if wobble:
                with contextlib.suppress(Exception):
                    await self.send_wobble(client, run, motor)

    async def send_wobble(self, client, run, motor: str) -> None:
        """``try_wobble``: how far the attachment's tip can move with the motor still."""
        from robotbench.studio.trymotor import wobble_words

        if motor not in run.motor_ids:
            motor = run.motor_ids[0] if run.motor_ids else ""
        if not motor:
            return
        w = await asyncio.to_thread(run.wobble, motor)
        if w is None:
            return
        text, hint = wobble_words(w["mm"], w["gears"])
        note = ""
        if w["gears"] and w["scale"] != 1:
            note = f"The see-through arms show the wobble {w['scale']} times bigger."
        await client.send({"type": "try_wobble", "file": self.s.file, "motor": motor,
                           "mm": round(w["mm"], 2), "gears": w["gears"], "text": text,
                           "hint": hint, "note": note, "tip": w["tip"], "lo": w["lo"],
                           "hi": w["hi"]})

    async def attachment_run(self, client, rel: str, resend: bool = False):
        """The TryRun of the robot with the attachment ``rel`` mounted, built on first use.
        Sends ``try_scene`` (the parts to draw and the motors to offer) when it's new or
        ``resend`` is set. None, after a message to the page, when it can't be built."""
        key = await asyncio.to_thread(self._attachment_key, rel)
        cur = self.trying
        if cur is not None and cur[0] == rel and getattr(cur[1], "key", None) == key:
            run = cur[1]
            if resend:
                await asyncio.to_thread(run.reset)
                run._sent = {}
                await client.send(run.scene)
                await self.send_wobble(client, run, "")
            return run
        await client.send({"type": "try_state", "running": None,
                           "message": "Putting the attachment on the robot."})
        try:
            run = await asyncio.to_thread(self._load_attachment_run, rel)
        except Exception as e:  # a bug or a model that doesn't place must not stop the session
            await client.send({"type": "try_scene", "file": rel, "instances": [],
                               "motors": [], "message": f"The robot with this attachment "
                               f"can't be put together: {e}"})
            return None
        if isinstance(run, str):
            await client.send({"type": "try_scene", "file": rel, "instances": [],
                               "motors": [], "message": run})
            return None
        run.key = key
        self.trying = (rel, run)
        await client.send(run.scene)
        await self.send_wobble(client, run, "")
        return run

    def _attachment_mounts(self, rel: str) -> tuple:
        """The start position's mount statements for the attachment, from the position
        "Try it on the field" would use. The file's own mount wins over these in
        ``live.fit_text``."""
        from robotbench.studio import project as projects

        plan = self.field_plan(rel)
        for p in projects.read_positions(self.s.project.root):
            if p["name"] != plan.get("position"):
                continue
            for a in p.get("attachments") or []:
                if isinstance(a, dict) and a.get("file") == rel:
                    return tuple(str(s) for s in a.get("mount") or ())
        return ()

    def _attachment_key(self, rel: str) -> tuple:
        texts = []
        for p in (self.s.project.path(rel), self.s.project.robot):
            try:
                texts.append(p.read_text(encoding="utf-8"))
            except OSError:
                texts.append("")
        return (rel, *texts, self._attachment_mounts(rel))

    def _load_attachment_run(self, rel: str):
        """(Runs in a worker thread.) The TryRun for ``rel`` on the robot, with ``scene``
        set, or a message for the student."""
        from robotbench.studio import live
        from robotbench.studio.trymotor import TryRun

        mounts = self._attachment_mounts(rel)
        if not mounts and not tdltext.mount_statements(self.s.read(rel)):
            return ("Put the attachment on the robot first. Press Put on robot, or click "
                    "More, then Use it at a start position.")
        robot, root = self.s.project.robot, self.s.project.root
        cat, meshes = self.s.catalog, self.s.meshes
        rob = live.load_robot(robot, cat, meshes, ((rel, mounts),), root)
        run = TryRun(rob.asm, rob.mech, "att1/")
        alone = live.load_robot(robot, cat, meshes)
        names = buildinfo.device_names(alone.asm)
        doc = alone.asm.document
        elec = (doc.electronics if doc else None) or {}
        ports = {str(v): str(k) for k, v in (elec.get("ports") or {}).items()}
        motors = [{"id": m, "kind": "motor", "label": names.get(m) or "motor",
                   "port": ports.get(m)} for m in run.motor_ids]
        motors.sort(key=lambda d: (d["port"] or "Z", d["label"]))
        message = "" if motors else "No robot motor turns this attachment."
        run.scene = {
            "type": "try_scene",
            "file": rel,
            "instances": [{"id": i["id"], "mesh": i["mesh"], "m": i["m"],
                           "att": i["id"].startswith("att1/")} for i in rob.instances],
            "motors": motors,
            "message": message,
        }
        return run

    # --- files ----------------------------------------------------------------------------

    async def new_file(self, client, folder: str, name: str) -> None:
        if folder not in ("attachments", "pieces"):
            folder = "attachments"
        clean = re.sub(r"[^\w -]", "", name).strip()
        if not clean:
            await client.send({"type": "act_result", "ok": False, "message": "Type a name."})
            return
        stem = re.sub(r"\s+", "-", clean.lower())
        rel = f"{folder}/{stem}.tdl.yaml"
        path = self.s.project.path(rel)
        n = 2
        while path.exists():
            rel = f"{folder}/{stem}-{n}.tdl.yaml"
            path = self.s.project.path(rel)
            n += 1
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(ATTACHMENT.format(name=clean), encoding="utf-8")
        await client.send(self.s.project_message() | {"file": self.s.file})
        await self.s.open_file(rel)

    async def ghost(self, client, rel: str) -> None:
        """The robot drawn lighter behind an attachment, and the robot's holes and pegs an
        attachment can hook onto."""
        try:
            path = self.s.project.path(rel)
            text = self.s.read(rel)
        except Exception as e:
            await client.send({"type": "ghost", "instances": [], "message": str(e)})
            return
        # Behind a lift arm that goes on the red front pins by their back ends, the robot
        # has those pins pushed in, the way the runs mount it (``live.pushed_through``).
        att = str(self.s.file or "")
        if att and att != rel and path == Path(self.s.project.robot).resolve():
            from robotbench.studio import live

            with contextlib.suppress(Exception):
                own = tdltext.mount_statements(self.s.read(att))
                mounts = own or await asyncio.to_thread(self._attachment_mounts, att)
                text = live.pushed_through(text, mounts)
        res = await asyncio.to_thread(place_text, text, path, self.s.catalog, self.s.meshes)
        conns = []
        if res.assembly is not None:
            conns = await asyncio.to_thread(buildinfo.free_connectors, res.assembly, True)
        await client.send({"type": "ghost", "file": rel, "instances": res.instances,
                           "connectors": conns})

    # --- trying an attachment on the field --------------------------------------------------

    def field_plan(self, rel: str, choose: bool = False) -> dict:
        """The start position "Try it on the field" runs from, for the file ``rel``.

        For the robot, the Program tab's start position. For an attachment, that position
        when it uses the attachment, else the first position that does. When none does, or
        with ``choose`` (More > Use at a start position), ``position`` is None and
        ``choices`` lists the positions the student can pick, each with the attachments it
        uses now."""
        from robotbench.studio import project as projects

        rows = projects.read_positions(self.s.project.root)
        tab = getattr(self.s, "program_tab", None)
        current = tab.position if tab is not None else None
        if current is None:
            current = ((self.s.project.settings or {}).get("last") or {}).get("start_position")
        by = {p["name"]: p for p in rows}
        out = {"type": "field_plan", "file": rel, "position": None, "program": None,
               "choices": []}
        if not rel.startswith("attachments/"):
            if current in by:
                out["position"] = current
                out["program"] = by[current].get("program")
            return out
        using = [p for p in rows if rel in _files_of(p)]
        pick = by.get(current) if current in by and by[current] in using else None
        pick = pick or (using[0] if using else None)
        out["choose"] = choose
        if pick is not None and not choose:
            out["position"] = pick["name"]
            out["program"] = pick.get("program")
            return out
        root = self.s.project.root
        for p in rows:
            names = [_attachment_label(f, root) for f in _files_of(p)]
            out["choices"].append({"name": p["name"], "uses": names,
                                   "current": p["name"] == current,
                                   "has": rel in _files_of(p)})
        return out

    def use_at_position(self, rel: str, name: str) -> str | None:
        """Make the start position ``name`` use the attachment ``rel`` in place of the
        attachments it had. Returns a message for the student on a problem."""
        from robotbench.studio import project as projects

        if not rel.startswith("attachments/"):
            return "Open an attachment first."
        root = self.s.project.root
        rows = projects.read_positions(root)
        pos = next((p for p in rows if p["name"] == name), None)
        if pos is None:
            return f"There's no start position called {name}."
        pos["attachments"] = [{"file": rel}]
        projects.write_positions(root, rows)
        return None


def library_items(kind: str) -> list[dict]:
    """Models the toolbar's Import offers, or attachments "Add from library" offers."""
    from robotbench.studio import project as projects

    out = []
    if kind == "attachment":
        folder = projects.examples_dir() / "fll" / "bioglow"
        for p in sorted(folder.glob("*.tdl.yaml")):
            out.append({"key": f"bioglow:{p.name}", "label": _model_name(p) or p.name})
        return out
    for key, (label, folder, main) in projects.STARTERS.items():
        if folder is not None:
            out.append({"key": f"starter:{key}", "label": label})
    return out


def library_source(key: str) -> Path | None:
    from robotbench.studio import project as projects

    kind, _, name = key.partition(":")
    if kind == "starter" and name in projects.STARTERS:
        _label, folder, main = projects.STARTERS[name]
        if folder is None:
            return None
        p = projects.examples_dir() / folder / main
    elif kind == "bioglow" and re.match(r"^[\w.-]+\.tdl\.yaml$", name):
        p = projects.examples_dir() / "fll" / "bioglow" / name
    else:
        return None
    return p if p.exists() else None


def copy_model(src: Path, dest_dir: Path) -> Path:
    """Copy a TDL file and every file it imports into ``dest_dir``, keeping their relative
    paths. Files already there are left as they are. Returns the copy of ``src``."""
    import shutil

    from robotbench.studio.project import _imports

    dest_dir.mkdir(parents=True, exist_ok=True)
    todo = [(src, dest_dir / src.name)]
    seen = set()
    while todo:
        s, d = todo.pop()
        if s in seen:
            continue
        seen.add(s)
        if not d.exists():
            d.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(s, d)
        for rel in _imports(s.read_text(encoding="utf-8")).values():
            todo.append(((s.parent / rel).resolve(), (d.parent / rel)))
    return dest_dir / src.name


def _files_of(pos: dict) -> list[str]:
    out = []
    for a in pos.get("attachments") or []:
        f = a.get("file") if isinstance(a, dict) else a
        if f:
            out.append(str(f))
    return out


def _attachment_label(rel: str, root: Path) -> str:
    """The attachment's name: from its file's ``name:``, else 'm01 drone survey' from
    'attachments/m01-drone-survey.tdl.yaml'."""
    with contextlib.suppress(OSError):
        name = _model_name(root / rel)
        if name:
            return name
    return Path(rel).name.removesuffix(".tdl.yaml").replace("-", " ")


def _model_name(path: Path) -> str:
    for line in path.read_text(encoding="utf-8").splitlines()[:5]:
        if line.startswith("name:"):
            return line[5:].strip()
    return ""


def _args(action: str, args: dict) -> dict:
    allowed = {
        "add_first": ("part", "pid", "color"),
        "connect": ("part", "conn", "target", "pid", "color", "at"),
        "pin": ("holes", "with_", "pid"),
        "fit": ("step",),
        "set_with": ("part",),
        "delete_part": ("pid", "confirm"),
        "set_port": ("letter", "device"),
        "import_model": ("path", "name"),
        "put_on_robot": ("conn", "target", "part", "color"),
    }.get(action, ())
    return {k: v for k, v in args.items() if k in allowed}


def _quick_fits(b: Builder) -> dict:
    """The fit count if it's known already, without placing anything."""
    last = b.last
    if last is None or not last.axes:
        return {"n": 0, "of": 0, "axes": []}
    if last.alts or last.fits is not None:
        return b.fits()
    return {"n": 1, "of": None, "axes": list(last.axes)}


def _motor_words(tools: BuildTools, motor: str) -> str:
    b = tools.builder(tools.s.file)
    for d in b.devices():
        if d["id"] == motor and d["port"]:
            return f"The motor on port {d['port']}"
    name = buildinfo.device_names(b.placed().assembly).get(motor)
    return f"The {name}" if name else "That motor"
