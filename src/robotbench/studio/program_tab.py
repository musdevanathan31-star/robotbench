"""The Program tab on the server: program files, live runs and saved runs for one session.

``handle`` takes the WebSocket messages whose type is in ``MESSAGES``. ``routes`` adds the
HTTP routes for .llsp3 import and export, the Blockly setup and the mat image. The
message format is in docs/build/liveruns.md.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import threading
from collections import deque
from datetime import datetime
from pathlib import Path

from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, Response
from starlette.routing import Route

from robotbench.studio import field, live, placement, programs
from robotbench.studio import project as projects

MESSAGES = {
    "programs_list",
    "program_open",
    "program_new",
    "program_copy_example",
    "program_save",
    "program_rename",
    "program_python",
    "run_start",
    "run_pause",
    "run_continue",
    "run_step",
    "run_stop",
    "run_played",
    "run_speed",
    "run_button",
    "run_force",
    "run_save",
    "runs_list",
    "run_replay",
    "start_get",
    "start_set",
    "start_line",
    "start_move",
    "start_push_wall",
    "field_get",
    "positions_list",
    "position_pick",
}
KEEP_RUNS = 10
PUMP_S = 1 / 30


class ProgramTab:
    def __init__(self, sess):
        self.sess = sess
        self.run: live.LiveRun | None = None
        self.runs: deque[live.LiveRun] = deque(maxlen=KEEP_RUNS)
        self.next_run = 1
        self.start = live.Start()
        env = self.environment_path()
        self.mat = "field" if env is not None else "plain"
        # The named start position the robot is at, from positions.yaml, or None after the
        # student moves it. The one saved in project.yaml is applied once the robot loads.
        self.position: str | None = None
        last = (sess.project.settings or {}).get("last") or {}
        self._pending_position = last.get("start_position") if env is not None else None
        self._ref: tuple[tuple, field.Reference] | None = None
        self._field_mat: tuple[str, object] | None = None
        self._robot: tuple[tuple, live.Robot] | None = None
        self._pump: asyncio.Task | None = None
        self._robot_lock = asyncio.Lock()
        self._preload: asyncio.Task | None = None
        # The robot with a start position's attachments, by (files, attachments), and the
        # one FieldSim kept for the robot on the field. Building one takes about a minute
        # for BIOGLOW, so it's built ahead when a start position is picked.
        self._run_robots: dict[tuple, live.Robot] = {}
        self._field_sim: tuple[tuple, live.FieldSim] | None = None
        self._field_lock = threading.Lock()
        self._warm: asyncio.Task | None = None
        # Where the robot may stand: the field's walls and model parts, and the robot's
        # parts, kept by key. ``blocked`` is the list of messages for the start on screen.
        self._place_field: tuple[tuple, placement.Field] | None = None
        self._place_robot: tuple[tuple, placement.RobotShape] | None = None
        self.blocked: list[str] = []

    @property
    def root(self) -> Path:
        return self.sess.project.root

    async def send(self, msg: dict) -> None:
        if self.sess.owner is not None:
            await self.sess.owner.send(msg)

    # robot ---------------------------------------------------------------------------

    def _robot_key(self) -> tuple:
        files = []
        for p in sorted(self.root.rglob("*.tdl.yaml")):
            with contextlib.suppress(OSError):
                files.append((str(p), p.stat().st_mtime_ns))
        return tuple(files)

    async def robot(self) -> live.Robot:
        async with self._robot_lock:
            key = self._robot_key()
            if self._robot is None or self._robot[0] != key:
                rob = await asyncio.to_thread(
                    live.load_robot, self.sess.project.robot, self.sess.catalog, self.sess.meshes
                )
                rob.key = (key, ())
                self._robot = (key, rob)
            return self._robot[1]

    def attachments(self) -> tuple:
        """The attachments of the start position the robot is at, or none after the student
        moves the robot."""
        if self.position is None:
            return ()
        rows = projects.read_positions(self.root)
        pos = next((p for p in rows if p["name"] == self.position), None)
        return live.attachment_key((pos or {}).get("attachments"))

    async def run_robot(self, attachments: tuple) -> live.Robot:
        """The robot with these attachments mounted, for a run."""
        if not attachments:
            return await self.robot()
        async with self._robot_lock:
            key = (self._robot_key(), attachments)
            rob = self._run_robots.get(key)
            if rob is None:
                rob = await asyncio.to_thread(
                    live.load_robot,
                    self.sess.project.robot,
                    self.sess.catalog,
                    self.sess.meshes,
                    attachments,
                    self.root,
                )
                rob.key = key
                # Keep the last two, so going back and forth between positions is quick.
                while len(self._run_robots) >= 2:
                    self._run_robots.pop(next(iter(self._run_robots)))
                self._run_robots[key] = rob
            return rob

    def physics_folder(self) -> Path | None:
        """The environment folder FieldWorld reads for this project, or None."""
        env = self.environment_path()
        return field.physics_folder(env) if env is not None else None

    def field_sim(self, rob: live.Robot) -> live.FieldSim | None:
        """The FieldSim for this robot on the project's field, built now if needed. Runs
        in a worker thread. None when the project has no environment FieldWorld can read."""
        phys = self.physics_folder()
        if phys is None:
            return None
        docks = self.docks()
        key = (str(phys), json.dumps(docks, sort_keys=True))
        with self._field_lock:
            if self._field_sim is not None and self._field_sim[0] == key:
                sim = self._field_sim[1]
                if sim.robot is not rob:
                    # Other attachments: swap the robot on the built field (seconds, not
                    # the minute a new field world takes).
                    sim.use_robot(rob)
                return sim
            self._field_sim = None  # one field world at a time: each holds the whole field
            env = field.physics_environment(phys, docks)
            sim = live.FieldSim(rob, env, self.field_mat())
            sim.docks = dict(env.setup.docks) if getattr(env, "setup", None) else docks
            sim.variant = getattr(getattr(env, "setup", None), "variant", None)
            self._field_sim = (key, sim)
            return sim

    async def warm_field(self) -> None:
        """Load the robot with the start position's attachments and build its field world
        in the background, so the first run doesn't wait for it."""
        if self.physics_folder() is None or self.mat != "field":
            return
        if self._warm is not None and not self._warm.done():
            return

        async def warm():
            with contextlib.suppress(Exception):
                rob = await self.run_robot(self.attachments())
                await asyncio.to_thread(self.field_sim, rob)

        self._warm = asyncio.create_task(warm())

    async def _send_robot_info(self) -> None:
        """Load the robot ahead of the first run and tell the page what's on each port."""
        try:
            rob = await self.robot()
        except Exception as e:  # the run reports it again when the student clicks Run
            await self.send({"type": "robot_info", "error": str(e), "devices": {}})
            return
        await self.send(
            {
                "type": "robot_info",
                "devices": live.devices(rob),
                "floor_y": rob.floor_y,
                "problems": rob.problems,
            }
        )

    # messages ------------------------------------------------------------------------

    async def handle(self, msg: dict) -> None:
        kind = msg.get("type")
        fn = getattr(self, "on_" + str(kind), None)
        if fn is None:
            return
        try:
            await fn(msg)
        except programs.ProgramError as e:
            await self.send({"type": "program_error", "message": str(e)})
        except Exception as e:  # report every failure instead of dropping the message
            await self.send({"type": "program_error", "message": f"{kind} failed: {e}"})

    async def on_programs_list(self, msg: dict) -> None:
        await self.send(
            {
                "type": "programs",
                "files": programs.list_programs(self.root),
                "examples": programs.list_examples(),
            }
        )

    async def on_program_open(self, msg: dict) -> None:
        data = programs.read_program(self.root, str(msg.get("name")))
        if data["kind"] == "python":
            data["check"] = programs.check_python(data["text"], data["name"])
        await self.send({"type": "program", **data})

    async def on_program_new(self, msg: dict) -> None:
        kind = "python" if msg.get("kind") == "python" else "blocks"
        suffix = ".py" if kind == "python" else ".llsp3"
        name = programs.free_name(self.root, str(msg.get("name") or "Program"), suffix)
        if kind == "python":
            programs.write_program(self.root, name, text=programs.NEW_PYTHON)
        else:
            programs.write_program(self.root, name, workspace=_new_workspace())
        await self.on_programs_list({})
        await self.on_program_open({"name": name})

    async def on_program_copy_example(self, msg: dict) -> None:
        src = programs.examples_dir() / Path(str(msg.get("name"))).name
        if not src.exists() or not programs.kind_of(src.name):
            raise programs.ProgramError(f"There's no example called {src.name}.")
        name = programs.free_name(self.root, src.stem, src.suffix)
        dest = programs.program_path(self.root, name)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(src.read_bytes())
        await self.on_programs_list({})
        await self.on_program_open({"name": name})

    async def on_program_save(self, msg: dict) -> None:
        name = str(msg.get("name"))
        kind = programs.kind_of(name)
        try:
            if kind == "python":
                programs.write_program(self.root, name, text=str(msg.get("text") or ""))
            else:
                programs.write_program(self.root, name, workspace=msg.get("workspace") or {})
        except (OSError, programs.ProgramError) as e:
            await self.send(
                {
                    "type": "program_save_failed",
                    "name": name,
                    "id": msg.get("id"),
                    "message": str(e),
                }
            )
            return
        out = {"type": "program_saved", "name": name, "id": msg.get("id")}
        if kind == "python":
            out["check"] = programs.check_python(str(msg.get("text") or ""), name)
        await self.send(out)

    async def on_program_rename(self, msg: dict) -> None:
        old = programs.program_path(self.root, str(msg.get("name")))
        stem = Path(str(msg.get("to") or "")).stem
        new_name = programs.free_name(self.root, stem, old.suffix)
        old.rename(programs.program_path(self.root, new_name))
        await self.on_programs_list({})
        await self.on_program_open({"name": new_name})

    async def on_program_python(self, msg: dict) -> None:
        from robotbench.spike.editor import from_blockly

        text = programs.to_python(from_blockly(msg.get("workspace") or {}))
        await self.send({"type": "program_python", "text": text})

    # start position ------------------------------------------------------------------

    def _start_message(self) -> dict:
        out = {
            "type": "start_pose",
            "start": self.start.__dict__,
            "mat": self.mat,
            "position": self.position,
        }
        if self._ref is not None:
            ref = self._ref[1]
            out["ref"] = {"point": list(ref.point), "forward": ref.forward}
            out["mat_pose"] = field.mat_from_start(self.start, ref)
        out["blocked"] = list(self.blocked)
        return out

    # where the robot may stand -------------------------------------------------------

    def attachment_name(self) -> str:
        """What a message calls the attachment: the start position's name without its
        mission number, such as "The push bar" for "M01 push bar"."""
        import re

        name = re.sub(r"^M\d+\s+", "", self.position or "")
        name = re.sub(r"\s*\(.*\)$", "", name).strip()
        return f"The {name}" if name else "The attachment"

    async def placement_parts(self) -> tuple[placement.RobotShape, placement.Field] | None:
        """The robot's parts (with the start position's attachments) and the field's walls
        and model parts, or None when the robot isn't on an environment mat."""
        folder = self.environment_path()
        if folder is None or self.mat != "field" or field.environment_file(folder) is None:
            return None
        docks = self.docks()
        fkey = (str(folder), json.dumps(docks, sort_keys=True))
        if self._place_field is None or self._place_field[0] != fkey:
            catalog = self.sess.catalog

            def build():
                from robotbench.environment.load import load

                info = field.read_field(folder, docks)
                data = field.load_instances(info)
                labels = {m.id: m.name for m in load(info.physics or folder).env.models}
                return placement.field_shapes(info, data["instances"], catalog, labels)

            self._place_field = (fkey, await asyncio.to_thread(build))
        rob = await self.run_robot(self.attachments())
        if self._place_robot is None or self._place_robot[0] != rob.key:
            shape = await asyncio.to_thread(placement.RobotShape, rob, self.sess.catalog)
            self._place_robot = (rob.key, shape)
        return self._place_robot[1], self._place_field[1]

    async def check_start(self) -> list[str]:
        """Messages for every wall and mission model the robot is inside at the start on
        screen, kept in ``blocked``. A check that fails blocks nothing."""
        try:
            parts = await self.placement_parts()
        except Exception:  # no check is better than no Run button
            parts = None
        if parts is None:
            self.blocked = []
            return self.blocked
        names = {"robot": "The robot", "attachment": self.attachment_name()}
        found = placement.problems(parts[0], parts[1], self.start)
        self.blocked = [p.text(names) for p in found]
        return self.blocked

    async def on_start_move(self, msg: dict) -> None:
        """A drag step: move toward ``to`` (mat pose) and stop where the robot first
        touches a wall or a mission model."""
        p = msg.get("to") or {}
        ref = await self.reference()
        to = field.start_from_mat(
            float(p.get("x") or 0), float(p.get("y") or 0), float(p.get("heading") or 0), ref
        )
        parts = await self.placement_parts()
        if parts is not None:
            to = placement.clear_along(parts[0], parts[1], self.start, to)
        self.start = to
        self.position = None
        await self.check_start()
        await self.send({**self._start_message(), "drag": True})

    async def on_start_push_wall(self, msg: dict) -> None:
        """Square the robot to the table and push it against the nearest wall."""
        parts = await self.placement_parts()
        if parts is None:
            return
        ref = await self.reference()
        self.start, _wall = placement.push_to_wall(parts[0], parts[1], self.start, ref)
        self.position = None
        await self.check_start()
        await self.send(self._start_message())

    async def on_start_get(self, msg: dict) -> None:
        await self.send(self._start_message())
        if self._pending_position:
            name, self._pending_position = self._pending_position, None
            asyncio.create_task(self._pick_quietly(name))
        elif self.environment_path() is not None and self._ref is None:
            asyncio.create_task(self._send_ref())
        if msg.get("robot") and (self._preload is None or self._preload.done()):
            self._preload = asyncio.create_task(self._send_robot_info())
            if not self._pending_position:
                await self.warm_field()

    async def _pick_quietly(self, name: str) -> None:
        with contextlib.suppress(Exception):
            await self.on_position_pick({"name": name, "keep_last": True})

    async def _send_ref(self) -> None:
        with contextlib.suppress(Exception):
            await self.reference()
            await self.send(self._start_message())

    async def on_start_set(self, msg: dict) -> None:
        if msg.get("mat") in ("plain", "line-oval", "field"):
            self.mat = msg["mat"]
        if msg.get("mat_pose") is not None:
            p = msg["mat_pose"]
            ref = await self.reference()
            self.start = field.start_from_mat(
                float(p.get("x") or 0), float(p.get("y") or 0), float(p.get("heading") or 0), ref
            )
        else:
            self.start = live.Start.from_dict(msg.get("start"))
        self.position = None
        await self.check_start()
        await self.send(self._start_message())

    # field and named start positions ---------------------------------------------------

    async def reference(self) -> field.Reference:
        """The robot's start point and forward heading, for start positions in mat mm."""
        rob = await self.robot()
        key = self._robot[0] if self._robot else ()
        if self._ref is None or self._ref[0] != key:
            ref = await asyncio.to_thread(field.reference, rob.asm, rob.mech)
            self._ref = (key, ref)
        return self._ref[1]

    def field_mat(self):
        """The environment's mat image as a physics.world.Mat, loaded once."""
        folder = self.environment_path()
        if folder is None:
            return None
        info = field.read_field(folder, self.sess.project.docks())
        key = str(info.mat_image)
        if self._field_mat is None or self._field_mat[0] != key:
            self._field_mat = (key, field.physics_mat(info))
        return self._field_mat[1]

    async def on_field_get(self, msg: dict) -> None:
        folder = self.environment_path()
        if folder is None:
            await self.send({"type": "field_none"})
            return
        if field.environment_file(folder) is None:
            await self.send({"type": "field_error", "message": f"Environment not found: {folder}"})
            return
        await self.send({"type": "field_loading"})
        try:
            scene = await asyncio.to_thread(
                field.studio_scene, folder, self.sess.meshes, self.docks()
            )
        except Exception as e:
            await self.send({"type": "field_error", "message": f"The field can't be loaded: {e}"})
            return
        await self.send({"type": "field", **scene})

    async def on_positions_list(self, msg: dict) -> None:
        rows = projects.read_positions(self.root)
        await self.send({"type": "positions", "positions": rows, "position": self.position})

    async def on_position_pick(self, msg: dict) -> None:
        name = str(msg.get("name") or "")
        pos = next((p for p in projects.read_positions(self.root) if p["name"] == name), None)
        if pos is None:
            raise programs.ProgramError(f"There's no start position called {name}.")
        ref = await self.reference()
        self.start = field.start_from_mat(
            float(pos.get("x") or 0), float(pos.get("y") or 0), float(pos.get("heading") or 0), ref
        )
        if self.environment_path() is not None:
            self.mat = "field"
        self.position = name
        if not msg.get("keep_last"):
            proj = self.sess.project
            last = dict((proj.settings or {}).get("last") or {})
            last.update(start_position=name, area=pos.get("area"))
            proj.settings["last"] = last
            with contextlib.suppress(OSError):
                proj.save_settings()
        await self.send(self._start_message())
        await self.check_start()
        if self.blocked:
            await self.send(self._start_message())
        await self.warm_field()

    async def on_start_line(self, msg: dict) -> None:
        rob = await self.robot()
        self.start = await asyncio.to_thread(live.line_start, rob)
        self.mat = "line-oval"
        await self.on_start_get({})

    # runs ----------------------------------------------------------------------------

    async def on_run_start(self, msg: dict) -> None:
        match = getattr(self.sess, "match_tab", None)
        if match is not None and match.running:
            await self.send(
                {
                    "type": "run_refused",
                    "message": "A match is running in the Match tab. Stop it, then run here.",
                }
            )
            return
        await self.stop_run()
        name = str(msg.get("name") or "program.py")
        kind = "python" if msg.get("kind") == "python" else "blocks"
        prog = live.Program(name, kind, str(msg.get("text") or ""), msg.get("workspace"))
        if kind == "python":
            bad = programs.check_python(prog.text, name)
            if bad:
                await self.send(
                    {"type": "run_refused", "message": bad["message"], "line": bad["line"]}
                )
                return
        settings = live.Settings.from_dict(msg.get("settings"))
        if msg.get("start") is not None:
            self.start = live.Start.from_dict(msg.get("start"))
        self.mat = settings.mat
        if await self.check_start():
            await self.send(self._start_message())
            await self.send({"type": "run_refused", "message": self.blocked[0]})
            return
        run_id = self.next_run
        self.next_run += 1
        await self.send({"type": "run_preparing", "run": run_id})
        on_field = settings.mat == "field" and self.physics_folder() is not None
        try:
            if on_field and settings.physics:
                rob = await self.run_robot(self.attachments())
            else:
                rob = await self.robot()
        except Exception as e:
            await self.send({"type": "run_refused", "message": f"The robot can't be loaded: {e}"})
            return
        run = live.LiveRun(rob, prog, settings, self.start, run_id=run_id)
        if settings.mat == "field":
            try:
                run.field_mat = await asyncio.to_thread(self.field_mat)
            except Exception as e:  # the run goes ahead on a plain floor
                await self.send({"type": "program_error", "message": f"The mat can't be read: {e}"})
        if on_field and settings.physics:
            run.field_source = lambda: self.field_sim(rob)
        self.run = run
        self.runs.append(run)
        run.begin()
        self._pump = asyncio.create_task(self._pump_frames(run))

    async def _pump_frames(self, run: live.LiveRun) -> None:
        sent = 0
        announced = False
        told = ""
        while True:
            await asyncio.sleep(PUMP_S)
            if run.state == "preparing":
                if run.preparing and run.preparing != told:
                    told = run.preparing
                    await self.send(
                        {"type": "run_preparing", "run": run.run_id, "message": run.preparing}
                    )
                continue
            if not announced and (run.frames or run.state == "done"):
                await self.send(run.started_message())
                announced = True
            done = run.state == "done"
            frames = run.take_frames(sent)
            if frames or done:
                sent += len(frames)
                await self.send(
                    {
                        "type": "run_frames",
                        "run": run.run_id,
                        "frames": frames,
                        "sim_t": round(run.sim_time, 3),
                        "rate": round(run.rate(), 3),
                        "throttled": run.ctl.take_throttled(),
                        "lead": run.ctl.lead,
                    }
                )
            if done:
                await asyncio.to_thread(self._score, run)
                await self.send(run.done_message())
                return

    def docks(self) -> dict | None:
        """The project's dock choice, or the season's team choice (``field.project_docks``)."""
        return field.project_docks(self.sess.project.settings, self.environment_path())

    def environment_path(self) -> Path | None:
        """The project's environment folder from project.yaml, or None without one."""
        env = (self.sess.project.settings or {}).get("environment")
        if not env:
            return None
        p = Path(str(env)).expanduser()
        return p if p.is_absolute() else self.root / p

    def _score(self, run: live.LiveRun) -> None:
        """Score the finished run with robotbench.environment when the project has an
        environment. A scoring failure is shown in the score panel and the run still ends."""
        path = self.environment_path()
        if path is None:
            return
        from robotbench.environment.scoring import environment_folder, score_run

        if environment_folder(path) is None:
            run.score = {"error": "Environment not found"}
            return
        # The scoring reads the folder FieldWorld reads, which has the missions.
        path = self.physics_folder() or path
        try:
            run.score = score_run(path, run.world, run.hub)
        except Exception as e:
            # The first line only: a schema error lists every field and fills the panel.
            first = (str(e).strip().splitlines() or [type(e).__name__])[0][:160]
            run.score = {"error": f"Scoring failed: {first}"}
            return
        if run.score:
            run.environment = run.score.get("environment")

    async def stop_run(self) -> None:
        run = self.run
        if run is not None and run.state != "done":
            run.stop()
            for _ in range(100):
                if run.state == "done":
                    break
                await asyncio.sleep(0.05)
        if self._pump is not None:
            with contextlib.suppress(Exception):
                await asyncio.wait_for(self._pump, 2.0)

    def _current(self, msg: dict) -> live.LiveRun | None:
        run = self.run
        if run is None or (msg.get("run") is not None and msg.get("run") != run.run_id):
            return None
        return run

    async def on_run_pause(self, msg: dict) -> None:
        if run := self._current(msg):
            run.pause()

    async def on_run_continue(self, msg: dict) -> None:
        if run := self._current(msg):
            run.resume()

    async def on_run_step(self, msg: dict) -> None:
        if run := self._current(msg):
            run.step(until_block=bool(msg.get("until_block")))

    async def on_run_stop(self, msg: dict) -> None:
        if run := self._current(msg):
            t = msg.get("t")
            run.stop(float(t) if t is not None else None)

    async def on_run_played(self, msg: dict) -> None:
        if run := self._current(msg):
            run.played(float(msg.get("t") or 0))

    async def on_run_speed(self, msg: dict) -> None:
        if run := self._current(msg):
            run.set_speed(float(msg.get("speed") or 0))

    async def on_run_button(self, msg: dict) -> None:
        if run := self._current(msg):
            run.press_button(str(msg.get("button")), bool(msg.get("down")))

    async def on_run_force(self, msg: dict) -> None:
        if run := self._current(msg):
            run.press_force(str(msg.get("port")), bool(msg.get("down")))

    async def on_run_save(self, msg: dict) -> None:
        run = next((r for r in self.runs if r.run_id == msg.get("run")), None)
        if run is None or run.state != "done":
            await self.send({"type": "program_error", "message": "That run isn't finished yet."})
            return
        stamp = datetime.now().strftime("%Y-%m-%d-%H%M%S")
        stem = Path(run.program.name).stem
        folder = self.root / "runs" / f"{stamp}-{stem}"
        n = 2
        while folder.exists():
            folder = self.root / "runs" / f"{stamp}-{stem}-{n}"
            n += 1
        await asyncio.to_thread(run.save, folder)
        await self.send({"type": "run_saved", "run": run.run_id, "folder": folder.name})
        await self.on_runs_list({})

    async def on_runs_list(self, msg: dict) -> None:
        rows = []
        folder = self.root / "runs"
        if folder.is_dir():
            for d in sorted(folder.iterdir(), reverse=True):
                if (d / "trace.json").exists():
                    rows.append({"folder": d.name, "glb": (d / "run.glb").exists()})
        await self.send({"type": "runs", "saved": rows})

    async def on_run_replay(self, msg: dict) -> None:
        folder = str(msg.get("folder") or "")
        parts = Path(folder).parts
        if len(parts) == 3 and parts[0] == "results":
            # A launch of a saved match result: results/<match>/launch-N.
            name = f"launch {parts[2].removeprefix('launch-')} of {parts[1]}"
            path = self.sess.project.path(f"results/{parts[1]}/{parts[2]}/trace.json")
        else:
            name = Path(folder).name
            path = self.root / "runs" / name / "trace.json"
        if not path.exists():
            raise programs.ProgramError(f"The saved run {name} isn't in the project.")
        await self.stop_run()
        started, frames, done = await asyncio.to_thread(live.replay, path)
        run_id = self.next_run
        self.next_run += 1
        started.update(run=run_id, replay=name)
        done.update(run=run_id)
        await self.send(started)
        for i in range(0, len(frames), 120):
            await self.send(
                {
                    "type": "run_frames",
                    "run": run_id,
                    "frames": frames[i : i + 120],
                    "sim_t": frames[-1]["t"] if frames else 0,
                    "rate": 0,
                    "throttled": False,
                }
            )
        await self.send(done)


def tab_for(sess) -> ProgramTab:
    tab = getattr(sess, "program_tab", None)
    if tab is None:
        tab = ProgramTab(sess)
        sess.program_tab = tab
    return tab


async def handle(sess, client, msg: dict) -> None:
    if client is not sess.owner:
        await client.send({"type": "locked", "message": "This project is open in another tab."})
        return
    await tab_for(sess).handle(msg)


def _new_workspace() -> dict:
    return {
        "blocks": {
            "languageVersion": 0,
            "blocks": [{"type": "flipperevents_whenProgramStarts", "x": 40, "y": 40}],
        }
    }


# --- HTTP routes ---------------------------------------------------------------------------


def _root(request: Request) -> Path | None:
    st = request.app.state.studio
    return st.roots.get(request.query_params.get("p", ""))


async def export_program(request: Request) -> Response:
    root = _root(request)
    if root is None:
        return Response("This project isn't open in this app.", status_code=404)
    try:
        data, filename = await asyncio.to_thread(
            programs.export_llsp3, root, request.query_params.get("name", "")
        )
    except (OSError, programs.ProgramError) as e:
        return Response(str(e), status_code=404)
    return Response(
        data,
        media_type="application/zip",
        headers={"Content-Disposition": f'attachment; filename="{filename}"'},
    )


async def import_program(request: Request) -> Response:
    root = _root(request)
    if root is None:
        return JSONResponse({"error": "This project isn't open in this app."})
    data = await request.body()
    try:
        name = await asyncio.to_thread(
            programs.import_llsp3, root, request.query_params.get("name", "Imported.llsp3"), data
        )
    except programs.ProgramError as e:
        return JSONResponse({"error": str(e)})
    return JSONResponse({"name": name})


async def blockly_setup(request: Request) -> Response:
    from robotbench.spike.editor import blockly_definitions

    return JSONResponse(
        {"definitions": blockly_definitions(), "toolbox": programs.toolbox()},
        headers={"Cache-Control": "no-cache"},
    )


async def mat_image(request: Request) -> Response:
    if request.path_params["name"] == "field":
        root = _root(request)
        folder = projects.open_project(root).environment() if root is not None else None
        info = await asyncio.to_thread(field.read_field, folder) if folder is not None else None
        if info is None or info.mat_image is None:
            return Response("This project's environment has no mat image.", status_code=404)
        return FileResponse(info.mat_image, headers={"Cache-Control": "no-cache"})
    if request.path_params["name"] != "line-oval":
        return Response("No such mat.", status_code=404)
    path = await asyncio.to_thread(live.line_mat_path)
    return FileResponse(path, media_type="image/png")


def routes() -> list[Route]:
    return [
        Route("/api/program-export", export_program),
        Route("/api/program-import", import_program, methods=["POST"]),
        Route("/api/blockly", blockly_setup),
        Route("/mat/{name}.png", mat_image),
    ]
