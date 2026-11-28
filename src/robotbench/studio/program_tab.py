"""The Program tab on the server: program files, live runs and saved runs for one session.

``handle`` takes the WebSocket messages whose type is in ``MESSAGES``. ``routes`` adds the
HTTP routes for .llsp3 import and export, the Blockly setup and the mat image, the field
window's page and its WebSocket. The message format is in docs/build/liveruns.md.

The field window (``/field-window``) is a second browser window that shows only the field,
for a second screen or a projector. It connects to ``/ws-view`` as a viewer of the same
session: it never takes the project lock, it gets the messages in ``VIEW_TYPES`` the owner
gets, and the owner's playback clock (``view_clock``), so both windows show the same moment.

The last ``KEEP_RUNS`` finished runs of a project are kept in ``runs/recent/`` with a packed
trace and no ``.glb``, so a student can replay or compare them after the page reloads.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import re
import shutil
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from starlette.requests import Request
from starlette.responses import FileResponse, HTMLResponse, JSONResponse, Response
from starlette.routing import Route, WebSocketRoute
from starlette.websockets import WebSocket, WebSocketDisconnect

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
    "start_measure",
    "start_nudge",
    "path_preview",
    "route_plan",
    "route_make",
    "field_get",
    "positions_list",
    "position_pick",
    "position_save",
    "run_compare",
    "compare_stop",
    "view_clock",
}
KEEP_RUNS = 10
RECENT = "recent"  # runs/recent/ holds the last KEEP_RUNS runs
PUMP_S = 1 / 30
# The messages a field window gets along with the owner, so it draws the same robot, start,
# drive path, run and score.
VIEW_TYPES = {
    "start_pose",
    "program_robot",
    "path_preview",
    "run_preparing",
    "run_refused",
    "run_started",
    "run_frames",
    "run_done",
    "run_compare",
    "view_clock",
}
COMPARE_FPS = 10  # frames per second of the older run in a compare
# What the Random changes switch turns on in a Program tab run (live.field_changes).
RANDOM_NAMES = [
    "Start position a bit off",
    "Mission models moved a bit",
    "Dusty wheels",
    "One wheel slips more",
    "Table not level",
    "Low battery",
    "Wobbly gears",
    "Worn tires",
]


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
        self._launch: dict[str, placement.Launch] = {}
        self.blocked: list[str] = []
        # The attachments, program and launch area of the start position the robot came
        # from. Moving the robot keeps them, so a moved start still has its attachments.
        self.kit: list = []
        self.kit_pieces: list = []  # the start position's team pieces (positions.yaml pieces)
        self.came_from: str | None = None  # the start position the kit came from
        self.kit_program: str | None = None
        self.area: str | None = None
        # The distances from the bottom wall and the edge line (placement.Measure.message),
        # or None off the environment mat.
        self.measure: dict | None = None
        self._robot_sent: str | None = None  # the key of the robot the page draws
        # The drive path preview: the newest request waiting, and the task working on one.
        self._preview_next: dict | None = None
        self._preview_task: asyncio.Task | None = None
        self._line_mat = None
        # Field windows of this session (``/ws-view``), and what a window that opens now needs
        # to catch up: the last message of each kind, and the run on screen.
        self.viewers: set = set()
        self.last_view: dict[str, dict] = {}
        self.view_run: dict | None = None  # {"started", "frames", "done"}
        # The run on screen as the Runs list names it ("recent/<folder>"), once it's kept.
        self.kept: dict[int, str] = {}

    @property
    def root(self) -> Path:
        return self.sess.project.root

    async def send(self, msg: dict) -> None:
        if self.sess.owner is not None:
            await self.sess.owner.send(msg)
        kind = msg.get("type")
        if kind in VIEW_TYPES:
            self._remember_view(msg)
            for v in list(self.viewers):
                await v.send(msg)

    def _remember_view(self, msg: dict) -> None:
        kind = msg["type"]
        if kind == "run_started":
            self.view_run = {"started": msg, "frames": [], "done": None}
            self.last_view.pop("run_compare", None)
        elif kind == "run_frames":
            if self.view_run is not None and self.view_run["started"].get("run") == msg.get("run"):
                self.view_run["frames"].extend(msg.get("frames") or [])
        elif kind == "run_done":
            if self.view_run is not None and self.view_run["started"].get("run") == msg.get("run"):
                self.view_run["done"] = msg
        elif kind in ("path_preview", "start_pose", "program_robot", "run_compare", "view_clock"):
            self.last_view[kind] = msg

    async def view_hello(self, client) -> None:
        """Everything a field window needs to show what the owner's field shows now."""
        await client.send({"type": "view_ready", "name": self.sess.project.name, "mat": self.mat})
        for kind in ("program_robot", "start_pose", "path_preview"):
            if kind in self.last_view:
                await client.send(self.last_view[kind])
        r = self.view_run
        if r is not None:
            await client.send(r["started"])
            frames = r["frames"]
            for i in range(0, len(frames), 120):
                await client.send(
                    {"type": "run_frames", "run": r["started"].get("run"), "frames": frames[i : i + 120]}
                )
            if r["done"] is not None:
                await client.send(r["done"])
        for kind in ("run_compare", "view_clock"):
            if kind in self.last_view:
                await client.send(self.last_view[kind])

    async def view_count(self) -> None:
        """Tell the owner how many field windows are open, so its field shrinks or comes back."""
        if self.sess.owner is not None:
            await self.sess.owner.send({"type": "view_windows", "count": len(self.viewers)})

    async def on_view_clock(self, msg: dict) -> None:
        """The owner's playback: the run on screen, its time, and whether it plays. Field
        windows follow it. ``run`` null means no run is on screen (after Reset)."""
        out = {"type": "view_clock", **{k: msg.get(k) for k in ("run", "t", "playing", "speed")}}
        self._remember_view(out)
        if out["run"] is None:
            # Reset: a field window that opens now shows the robot at its start.
            self.view_run = None
            self.last_view.pop("run_compare", None)
        for v in list(self.viewers):
            await v.send(out)

    async def on_compare_stop(self, msg: dict) -> None:
        """"Stop comparing" in the owner's page: field windows drop the older run too."""
        self.last_view.pop("run_compare", None)
        for v in list(self.viewers):
            await v.send({"type": "compare_stop"})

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
        """The attachments of the start position the robot came from. They stay on when the
        student moves the robot."""
        return live.attachment_key(self.kit, self.kit_pieces)

    def attachment_labels(self) -> list[str]:
        """The attachments as a student names them, such as "M01 drone survey"."""
        out = []
        for a in self.kit or []:
            f = a.get("file") if isinstance(a, dict) else a
            stem = Path(str(f or "")).name.split(".")[0]
            words = stem.replace("-", " ").replace("_", " ").strip()
            words = re.sub(r"^m(\d+)\b", lambda m: f"M{m.group(1)}", words)
            if words:
                out.append(words)
        return out

    def attachment_files(self) -> list[str]:
        """The start position's attachment files, such as "attachments/m01-drone-survey.tdl.yaml".
        The Build tab opens the first one when the student goes there from the Program tab."""
        out = []
        for a in self.kit or []:
            f = a.get("file") if isinstance(a, dict) else a
            if f:
                out.append(str(f))
        return out

    def _robot_key_text(self, rob: live.Robot) -> str:
        import hashlib

        return hashlib.sha1(repr(rob.key).encode()).hexdigest()[:16]

    async def send_program_robot(self, have: str | None = None) -> None:
        """Send the robot the Program tab draws: robot.tdl.yaml with the start position's
        attachments, never the file open in the Build tab. The bare robot goes first while
        the one with attachments loads."""
        if have is not None:
            self._robot_sent = have
        kit = self.attachments()
        try:
            if kit and (self._robot_key(), kit) not in self._run_robots:
                await self._send_robot(await self.robot(), [])
            rob = await self.run_robot(kit)
        except Exception as e:  # Run reports it again
            await self.send({"type": "program_error", "message": f"The robot can't be drawn: {e}"})
            return
        if kit != self.attachments():
            return  # another start position was picked meanwhile
        await self._send_robot(rob, self.attachment_labels())

    async def _send_robot(self, rob: live.Robot, labels: list[str]) -> None:
        key = self._robot_key_text(rob)
        if key == self._robot_sent:
            return
        self._robot_sent = key
        await self.send(
            {
                "type": "program_robot",
                "key": key,
                "instances": [
                    {k: i[k] for k in ("id", "part", "mesh", "m")} for i in rob.instances
                ],
                "floor_y": rob.floor_y,
                "attachments": labels,
                "hangs_below_mm": round(rob.hangs_below_mm, 1),
            }
        )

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
            # The field holds the equipment and team pieces of every start position, so
            # picking another position doesn't build it again.
            extras = live.position_extras(self.root, projects.read_positions(self.root))
            have = self._field_sim is not None and self._field_sim[1].has_extras(
                (*extras, *rob.extras)
            )
            if self._field_sim is not None and self._field_sim[0] == key and have:
                sim = self._field_sim[1]
                if sim.robot is not rob:
                    # Other attachments: swap the robot on the built field (seconds, not
                    # the minute a new field world takes).
                    sim.use_robot(rob)
                return sim
            self._field_sim = None  # one field world at a time: each holds the whole field
            env = field.physics_environment(phys, docks)
            sim = live.FieldSim(rob, env, self.field_mat(), extras=extras)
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
        out["measure"] = self.measure
        out["area"] = self.area
        out["attachments"] = self.attachment_labels()
        out["attachment_files"] = self.attachment_files()
        out["program"] = self.kit_program
        out["areas"] = [{"name": a.name, "line": a.line} for a in self._launch.values()]
        return out

    # where the robot may stand -------------------------------------------------------

    def attachment_name(self, moved: bool = False) -> str:
        """What a message calls the attachment: the start position's name without its
        mission number, such as "The push bar" for "M01 push bar". With ``moved``, a robot
        moved from its start position still names it by that position."""
        import re

        base = self.position or (getattr(self, "came_from", None) if moved else None)
        name = re.sub(r"^M\d+\s+", "", base or "")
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
                shapes = placement.field_shapes(info, data["instances"], catalog, labels)
                return shapes, placement.launch_areas(info)

            shapes, self._launch = await asyncio.to_thread(build)
            self._place_field = (fkey, shapes)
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
            self.measure = None
            return self.blocked
        names = {"robot": "The robot", "attachment": self.attachment_name()}
        found = placement.problems(parts[0], parts[1], self.start)
        self.blocked = [p.text(names) for p in found]
        self.measure = None
        try:
            launch = await self.launch()
            if launch is not None:
                ref = await self.reference()
                m = placement.measure(parts[0], parts[1].walls, launch, self.start, ref, names)
                self.measure = m.message()
        except Exception:  # the numbers are a help; the start still works without them
            self.measure = None
        return self.blocked

    async def launch(self) -> placement.Launch | None:
        """The launch area the numbers are measured in: the start position's, or the one
        whose edge line is nearest the robot."""
        if not self._launch:
            return None
        if self.area not in self._launch:
            ref = await self.reference()
            x = field.mat_from_start(self.start, ref)["x"]
            self.area = placement.nearest_launch(self._launch, x)
        return self._launch.get(self.area)

    async def on_start_measure(self, msg: dict) -> None:
        """Typed numbers or arrow buttons: ``wall_cm`` and ``line_cm`` put the robot's
        nearest edge that far from the bottom wall and the edge line, and ``turn`` turns it
        that many degrees left of facing along the wall, keeping both distances. ``area``
        picks the launch area the numbers are measured in."""
        if msg.get("area") in self._launch:
            self.area = msg["area"]
        parts = await self.placement_parts()
        launch = await self.launch()
        if parts is None or launch is None:
            await self.send(self._start_message())
            return
        ref = await self.reference()
        rob, fld = parts
        if msg.get("turn") is not None:
            x, y, h = placement.turned_to(
                rob, fld.walls, launch, self.start, ref, float(msg["turn"])
            )
            self.start = field.start_from_mat(x, y, h, ref)
        wall, line = msg.get("wall_cm"), msg.get("line_cm")
        if wall is not None or line is not None:
            m = placement.measure(rob, fld.walls, launch, self.start, ref)
            to = placement.moved_to(
                m,
                launch,
                field.mat_from_start(self.start, ref),
                None if wall is None else float(wall),
                None if line is None else float(line),
            )
            self.start = field.start_from_mat(to["x"], to["y"], to["heading"], ref)
        self.position = None
        await self.check_start()
        await self.send(self._start_message())

    async def on_position_save(self, msg: dict) -> None:
        """Save where the robot is as a named start position in positions.yaml, with the
        attachments it has on and a program. It goes in the Start list and the Match tab."""
        name = re.sub(r"\s+", " ", str(msg.get("name") or "")).strip()
        if not name:
            raise programs.ProgramError("Give the start position a name.")
        if msg.get("area") in self._launch:
            self.area = msg["area"]
        await self.check_start()
        ref = await self.reference()
        mp = field.mat_from_start(self.start, ref)

        def num(v: float):
            v = round(float(v), 1)
            return int(v) if v.is_integer() else v

        program = msg.get("program") or self.kit_program
        row = {
            "name": name,
            "area": self.area,
            "x": num(mp["x"]),
            "y": num(mp["y"]),
            "heading": num(mp["heading"]),
            "attachments": list(self.kit) or None,
            "pieces": list(self.kit_pieces) or None,
            "program": str(program) if program else None,
            **self._place_keys(),
        }
        projects.save_position(self.root, row)
        self.position = name
        self.kit_program = row["program"]
        self._remember(name, row["area"])
        await self.on_positions_list({})
        await self.send(self._start_message())

    def _place_keys(self) -> dict:
        """What positions.yaml keeps of the numbers, so the Start list and the Match tab
        show them: ``place`` ("5 cm from the bottom wall, 10 cm from the red line, facing
        along the wall") and ``warning`` when the robot is out of the launch area."""
        m = self.measure
        if not m:
            return {}
        facing = m["facing"][:1].lower() + m["facing"][1:]
        return {"place": f"{m['text']}, {facing}", "warning": m.get("outside")}

    def _remember(self, name: str, area: str | None) -> None:
        proj = self.sess.project
        last = dict((proj.settings or {}).get("last") or {})
        last.update(start_position=name, area=area)
        proj.settings["last"] = last
        with contextlib.suppress(OSError):
            proj.save_settings()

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

    async def on_start_nudge(self, msg: dict) -> None:
        """A key press in Move robot: ``dx`` and ``dy`` move the point between the wheels
        that many mm along the mat (east and north), ``turn`` turns the robot that many
        degrees to the left (keeping both distances on the FLL mat, like the turn buttons).
        A move that would put the robot inside a wall or a mission model it wasn't inside
        already doesn't happen, and ``refused`` says why."""
        ref = await self.reference()
        mp = field.mat_from_start(self.start, ref)
        x = mp["x"] + float(msg.get("dx") or 0)
        y = mp["y"] + float(msg.get("dy") or 0)
        h = mp["heading"]
        turn = float(msg.get("turn") or 0)
        parts = await self.placement_parts()
        to = field.start_from_mat(x, y, h, ref)
        if turn:
            launch = await self.launch() if parts is not None else None
            if launch is not None:
                now = placement._wrap(mp["heading"] - launch.along)
                x, y, h = placement.turned_to(
                    parts[0], parts[1].walls, launch, to, ref, now + turn
                )
                to = field.start_from_mat(x, y, h, ref)
            else:
                to = field.start_from_mat(x, y, h + turn, ref)
        refused = None
        if parts is not None:
            new = placement.problems(parts[0], parts[1], to)
            if new and not placement.problems(parts[0], parts[1], self.start):
                names = {"robot": "The robot", "attachment": self.attachment_name()}
                refused = _refused_text(new[0], names)
        if refused is None:
            self.start = to
            self.position = None
            await self.check_start()
        await self.send({**self._start_message(), "refused": refused, "nudge": True})

    async def on_path_preview(self, msg: dict) -> None:
        """Where the robot will drive with the program in ``msg`` (``name``, ``kind``,
        ``text`` or ``workspace``) from the start on screen, with no mission models or walls
        in the way (``preview.path``). The newest request wins while one is working."""
        self._preview_next = msg
        if self._preview_task is not None and not self._preview_task.done():
            return
        self._preview_task = asyncio.create_task(self._previews())

    async def _previews(self) -> None:
        from robotbench.studio import preview

        while self._preview_next is not None:
            msg, self._preview_next = self._preview_next, None
            out = {"type": "path_preview", "id": msg.get("id")}
            try:
                rob = await self.run_robot(self.attachments())
                geo = await asyncio.to_thread(preview.cached_geometry, rob, self.sess.catalog)
                if geo is None:
                    out["none"] = "This robot doesn't have two wheel motors, so there's no path to show."
                else:
                    kind = "python" if msg.get("kind") == "python" else "blocks"
                    prog = live.Program(
                        str(msg.get("name") or "program.py"),
                        kind,
                        str(msg.get("text") or ""),
                        msg.get("workspace"),
                    )
                    mat = await asyncio.to_thread(self._preview_mat)
                    start = self.start
                    seconds = float((msg.get("settings") or {}).get("seconds") or 30)
                    path = await asyncio.to_thread(
                        preview.path, rob, geo, prog, start, mat, seconds
                    )
                    out.update(path, start=start.__dict__)
            except Exception as e:  # the preview is a help; the rest of the tab goes on
                out["none"] = f"The path can't be shown: {e}"
            await self.send(out)

    async def _route_setup(self):
        """The robot with the start position's attachments and its drive geometry, for
        "Draw a route". None for a robot without two wheel motors."""
        from robotbench.studio import preview

        rob = await self.run_robot(self.attachments())
        geo = await asyncio.to_thread(preview.cached_geometry, rob, self.sess.catalog)
        return rob, geo

    async def on_route_plan(self, msg: dict) -> None:
        """The route the robot takes for the drawn points in ``msg`` (``steer``, ``spot``,
        ``points``), from the start on screen: the wheel center's route, a ghost outline of
        the robot at each point and a note per point (``studio.routes``)."""
        from robotbench.studio import routes

        out = {"type": "route_plan", "id": msg.get("id")}
        try:
            rob, geo = await self._route_setup()
            if geo is None:
                out["none"] = "This robot doesn't have two wheel motors, so it can't drive a route."
            else:
                plan = routes.plan_for(rob, geo, self.start, msg)
                out.update(routes.plan_message(geo, plan))
        except Exception as e:  # the page waits for this reply before it asks again
            out["none"] = f"The route can't be shown: {e}"
        await self.send(out)

    async def on_route_make(self, msg: dict) -> None:
        """"Make the program": write the route's word blocks as a new block program, open
        it, and check it on the flat drive preview (``route_made`` with the miss at each
        point)."""
        from robotbench.spike.blocks import route as rt
        from robotbench.spike.blocks import text as blocktext
        from robotbench.spike.editor import to_blockly
        from robotbench.studio import routes

        rob, geo = await self._route_setup()
        if geo is None:
            raise programs.ProgramError(
                "This robot doesn't have two wheel motors, so it can't drive a route."
            )
        start = self.start
        plan = routes.plan_for(rob, geo, start, msg)
        if not plan.legs:
            raise programs.ProgramError("Click on the mat to add points to the route first.")
        src = rt.to_text(plan)
        name = programs.free_name(self.root, str(msg.get("name") or "Route"), ".llsp3")
        prog = blocktext.parse(src, name[: -len(".llsp3")])
        programs.write_program(self.root, name, workspace=to_blockly(prog))
        await self.on_programs_list({})
        await self.on_program_open({"name": name})
        mat = await asyncio.to_thread(self._preview_mat)
        pts = routes.points_from(msg.get("points"))
        res = await asyncio.to_thread(routes.check, rob, geo, start, plan, pts, mat)
        await self.send(
            {
                "type": "route_made",
                "id": msg.get("id"),
                "name": name,
                "text": src,
                **routes.plan_message(geo, plan),
                **res,
            }
        )

    def _preview_mat(self):
        """The mat the color sensor reads in a preview: the FLL mat, the line oval, or none."""
        if self.mat == "field":
            # field_mat reads the field files each time to check the mat picture, which
            # takes longer than the preview itself, so the preview keeps the mat it got.
            key = (str(self.environment_path()), json.dumps(self.docks(), sort_keys=True))
            if getattr(self, "_preview_field_mat", (None,))[0] != key:
                self._preview_field_mat = (key, self.field_mat())
            return self._preview_field_mat[1]
        if self.mat == "line-oval":
            if self._line_mat is None:
                from robotbench.physics.world import Mat

                self._line_mat = Mat.load(live.line_mat_path(), live.LINE_MAT_MM)
            return self._line_mat
        return None

    async def on_start_push_wall(self, msg: dict) -> None:
        """Square the robot to the table and push it against a wall: ``to`` "bottom" for
        the bottom wall, "line" to slide it back along the wall onto the launch area's edge
        line, and the nearest wall otherwise."""
        parts = await self.placement_parts()
        if parts is None:
            return
        ref = await self.reference()
        launch = await self.launch()
        to = msg.get("to")
        if to == "line" and launch is not None:
            self.start = placement.push_to_line(parts[0], launch, self.start, ref, parts[1].walls)
        elif to == "bottom":
            self.start, _wall = placement.push_to_wall(parts[0], parts[1], self.start, ref, "south")
        else:
            self.start, _wall = placement.push_to_wall(parts[0], parts[1], self.start, ref)
        self.position = None
        await self.check_start()
        await self.send(self._start_message())

    async def on_start_get(self, msg: dict) -> None:
        await self.send(self._start_message())
        if self.viewers:
            await self.view_count()
        if self._pending_position:
            name, self._pending_position = self._pending_position, None
            asyncio.create_task(self._pick_quietly(name))
        elif self.environment_path() is not None and self._ref is None:
            asyncio.create_task(self._send_ref())
        if msg.get("robot"):
            self._robot_sent = msg.get("have")
            if not self._pending_position:
                asyncio.create_task(self.send_program_robot())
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

    async def on_field_get(self, msg: dict, client=None) -> None:
        """The field scene, for the owner's page or, with ``client``, one field window."""
        send = client.send if client is not None else self.send
        folder = self.environment_path()
        if folder is None:
            await send({"type": "field_none"})
            return
        if field.environment_file(folder) is None:
            await send({"type": "field_error", "message": f"The FLL field files aren't in this project. Look for them in {folder}."})
            return
        await send({"type": "field_loading"})
        try:
            scene = await asyncio.to_thread(
                field.studio_scene, folder, self.sess.meshes, self.docks()
            )
        except Exception as e:
            await send({"type": "field_error", "message": f"The field can't be loaded: {e}"})
            return
        await send({"type": "field", **scene})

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
        self.kit = list(pos.get("attachments") or [])
        self.kit_pieces = list(pos.get("pieces") or [])
        self.came_from = name
        self.kit_program = str(pos["program"]) if pos.get("program") else None
        self.area = str(pos["area"]) if pos.get("area") else None
        if not msg.get("keep_last"):
            self._remember(name, pos.get("area"))
        await self.send(self._start_message())
        asyncio.create_task(self.send_program_robot())
        await self.check_start()
        await self.send(self._start_message())
        # positions.yaml keeps the numbers, for the Start list and the Match tab.
        keys = self._place_keys()
        if keys and any(pos.get(k) != v for k, v in keys.items()):
            with contextlib.suppress(OSError, ValueError):
                projects.save_position(self.root, {"name": name, **keys}, keep=True)
                await self.on_positions_list({})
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
        run.meta = self.run_meta(settings)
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
                with contextlib.suppress(Exception):  # the run ends without the causes
                    run.went_wrong = await asyncio.to_thread(self._went_wrong, run)
                await self.send(run.done_message())
                await self._keep(run)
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
            run.score = {"error": "The FLL field files aren't in this project."}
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

    # what the Program tab knows about a run -------------------------------------------

    def run_meta(self, settings: live.Settings) -> dict:
        """The start position, attachments and launch area numbers of a run, for result.json
        and "What changed"."""
        meta: dict = {
            "position": self.position,
            # The start position the robot was moved from, which names a moved start.
            "from_position": self.came_from if self.position is None else None,
            "attachments": self.attachment_labels(),
            "attachment_name": self.attachment_name(moved=True),
            "measure": dict(self.measure) if self.measure else None,
            "random_changes": list(RANDOM_NAMES) if settings.random_changes else [],
        }
        if self._ref is not None:
            mp = field.mat_from_start(self.start, self._ref[1])
            meta["mat_pose"] = {k: round(float(v), 1) for k, v in mp.items()}
        if self.position:
            # The arm turns to the start position's arm_start before the program starts.
            from robotbench.studio.missionrun import arm_start_of

            pos = next(
                (p for p in projects.read_positions(self.root) if p["name"] == self.position),
                None,
            )
            up = arm_start_of(pos)
            if up is not None:
                meta["arm_start"] = up
        return meta

    def _went_wrong(self, run: live.LiveRun) -> list[dict]:
        """The causes for the score box's "What went wrong" line, after a run that missed
        its missions or ended badly (``preview.went_wrong``). Runs in a worker thread."""
        from robotbench.studio import preview

        r = run.result
        if r is None or r.reason == "stopped" or not run.frames:
            return []
        geo = preview.cached_geometry(run.robot, self.sess.catalog)
        drive = None
        if geo is not None and run.hub is not None:
            by_part = {m.part_id: p for p, m in run.hub.motors.items()}
            drive = (by_part.get(geo.left, ""), by_part.get(geo.right, ""))
        labels = {p: d.get("label") or d.get("name") or "" for p, d in live.devices(run.robot).items()}
        texts = programs.block_texts(run.program.workspace) if run.program.kind == "blocks" else {}
        end = None
        if geo is not None:
            with contextlib.suppress(Exception):
                mat = self._preview_mat() if run.settings.mat == self.mat else None
                path = preview.path(
                    run.robot, geo, run.program, run.start, mat, run.settings.seconds
                )
                if path.get("points"):
                    end = (*path["points"][-1], path.get("end_heading"))
        causes = preview.went_wrong(
            run.frames, run.event_log, geo, drive, labels, texts, end
        )
        bad = any(c["kind"] in ("tip", "stuck", "end") for c in causes)
        if not (bad or self._missed(run)):
            return []
        return causes

    def _missed(self, run: live.LiveRun) -> bool:
        """True when the run's start position names missions (such as "M03 push frame")
        and none of them scored, or it names none and the run scored 0."""
        score = run.score or {}
        if not score.get("list"):
            return False
        meta = run.meta or {}
        name = meta.get("position") or meta.get("from_position") or Path(run.program.name).stem
        ids = set(re.findall(r"M\d\d", str(name).upper()))
        if ids:
            return not any(m.get("points") for m in score["list"] if m.get("id") in ids)
        return not score.get("total")

    # the last runs, kept --------------------------------------------------------------

    @property
    def recent_dir(self) -> Path:
        return self.root / "runs" / RECENT

    async def _keep(self, run: live.LiveRun) -> None:
        """Keep a finished run in runs/recent/, and drop the oldest past ``KEEP_RUNS``."""
        if run.result is None or not run.frames:
            return
        stamp = datetime.now().strftime("%Y-%m-%d-%H%M%S")
        stem = re.sub(r"[^\w.-]+", "-", Path(run.program.name).stem)[:40] or "run"
        folder = self.recent_dir / f"{stamp}-{run.run_id}-{stem}"
        try:
            await asyncio.to_thread(run.save, folder, False, True)
            await asyncio.to_thread(prune_runs, self.recent_dir, KEEP_RUNS)
        except OSError:
            return  # a full disk or a read-only project: the run still shows
        key = f"{RECENT}/{folder.name}"
        self.kept[run.run_id] = key
        await self.send({"type": "run_kept", "run": run.run_id, "key": key, "name": run_name(folder)})
        await self.on_runs_list({})

    def run_folder(self, key: str) -> Path | None:
        """The folder of a run in the Runs list: "recent/<folder>" for a kept run, or the
        folder of a saved run in runs/. None when it isn't there."""
        parts = Path(str(key)).parts
        if len(parts) == 2 and parts[0] == RECENT:
            folder = self.recent_dir / parts[1]
        elif len(parts) == 1 and parts[0] not in ("", RECENT, ".", ".."):
            folder = self.root / "runs" / parts[0]
        else:
            return None
        return folder if live.trace_file(folder) is not None else None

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
        await self.send(
            {"type": "run_saved", "run": run.run_id, "folder": folder.name, "name": run_name(folder)}
        )
        await self.on_runs_list({})

    async def on_runs_list(self, msg: dict) -> None:
        """``saved`` are the runs saved with "Save this run" and ``recent`` the last runs the
        app kept, newest first, each ``{folder, key, name, when}``: ``key`` is what
        run_replay and run_compare take, and ``name`` what the student reads, such as "M03
        push frame, 7:04 PM, score 20"."""

        def rows():
            saved, recent = [], []
            runs = self.root / "runs"
            if runs.is_dir():
                for d in runs.iterdir():
                    if d.is_dir() and d.name != RECENT and live.trace_file(d) is not None:
                        saved.append(run_row(d, d.name))
            if self.recent_dir.is_dir():
                for d in self.recent_dir.iterdir():
                    if d.is_dir() and live.trace_file(d) is not None:
                        recent.append(run_row(d, f"{RECENT}/{d.name}"))
            saved.sort(key=lambda r: -r["when"])
            recent.sort(key=lambda r: -r["when"])
            return saved, recent

        saved, recent = await asyncio.to_thread(rows)
        await self.send({"type": "runs", "saved": saved, "recent": recent})

    async def on_run_replay(self, msg: dict) -> None:
        folder = str(msg.get("folder") or msg.get("key") or "")
        parts = Path(folder).parts
        if len(parts) == 3 and parts[0] == "results":
            # A launch of a saved match result: results/<match>/launch-N.
            name = f"launch {parts[2].removeprefix('launch-')} of {parts[1]}"
            path = self.sess.project.path(f"results/{parts[1]}/{parts[2]}/trace.json")
            if not path.exists():
                raise programs.ProgramError(f"The saved run {name} isn't in the project.")
        else:
            found = self.run_folder(folder)
            if found is None:
                raise programs.ProgramError("That run isn't in the project any more.")
            name = run_name(found)
            path = live.trace_file(found)
        await self.stop_run()
        started, frames, done = await asyncio.to_thread(live.replay, path)
        run_id = self.next_run
        self.next_run += 1
        started.update(run=run_id, replay=name, key=folder)
        if len(parts) == 3 and parts[0] == "results":
            started["replay_match"] = _launch_result(path.parent.parent, parts[2])
        else:
            self.kept[run_id] = folder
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

    async def on_run_compare(self, msg: dict) -> None:
        """Compare two runs of the Runs list (``a`` and ``b``, keys from ``runs``). The newer
        one plays as the run on screen, unless it's on screen already (``shown``), and the
        older one comes as a faded robot with its path, in ``run_compare``, with "What
        changed" from the older to the newer."""
        keys = [str(msg.get("a") or ""), str(msg.get("b") or "")]
        folders = [self.run_folder(k) for k in keys]
        if None in folders or keys[0] == keys[1]:
            raise programs.ProgramError("Pick two runs from the Runs list to compare.")

        def load():
            out = []
            for k, f in zip(keys, folders, strict=True):
                data = live.read_trace(live.trace_file(f))
                res = {}
                with contextlib.suppress(OSError, ValueError):
                    res = json.loads((f / "result.json").read_text(encoding="utf-8"))
                out.append({"key": k, "folder": f, "trace": data, "result": res, "name": run_name(f)})
            out.sort(key=lambda r: run_time(r["folder"]))
            return out

        older, newer = await asyncio.to_thread(load)
        if str(msg.get("shown") or "") != newer["key"]:
            await self.on_run_replay({"folder": newer["key"]})
        await self.send(compare_message(older, newer))

    # the field window -----------------------------------------------------------------

    async def add_viewer(self, client) -> None:
        self.viewers.add(client)
        await self.view_count()

    async def drop_viewer(self, client) -> None:
        self.viewers.discard(client)
        await self.view_count()


def _launch_result(folder: Path, launch: str) -> dict:
    """What a replay of one launch of a saved match shows: the launch number, the match's
    name and the missions that launch scored, from the match's result.json."""
    n = launch.removeprefix("launch-")
    out: dict = {"launch": n, "name": "", "missions": []}
    try:
        data = json.loads((folder / "result.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return out
    out["name"] = str(data.get("name") or "")
    for m in data.get("missions") or []:
        if str(m.get("launch")) == n and m.get("points"):
            out["missions"].append({"id": m.get("id"), "name": m.get("name"), "points": m["points"]})
    return out


def _refused_text(p: placement.Problem, names: dict[str, str]) -> str:
    """Why a key press didn't move the robot, such as "The robot would go into the bottom
    wall, so it didn't move." """
    who = names.get(p.part) or ("The robot" if p.part == "robot" else "The attachment")
    if p.what in placement.WALL_WORDS:
        where = placement.WALL_WORDS[p.what][0]
    else:
        where = f"the {p.label} model"
    return f"{who} would go into {where}, so it didn't move."


# --- kept runs, their names, and "What changed" ----------------------------------------------


def prune_runs(folder: Path, keep: int = KEEP_RUNS) -> list[Path]:
    """Delete all but the newest ``keep`` runs in ``folder`` (runs/recent). Returns the
    folders deleted."""
    if not folder.is_dir():
        return []
    runs = sorted((d for d in folder.iterdir() if d.is_dir()), key=run_time, reverse=True)
    gone = []
    for d in runs[keep:]:
        with contextlib.suppress(OSError):
            shutil.rmtree(d)
            gone.append(d)
    return gone


def _result(folder: Path) -> dict:
    try:
        return json.loads((folder / "result.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def run_time(folder: Path) -> float:
    """When a run was saved: result.json's ``saved_at``, or the time in the folder's name,
    or the folder's change time."""
    res = _result(folder)
    if res.get("saved_at"):
        return float(res["saved_at"])
    m = re.match(r"(\d{4}-\d\d-\d\d-\d{6})", folder.name)
    if m:
        with contextlib.suppress(ValueError):
            return datetime.strptime(m.group(1), "%Y-%m-%d-%H%M%S").timestamp()
    try:
        return folder.stat().st_mtime
    except OSError:
        return 0.0


def _clock(ts: float, now: float | None = None) -> str:
    """"7:04 PM" for a time today, "Nov 25, 7:04 PM" for another day."""
    d = datetime.fromtimestamp(ts)
    clock = d.strftime("%I:%M %p").lstrip("0")
    today = datetime.fromtimestamp(now if now is not None else time.time()).date()
    if d.date() == today:
        return clock
    return f"{d.strftime('%b')} {d.day}, {clock}"


def run_name(folder: Path, now: float | None = None) -> str:
    """A run as a student names it: the start position (or the program), the time, and the
    score, such as "M03 push frame, 7:04 PM, score 20". No folder paths."""
    res = _result(folder)
    meta = res.get("meta") or {}
    what = meta.get("position")
    if not what and meta.get("from_position"):
        what = f"{meta['from_position']} (moved)"
    what = what or Path(str(res.get("program") or "")).stem
    if not what:
        what = re.sub(r"^\d{4}-\d\d-\d\d-\d{6}-(\d+-)?", "", folder.name) or "Run"
    parts = [what, _clock(run_time(folder), now)]
    score = res.get("score") or {}
    if isinstance(score, dict) and score.get("total") is not None and not score.get("error"):
        parts.append(f"score {score['total']}")
    return ", ".join(parts)


def run_row(folder: Path, key: str) -> dict:
    return {"folder": folder.name, "key": key, "name": run_name(folder), "when": run_time(folder)}


def _cm(v) -> int | None:
    return None if v is None else int(round(float(v)))


def start_changes(old: dict, new: dict) -> list[str]:
    """How the start moved, in the launch area's words: "1 cm farther from the bottom wall,
    turned 2° more left"."""
    out = []
    a, b = old.get("measure") or {}, new.get("measure") or {}
    if old.get("position") and new.get("position") and old["position"] != new["position"]:
        out.append(f"{old['position']} became {new['position']}")
    if a and b and a.get("area") == b.get("area"):
        for key, what in (("wall_cm", "the bottom wall"), ("line_cm", f"the {b.get('line') or 'line'}")):
            d = (_cm(b.get(key)) or 0) - (_cm(a.get(key)) or 0)
            if d:
                out.append(f"{abs(d)} cm {'farther from' if d > 0 else 'closer to'} {what}")
        dt = (_cm(b.get("turn")) or 0) - (_cm(a.get("turn")) or 0)
        if dt:
            out.append(f"turned {abs(dt)}° more {'left' if dt > 0 else 'right'}")
        return out
    pa, pb = old.get("mat_pose") or {}, new.get("mat_pose") or {}
    if pa and pb:
        import math

        dist = math.hypot(float(pb["x"]) - float(pa["x"]), float(pb["y"]) - float(pa["y"]))
        if dist >= 5:
            out.append(f"moved {int(round(dist / 10.0)) or 1} cm")
        dh = (float(pb["heading"]) - float(pa["heading"]) + 180) % 360 - 180
        if abs(dh) >= 0.5:
            out.append(f"turned {int(round(abs(dh)))}° more {'left' if dh > 0 else 'right'}")
    return out


def _parts(instances: list[dict]) -> tuple[set, set]:
    """The robot's parts and the attachments' parts (ids from an attachment import start
    with "att"), by instance id."""
    robot, att = set(), set()
    for i in instances or []:
        iid = str(i.get("id") or "")
        (att if re.match(r"att\d*[./]", iid) else robot).add(iid)
    return robot, att


def _count(n: int, what: str) -> str:
    return f"{n} {what}{'' if n == 1 else 's'}"


def what_changed(old: dict, new: dict) -> list[str]:
    """What changed from the older run to the newer one, one plain line each: the program,
    the start, the attachments, the random changes, the settings and the score. ``old`` and
    ``new`` are traces (``started``, ``done``) with their result.json as ``result``."""
    so, sn = old["trace"]["started"], new["trace"]["started"]
    mo, mn = so.get("meta") or {}, sn.get("meta") or {}
    out = []
    for line in programs.program_changes(so.get("source"), sn.get("source")):
        out.append(f"Program: {line}")
    start = start_changes(mo, mn)
    if start:
        out.append("Start: " + ", ".join(start))
    ao, an = mo.get("attachments") or [], mn.get("attachments") or []
    if ao != an:
        before = ", ".join(ao) or "no attachment"
        after = ", ".join(an) or "no attachment"
        out.append(f"Attachment: {before} became {after}")
    ro, at_o = _parts(so.get("instances"))
    rn, at_n = _parts(sn.get("instances"))
    if ao == an:
        added, gone = len(at_n - at_o), len(at_o - at_n)
        if added or gone:
            words = []
            if added:
                words.append(_count(added, "part") + " added")
            if gone:
                words.append(_count(gone, "part") + " taken off")
            out.append("Attachment: " + ", ".join(words))
    added, gone = len(rn - ro), len(ro - rn)
    if added or gone:
        words = []
        if added:
            words.append(_count(added, "part") + " added")
        if gone:
            words.append(_count(gone, "part") + " taken off")
        out.append("Robot: " + ", ".join(words))
    co, cn = mo.get("random_changes"), mn.get("random_changes")
    if co is None:
        co = list(RANDOM_NAMES) if (so.get("settings") or {}).get("random_changes") else []
    if cn is None:
        cn = list(RANDOM_NAMES) if (sn.get("settings") or {}).get("random_changes") else []
    if co != cn:
        added = [c for c in cn if c not in co]
        gone = [c for c in co if c not in cn]
        words = []
        if added:
            words.append(", ".join(added) + " added")
        if gone:
            words.append(", ".join(gone) + " taken off")
        out.append("Random changes: " + "; ".join(words))
    st_o, st_n = so.get("settings") or {}, sn.get("settings") or {}
    if bool(st_o.get("physics", True)) != bool(st_n.get("physics", True)):
        out.append(
            "Settings: Mission models push back "
            + ("turned on" if st_n.get("physics", True) else "turned off")
        )
    if st_o.get("seconds") != st_n.get("seconds") and st_o.get("seconds") and st_n.get("seconds"):
        out.append(f"Settings: time limit {st_o['seconds']:g} s became {st_n['seconds']:g} s")
    sc_o = (old["trace"].get("done") or {}).get("score") or old.get("result", {}).get("score") or {}
    sc_n = (new["trace"].get("done") or {}).get("score") or new.get("result", {}).get("score") or {}
    if isinstance(sc_o, dict) and isinstance(sc_n, dict) and "total" in sc_o and "total" in sc_n:
        if sc_o["total"] != sc_n["total"]:
            out.append(f"Score: {sc_o['total']} became {sc_n['total']}")
    return out


def compare_message(older: dict, newer: dict) -> dict:
    """``run_compare``: the older run's robot and its frames (only the robot's matrices,
    ``COMPARE_FPS`` a second), the two names, and "What changed"."""
    st = older["trace"]["started"]
    frames = older["trace"].get("frames") or []
    keep, next_t = [], -1.0
    for k, f in enumerate(frames):
        if f["t"] >= next_t - 1e-6 or k == len(frames) - 1:
            keep.append({"t": f["t"], "g": f["g"]})
            next_t = f["t"] + 1.0 / COMPARE_FPS
    changes = what_changed(older, newer)
    return {
        "type": "run_compare",
        "older": {
            "key": older["key"],
            "name": older["name"],
            "instances": [{k: i[k] for k in ("id", "part", "mesh", "group", "m")} for i in st.get("instances") or []],
            "floor_y": st.get("floor_y"),
            "frames": keep,
        },
        "newer": {"key": newer["key"], "name": newer["name"]},
        "changes": changes or ["Nothing changed between the two runs."],
    }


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
            return Response("This project's field has no mat picture.", status_code=404)
        return FileResponse(info.mat_image, headers={"Cache-Control": "no-cache"})
    if request.path_params["name"] != "line-oval":
        return Response("No such mat.", status_code=404)
    path = await asyncio.to_thread(live.line_mat_path)
    return FileResponse(path, media_type="image/png")


async def field_window(request: Request) -> Response:
    """The field window's page: only the 3D field of the project ``?p=<token>``."""
    from robotbench.studio.app import web_dir

    html = (web_dir() / "field-window.html").read_text(encoding="utf-8")
    return HTMLResponse(html, headers={"Cache-Control": "no-store"})


async def view_socket(websocket: WebSocket) -> None:
    """A field window's WebSocket: a viewer of the project's session. It never takes the
    project lock. It gets what the owner's field shows (``VIEW_TYPES``), and asks only for
    the field (``field_get``) and a catch-up (``view_hello``)."""
    from robotbench.studio.session import Client

    await websocket.accept()
    st = websocket.app.state.studio
    token = websocket.query_params.get("p", "")

    async def send(msg: dict) -> None:
        await websocket.send_text(json.dumps(msg, separators=(",", ":")))

    client = Client("view-" + (websocket.query_params.get("tab", "") or "window"), send)
    client.role = "view"
    try:
        sess = await asyncio.to_thread(st.session, token)
    except (projects.ProjectError, OSError) as e:
        await client.send({"type": "error", "fatal": True, "message": str(e)})
        await websocket.close()
        return
    tab = tab_for(sess)
    await tab.add_viewer(client)
    try:
        while True:
            msg = json.loads(await websocket.receive_text())
            kind = msg.get("type")
            if kind == "ping":
                await client.send({"type": "pong", "t": msg.get("t")})
            elif kind == "view_hello":
                with contextlib.suppress(Exception):  # the window shows what comes next
                    await tab.view_hello(client)
            elif kind == "field_get":
                await tab.on_field_get(msg, client)
    except WebSocketDisconnect:
        pass
    finally:
        await tab.drop_viewer(client)


def routes() -> list:
    return [
        Route("/api/program-export", export_program),
        Route("/api/program-import", import_program, methods=["POST"]),
        Route("/api/blockly", blockly_setup),
        Route("/mat/{name}.png", mat_image),
        Route("/field-window", field_window),
        WebSocketRoute("/ws-view", view_socket),
    ]
