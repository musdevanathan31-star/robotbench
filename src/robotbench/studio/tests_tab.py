"""The Tests tab on the server: make tests from start positions, run them with
robotbench.testing, find what breaks them, and replay any run in the Program tab.

Test files are ``tests/*.test.yaml`` in the project folder, in the format of
docs/build/testrunner.md. A test made here comes from a start position in positions.yaml:
its robot, attachments (with their mount statements), program and start, and a check that
the start position's mission scores at least some points. A run uses
``robotbench.testing.run.run_test`` in a thread, so the runs go to worker processes the same
way ``robotbench spike test`` sends them. The report is saved as
``reports/<date>-<test>/report.json``, and "Find what breaks it" adds ``find.json`` to the
newest report folder.

Messages from the page:

    tests_list                     -> tests
    test_new   {position?}         -> tests, test_made {name}
    test_save  {name, test}        -> tests; test is {title, position, mission, at_least,
                                      runs, preset, levels}
    test_delete {name}             -> tests, moves the file to .trash
    test_report {name}             -> test_report
    test_run   {name, runs?}       -> test_started, test_result per run, test_done
    test_find  {name}              -> test_started, test_result per run, test_found
    test_stop                      stops after the runs already going
    test_replay {name, label, index} plays that run of the newest report in the Program tab

Messages to the page:

    tests         {files, positions, missions, changes, presets, field}
                  files: [{name, title, runs, error, last, form, seconds_per_run}]
    test_made     {name}
    test_report   {name, report, find}, the newest report and its Find what breaks it list
    test_started  {name, total, find}
    test_result   {name, index, label, passed, error, score, end, checks, drawn_words}
    test_done     {name, report}
    test_found    {name, find}
    test_error    {name, message, ended}, ended is true when the test stopped on it
"""

from __future__ import annotations

import asyncio
import contextlib
import io
import json
import os
import re
from datetime import datetime
from pathlib import Path

MESSAGES = {
    "tests_list",
    "test_new",
    "test_save",
    "test_delete",
    "test_report",
    "test_run",
    "test_find",
    "test_stop",
    "test_replay",
}
SUFFIX = ".test.yaml"
DEFAULT_RUNS = 10
DEFAULT_POINTS = 10
RESULT_KEYS = (
    "index",
    "label",
    "passed",
    "error",
    "score",
    "end",
    "checks",
    "drawn_words",
    "off_mm",
)

# Example programs for driving the same way every run, copied into new BIOGLOW projects:
# the file in examples/programs and its name in the project's programs folder.
DRIVING_EXAMPLES = (
    ("drive-1-meter.llsp3", "Drive 1 meter.llsp3"),
    ("drive-straight-with-the-gyro.llsp3", "Drive straight with the gyro.llsp3"),
    ("drive-straight-with-the-gyro-python.py", "Drive straight with the gyro in Python.py"),
    ("square-against-the-wall.llsp3", "Square against the wall.llsp3"),
    ("square-against-the-wall-python.py", "Square against the wall in Python.py"),
    ("stop-on-the-black-line.llsp3", "Stop on the black line.llsp3"),
    ("stop-on-the-black-line-python.py", "Stop on the black line in Python.py"),
    ("start-and-stop-slowly.llsp3", "Start and stop slowly.llsp3"),
    ("start-and-stop-slowly-python.py", "Start and stop slowly in Python.py"),
)
GYRO_TEST = "gyro-or-no-gyro" + SUFFIX


def seed_examples(root: Path, field: Path | None) -> None:
    """Copy the driving examples into a project's programs folder and add the Gyro or no
    gyro test, which drives 1 m with and without the gyro and gives both pass counts."""
    import shutil

    from robotbench.studio.project import examples_dir

    src = examples_dir() / "programs"
    folder = Path(root) / "programs"
    folder.mkdir(parents=True, exist_ok=True)
    for name, plain in DRIVING_EXAMPLES:
        if (src / name).is_file() and not (folder / plain).exists():
            shutil.copy2(src / name, folder / plain)
    test = Path(root) / "tests" / GYRO_TEST
    if field is None or test.exists():
        return
    data = {
        "test": "0.2",
        "kind": "run",
        "name": "Gyro or no gyro",
        "model": "../robot.tdl.yaml",
        "program": "../programs/Drive 1 meter.llsp3",
        "program_name": "Without the gyro",
        "compare": [
            {"name": "With the gyro", "program": "../programs/Drive straight with the gyro.llsp3"}
        ],
        "field": Path(field).as_posix(),
        "start": {"x": 250, "y": 350, "heading": 0, "point": "wheels"},
        "seconds": 6,
        "checks": [{"robot_end": {"x": 1250, "y": 350, "within_mm": 30}}],
        "runs": 10,
        "random_changes": {"preset": "practice-table"},
    }
    write_test(test, data)


def _stem(name: str) -> str:
    return name.removesuffix(SUFFIX)


def _yaml():
    from ruamel.yaml import YAML

    y = YAML()
    y.default_flow_style = None
    y.width = 4096
    return y


def report_folders(root: Path, name: str) -> list[Path]:
    """The test's report folders, newest first."""
    folder = root / "reports"
    if not folder.is_dir():
        return []
    stem = _stem(name)
    return [
        d
        for d in sorted(folder.iterdir(), reverse=True)
        if d.name.endswith("-" + stem) and (d / "report.json").is_file()
    ]


def last_report(root: Path, name: str) -> tuple[dict | None, dict | None, Path | None]:
    """The newest report, its Find what breaks it list and its folder."""
    for d in report_folders(root, name):
        with contextlib.suppress(OSError, ValueError):
            rep = json.loads((d / "report.json").read_text(encoding="utf-8"))
            find = None
            if (d / "find.json").is_file():
                with contextlib.suppress(OSError, ValueError):
                    find = json.loads((d / "find.json").read_text(encoding="utf-8"))
            return rep, find, d
    return None, None, None


def _last_summary(root: Path, name: str) -> tuple[dict | None, float | None]:
    rep, _, d = last_report(root, name)
    if rep is None:
        return None, None
    n = len(rep.get("runs") or []) + (1 if rep.get("perfect") else 0)
    per = None
    if n and rep.get("elapsed_seconds"):
        # Wall seconds per run with the runs going side by side, for the Run button's
        # estimate. The first run in each worker builds the field, so it's on the high side
        # for a few runs.
        per = float(rep["elapsed_seconds"]) / n
    return {"folder": d.name, "summary": rep.get("summary"), "created": rep.get("created")}, per


# --- test files ------------------------------------------------------------------------------


def mission_of(position_name: str, missions: list[str]) -> str | None:
    """The mission a start position is for, from its name: 'M01 push bar' -> 'M01'."""
    m = re.match(r"\s*(M\d+)", position_name or "", re.I)
    if m and m.group(1).upper() in missions:
        return m.group(1).upper()
    return missions[0] if missions else None


def _rel(path: Path, base: Path) -> str:
    try:
        return Path(os.path.relpath(path, base)).as_posix()
    except ValueError:  # another drive
        return Path(path).as_posix()


def test_from_position(
    root: Path,
    robot: Path,
    field: Path | None,
    pos: dict,
    mission: str | None,
    at_least: float = DEFAULT_POINTS,
    runs: int = DEFAULT_RUNS,
    title: str | None = None,
    random_changes: dict | None = None,
) -> dict:
    """A test file's contents for one run from a start position: its robot, attachments,
    program and start, checked by the mission's score."""
    tests = Path(root) / "tests"
    data: dict = {
        "test": "0.2",
        "kind": "run",
        "name": title or pos["name"],
        "position": pos["name"],
        "model": _rel(robot, tests),
        "attachments": [
            {"file": _rel(Path(root) / a["file"], tests), "mount": list(a.get("mount") or [])}
            for a in (
                x if isinstance(x, dict) else {"file": x} for x in pos.get("attachments") or []
            )
            if a.get("file")
        ],
        "program": _rel(Path(root) / "programs" / str(pos.get("program") or ""), tests),
    }
    if field is not None:
        data["field"] = Path(field).as_posix()
    data["start"] = {
        "x": float(pos.get("x") or 0),
        "y": float(pos.get("y") or 0),
        "heading": float(pos.get("heading") or 0),
        "point": "wheels",
    }
    data["seconds"] = 30
    data["checks"] = [{"score": mission, "at_least": at_least}] if mission else [{"no_tip": True}]
    data["runs"] = int(runs)
    data["random_changes"] = random_changes or {"preset": "practice-table"}
    return data


def write_test(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    buf = io.StringIO()
    _yaml().dump(data, buf)
    path.write_text(buf.getvalue(), encoding="utf-8")


def read_test(path: Path) -> dict:
    return dict(_yaml().load(path.read_text(encoding="utf-8")) or {})


def free_name(root: Path, title: str) -> str:
    """A test file name no test and no report uses, so a new test never shows the reports
    of a deleted one."""
    base = re.sub(r"[^a-z0-9]+", "-", title.lower()).strip("-") or "test"
    name = f"{base}{SUFFIX}"
    n = 2
    while (Path(root) / "tests" / name).exists() or report_folders(Path(root), name):
        name = f"{base}-{n}{SUFFIX}"
        n += 1
    return name


def form_of(spec) -> dict:
    """What the setup form shows for a test."""
    score = next((c for c in spec.checks if c.kind == "score"), None)
    s = spec.settings
    return {
        "title": spec.name,
        "position": spec.position,
        "program": spec.program.name if spec.program else None,
        "program_name": spec.program_name,
        "compare": [{"name": n, "program": p.name} for n, p in spec.compare],
        "mission": score.params["mission"].upper() if score else None,
        "at_least": score.params["at_least"] if score else None,
        "runs": spec.runs,
        "preset": s.preset,
        "levels": dict(s.levels),
        "summary": s.summary(),
        "checks": [c.label() for c in spec.checks],
    }


def program_label(name: str) -> str:
    """What the Tests setup calls a program: 'm11_run2.llsp3' -> 'M11 run 2',
    'Drive straight with the gyro in Python.py' -> the same without '.py'."""
    stem = Path(str(name)).stem.replace("_", " ").replace("-", " ")
    stem = re.sub(r"(?<=[a-z])(?=\d)", " ", stem)
    stem = re.sub(r"\bm ?(\d+)\b", lambda m: "M" + m.group(1), stem)
    return stem[:1].upper() + stem[1:]


def apply_form(data: dict, form: dict, positions: list[dict], root: Path) -> dict:
    """The test file's contents with the setup form's values."""
    from robotbench.testing.changes import PRESETS, preset_key

    out = dict(data)
    if form.get("title"):
        out["name"] = str(form["title"]).strip() or out.get("name")
    want = form.get("position")
    if want and want != data.get("position"):
        pos = next((p for p in positions if p["name"] == want), None)
        if pos is not None:
            fresh = test_from_position(
                root,
                (Path(root) / "tests" / str(data.get("model") or "")).resolve(),
                Path(data["field"]) if data.get("field") else None,
                pos,
                None,
            )
            for k in ("position", "attachments", "program", "start"):
                out[k] = fresh[k]
    prog = Path(str(form.get("program") or "")).name
    if prog and (Path(root) / "programs" / prog).is_file():
        now = Path(str(out.get("program") or "")).name
        if prog != now:
            out["program"] = _rel(Path(root) / "programs" / prog, Path(root) / "tests")
    if form.get("mission"):
        n = float(form.get("at_least") or 0)
        rest = [c for c in out.get("checks") or [] if not (isinstance(c, dict) and "score" in c)]
        out["checks"] = [{"score": str(form["mission"]), "at_least": n}] + rest
    if form.get("runs") is not None:
        out["runs"] = max(0, min(500, int(form["runs"])))
    if form.get("preset") or form.get("levels") is not None:
        key = preset_key(str(form.get("preset") or "practice-table"))
        base = PRESETS[key][1]
        rc = {"preset": key}
        for k, v in (form.get("levels") or {}).items():
            if k in base and v != base[k]:
                rc[k] = v
        old = out.get("random_changes") or {}
        if isinstance(old, dict) and old.get("numbers"):
            rc["numbers"] = old["numbers"]
        out["random_changes"] = rc
    return out


def list_tests(root: Path) -> list[dict]:
    from robotbench.testing.testfile import TestFileError, load

    out = []
    folder = root / "tests"
    if not folder.is_dir():
        return out
    for p in sorted(folder.glob("*" + SUFFIX)):
        row = {"name": p.name, "title": _stem(p.name), "runs": None, "error": None, "form": None}
        try:
            spec = load(p)
            row.update(title=spec.name, runs=spec.runs, form=form_of(spec))
        except (TestFileError, ValueError, OSError, KeyError) as e:
            row["error"] = f"This test file can't be read: {e}"
        row["last"], row["seconds_per_run"] = _last_summary(root, p.name)
        out.append(row)
    return out


# --- the tab ---------------------------------------------------------------------------------


class TestsTab:
    __test__ = False  # not a pytest test class

    def __init__(self, sess):
        self.sess = sess
        self.task: asyncio.Task | None = None
        self.stop = False

    @property
    def root(self) -> Path:
        return self.sess.project.root

    @property
    def program(self):
        from robotbench.studio import program_tab

        return program_tab.tab_for(self.sess)

    async def send(self, msg: dict) -> None:
        if self.sess.owner is not None:
            await self.sess.owner.send(msg)

    def _path(self, name) -> Path:
        return self.root / "tests" / Path(str(name or "")).name

    def _physics(self) -> Path | None:
        """The folder FieldWorld reads, or None for a project without an FLL field."""
        try:
            return self.program.physics_folder()
        except Exception:  # a project without settings has no field
            return None

    def _missions(self) -> list[dict]:
        folder = self._physics()
        if folder is None:
            return []
        from robotbench.environment.load import load

        with contextlib.suppress(Exception):
            return [{"id": m.id, "name": f"{m.id} {m.name}"} for m in load(folder).env.missions]
        return []

    def _mat_size(self) -> list[float] | None:
        """The printed mat's size in mm, for the end position plot."""
        from robotbench.studio import field

        with contextlib.suppress(Exception):
            folder = self.program.environment_path()
            if folder is not None:
                return list(field.read_field(folder).mat_size_mm)
        return None

    def _info(self) -> dict:
        from robotbench.studio import match as plans
        from robotbench.studio import project as projects
        from robotbench.studio.programs import list_programs
        from robotbench.testing.changes import CHANGES, LEVEL_NAMES, PRESETS

        return {
            "type": "tests",
            "files": list_tests(self.root),
            "positions": [
                {
                    "name": p["name"],
                    "program": p.get("program"),
                    "about": ", ".join(
                        [plans.program_label(p.get("program"))]
                        + [plans.attachment_label(f) for f in plans.attachment_files(p)]
                    ),
                    # From the Program tab: where the robot starts, and a warning when it
                    # sticks out of the launch area.
                    "place": p.get("place"),
                    "warning": p.get("warning"),
                }
                for p in projects.read_positions(self.root)
            ],
            "missions": self._missions(),
            "programs": [
                {"name": p["name"], "label": program_label(p["name"])}
                for p in list_programs(self.root)
            ],
            "field": self._physics() is not None,
            "mat": self._mat_size(),
            "changes": [
                {
                    "key": c.key,
                    "name": c.name,
                    "description": c.description,
                    "available": c.available,
                    "shows": {LEVEL_NAMES[k]: v for k, v in c.shows.items()},
                }
                for c in CHANGES
            ],
            "presets": {k: {"name": n, "levels": lv} for k, (n, lv) in PRESETS.items()},
        }

    async def send_list(self) -> None:
        await self.send(await asyncio.to_thread(self._info))

    async def handle(self, msg: dict) -> None:
        kind = str(msg.get("type"))
        fn = getattr(self, "on_" + kind, None)
        if fn is None:
            return
        try:
            await fn(msg)
        except Exception as e:  # report every failure instead of dropping the message
            if kind == "test_replay":  # the page is on the Program tab by now
                await self.send({"type": "program_error", "message": str(e)})
                return
            await self.send({"type": "test_error", "name": msg.get("name"), "message": str(e)})

    async def on_tests_list(self, msg: dict) -> None:
        await self.send_list()

    # making and changing tests ----------------------------------------------------------

    async def on_test_new(self, msg: dict) -> None:
        from robotbench.studio import project as projects

        positions = projects.read_positions(self.root)
        want = msg.get("position") or self.program.position
        pos = next((p for p in positions if p["name"] == want), None) or (
            positions[0] if positions else None
        )
        if pos is None:
            await self.send(
                {
                    "type": "test_error",
                    "message": "Save a start position in the Program tab first. "
                    "A test starts the robot there.",
                }
            )
            return
        missions = [m["id"] for m in await asyncio.to_thread(self._missions)]
        data = test_from_position(
            self.root,
            self.sess.project.robot,
            self.program.physics_folder(),
            pos,
            mission_of(pos["name"], missions),
        )
        name = free_name(self.root, pos["name"])
        await asyncio.to_thread(write_test, self._path(name), data)
        await self.send_list()
        await self.send({"type": "test_made", "name": name})

    async def on_test_save(self, msg: dict) -> None:
        from robotbench.studio import project as projects

        path = self._path(msg.get("name"))
        data = await asyncio.to_thread(read_test, path)
        out = apply_form(data, msg.get("test") or {}, projects.read_positions(self.root), self.root)
        await asyncio.to_thread(write_test, path, out)
        await self.send_list()

    async def on_test_delete(self, msg: dict) -> None:
        from robotbench.studio import project as projects

        path = self._path(msg.get("name"))
        if path.exists():
            trash = self.root / projects.TRASH
            trash.mkdir(exist_ok=True)
            path.replace(trash / path.name)
        await self.send_list()

    async def on_test_report(self, msg: dict) -> None:
        name = Path(str(msg.get("name") or "")).name
        rep, find, _ = await asyncio.to_thread(last_report, self.root, name)
        await self.send({"type": "test_report", "name": name, "report": rep, "find": find})

    # running ----------------------------------------------------------------------------

    def _busy(self) -> bool:
        return self.task is not None and not self.task.done()

    async def _start(self, name: str, coro_fn) -> None:
        if self._busy():
            await self.send(
                {"type": "test_error", "name": name, "message": "A test is already running."}
            )
            return
        self.stop = False
        self.task = asyncio.create_task(coro_fn())

    async def on_test_run(self, msg: dict) -> None:
        name = Path(str(msg.get("name") or "")).name
        await self._start(name, lambda: self._run(name, msg.get("runs")))

    async def on_test_find(self, msg: dict) -> None:
        name = Path(str(msg.get("name") or "")).name
        await self._start(name, lambda: self._find(name))

    async def on_test_stop(self, msg: dict) -> None:
        self.stop = True

    async def _load(self, name: str):
        from robotbench.testing.testfile import TestFileError, load

        try:
            return await asyncio.to_thread(load, self._path(name))
        except (TestFileError, ValueError, OSError) as e:
            await self.send(
                {
                    "type": "test_error",
                    "name": name,
                    "message": f"This test file can't be read: {e}",
                    "ended": True,
                }
            )
            return None

    def _forwarder(self, name: str):
        """A callback for worker results and the task that sends them to the page."""
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue()

        def on_result(rec: dict) -> None:
            loop.call_soon_threadsafe(queue.put_nowait, rec)

        async def forward() -> None:
            while True:
                rec = await queue.get()
                if rec is None:
                    return
                out = {k: rec.get(k) for k in RESULT_KEYS}
                await self.send({"type": "test_result", "name": name, **out})

        return on_result, queue, asyncio.create_task(forward())

    async def _run(self, name: str, runs) -> None:
        from robotbench.testing import run as runner

        spec = await self._load(name)
        if spec is None:
            return
        n = spec.runs if runs is None else max(0, int(runs))
        total = (n + 1) * (1 + len(spec.compare))
        await self.send({"type": "test_started", "name": name, "total": total, "find": False})
        on_result, queue, fwd = self._forwarder(name)
        try:
            report = await asyncio.to_thread(
                runner.run_test, spec, n, None, on_result, lambda: self.stop
            )
        except Exception as e:
            await queue.put(None)
            await fwd
            await self.send(
                {
                    "type": "test_error",
                    "name": name,
                    "message": f"The test couldn't run: {e}",
                    "ended": True,
                }
            )
            return
        await queue.put(None)
        await fwd
        stamp = datetime.now().strftime("%Y-%m-%d-%H%M%S")
        folder = self.root / "reports" / f"{stamp}-{_stem(name)}"
        await asyncio.to_thread(runner.save, report, folder / "report.json")
        await self.send({"type": "test_done", "name": name, "report": report})
        await self.send_list()

    async def _find(self, name: str) -> None:
        from robotbench.testing import run as runner
        from robotbench.testing import world as adapter
        from robotbench.testing.changes import CHANGES

        spec = await self._load(name)
        if spec is None:
            return
        rep, _, folder = await asyncio.to_thread(last_report, self.root, name)
        if folder is None:
            await self.send(
                {
                    "type": "test_error",
                    "name": name,
                    "message": "Run the test once first.",
                    "ended": True,
                }
            )
            return
        if rep and rep.get("perfect") and not rep["perfect"].get("passed"):
            await self.send(
                {
                    "type": "test_error",
                    "name": name,
                    "message": rep.get("gate") or runner.FIX_FIRST,
                    "ended": True,
                }
            )
            return
        can = adapter.supported(spec)
        total = sum(1 for c in CHANGES if c.available and c.key in can) * runner.FIND_RUNS + 1
        await self.send({"type": "test_started", "name": name, "total": total, "find": True})
        on_result, queue, fwd = self._forwarder(name)
        try:
            found = await asyncio.to_thread(
                runner.find_what_breaks, spec, runner.FIND_RUNS, None, on_result
            )
        except Exception as e:
            await queue.put(None)
            await fwd
            await self.send(
                {
                    "type": "test_error",
                    "name": name,
                    "message": f"Find what breaks it couldn't run: {e}",
                    "ended": True,
                }
            )
            return
        await queue.put(None)
        await fwd
        await asyncio.to_thread(runner.save, found, folder / "find.json")
        await self.send({"type": "test_found", "name": name, "find": found})

    # replaying a run in the Program tab -------------------------------------------------

    async def on_test_replay(self, msg: dict) -> None:
        from robotbench.studio import field, live, programs

        name = Path(str(msg.get("name") or "")).name
        label, index = str(msg.get("label") or "perfect"), int(msg.get("index") or 0)
        spec = await self._load(name)
        if spec is None:
            return
        rep, find, _ = await asyncio.to_thread(last_report, self.root, name)
        rec = find_record(rep, find, label, index)
        if rec is None:
            raise ValueError("That run isn't in the newest report. Run the test again.")
        side = compare_of(rep, label)
        if side is not None:
            spec = spec.with_program(Path(side["program"]), side.get("name"))
        prog = self.program
        match = getattr(self.sess, "match_tab", None)
        if match is not None and match.running:
            raise ValueError("A match is running in the Match tab. Stop it, then watch the run.")
        if prog.physics_folder() is None:
            raise ValueError("This project has no FLL field, so the run can't be shown.")
        await prog.stop_run()
        atts = live.attachment_key(
            [
                # A test keeps [] for an attachment with no mount, which isn't the
                # positions.yaml "mount: []" of equipment the robot pushes.
                {"file": str(a), **({"mount": m} if m else {})}
                for a, m in zip(spec.attachments, spec.mounts, strict=False)
            ]
        )
        rob = await prog.run_robot(atts)
        ref = await prog.reference()
        off = (rec.get("drawn") or {}).get("start_position") or {}
        start = field.start_from_mat(
            spec.start.x + float(off.get("x_mm", 0)),
            spec.start.y + float(off.get("y_mm", 0)),
            spec.start.heading + float(off.get("heading_deg", 0)),
            ref,
        )
        text = await asyncio.to_thread(programs.read_program, self.root, spec.program.name)
        program = live.Program(
            spec.program.name, text["kind"], text.get("text", ""), text.get("workspace")
        )
        settings = live.Settings(
            physics=True, seconds=spec.seconds, mat="field", speed=1.0, seed=int(rec["seed"])
        )
        run_id = prog.next_run
        prog.next_run += 1
        run = TestReplayRun(
            rob,
            program,
            settings,
            start,
            run_id=run_id,
            values=rec.get("drawn") or {},
            title=replay_title(spec.name, rec),
        )
        prog.start = start
        prog.position = spec.position if label == "perfect" else None
        await self.send({"type": "run_preparing", "run": run_id})
        with contextlib.suppress(Exception):
            run.field_mat = await asyncio.to_thread(prog.field_mat)
        run.field_source = lambda: prog.field_sim(rob)
        prog.run = run
        prog.runs.append(run)
        run.begin()
        prog._pump = asyncio.create_task(prog._pump_frames(run))


def find_record(rep: dict | None, find: dict | None, label: str, index: int) -> dict | None:
    """A run of the newest report: the perfect run, random run ``index``, or run ``index`` of
    a Find what breaks it change (label is the change's key)."""
    if rep is None:
        return None
    side = compare_of(rep, label)
    if side is not None:
        rep, label = side, label.partition(":")[2]
    if label == "perfect":
        return rep.get("perfect")
    if label == "random":
        return next((r for r in rep.get("runs") or [] if r.get("index") == index), None)
    for row in (find or {}).get("find_what_breaks") or []:
        if row.get("change") == label:
            return next((r for r in row.get("records") or [] if r.get("index") == index), None)
    return None


def compare_of(rep: dict | None, label: str) -> dict | None:
    """The compared program a run label like '1:random' belongs to, or None for the
    test's own program."""
    k, sep, _ = str(label).partition(":")
    if not sep or not k.isdigit():
        return None
    sides = (rep or {}).get("compare") or []
    return sides[int(k) - 1] if 0 < int(k) <= len(sides) else None


def replay_title(test: str, rec: dict) -> str:
    """What the Program tab's score box says about a replayed test run."""
    side, sep, label = str(rec.get("label") or "").rpartition(":")
    if sep:
        test = f"{test}, program {int(side) + 1}"
    if label == "perfect":
        head = f"{test}, perfect run"
    elif label == "random":
        head = f"{test}, run {rec.get('index')}"
    else:
        head = f"{test}, Find what breaks it run {rec.get('index')}"
    words = rec.get("drawn_words") or []
    return head + (": " + "; ".join(words) if words else ", no random changes")


def _replay_classes():
    """TestReplayRun needs studio.live, which loads the physics, so it's made on first use."""
    from robotbench.physics.field import RandomChanges
    from robotbench.studio import live
    from robotbench.testing.world import field_values

    class ReplayWorld(live.RunWorld):
        """The Program tab's field world reset with a test run's drawn values."""

        def __init__(self, *a, values: dict | None = None, **kw):
            super().__init__(*a, **kw)
            if self.field is None or not values:
                return
            w = self.field.world
            self.drawn = w.reset(
                self.seed,
                RandomChanges(),
                start=self.field.pose_for(self.start),
                values=field_values(w, values),
            )
            w.forget_poses()
            w.events()

    class Run(live.LiveRun):
        def __init__(self, *a, values: dict | None = None, title: str = "", **kw):
            super().__init__(*a, **kw)
            self.values = values or {}
            self.title = title

        def make_world(self):
            return ReplayWorld(
                self.robot,
                self.settings,
                self.start,
                self.field_mat,
                field=self.field_sim if self.settings.mat == "field" else None,
                seed=self.seed,
                values=self.values,
            )

        def started_message(self) -> dict:
            out = super().started_message()
            out["conditions"] = self.title
            return out

    return Run


def TestReplayRun(*a, **kw):  # noqa: N802 - a class made on first use
    global _REPLAY
    if _REPLAY is None:
        _REPLAY = _replay_classes()
    return _REPLAY(*a, **kw)


_REPLAY = None


def tab_for(sess) -> TestsTab:
    tab = getattr(sess, "tests_tab", None)
    if tab is None:
        tab = TestsTab(sess)
        sess.tests_tab = tab
    return tab


async def handle(sess, client, msg: dict) -> None:
    if client is not sess.owner:
        await client.send({"type": "locked", "message": "This project is open in another tab."})
        return
    await tab_for(sess).handle(msg)
