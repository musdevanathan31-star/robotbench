"""The Tests tab on the server: list a project's test files and run them with robotbench.testing.

Test files are ``tests/*.test.yaml`` in the project folder, in the format of
docs/build/testrunner.md. A run uses ``robotbench.testing.run.run_test`` in a thread, so the
runs go to worker processes the same way ``robotbench spike test`` sends them. The report is
saved as ``reports/<date>-<test>/report.json``.

Messages from the page:

    tests_list                     -> tests
    test_run   {name, runs?}       -> test_started, test_result per run, test_done
    test_stop                      stops after the runs already going

Messages to the page:

    tests         {files: [{name, title, runs, last}]}, last is the newest report summary
    test_started  {name, total}
    test_result   {name, index, label, passed, error, score, end}
    test_done     {name, summary, notes, waiting_for_physics, stopped_text, folder}
    test_error    {name, message, ended}, ended is true when the test stopped on it
"""

from __future__ import annotations

import asyncio
import contextlib
import json
from datetime import datetime
from pathlib import Path

MESSAGES = {"tests_list", "test_run", "test_stop"}
SUFFIX = ".test.yaml"


def _stem(name: str) -> str:
    return name.removesuffix(SUFFIX)


def _last_report(root: Path, name: str) -> dict | None:
    folder = root / "reports"
    if not folder.is_dir():
        return None
    stem = _stem(name)
    for d in sorted(folder.iterdir(), reverse=True):
        f = d / "report.json"
        if d.name.endswith("-" + stem) and f.is_file():
            with contextlib.suppress(OSError, ValueError):
                rep = json.loads(f.read_text(encoding="utf-8"))
                return {
                    "folder": d.name,
                    "summary": rep.get("summary"),
                    "created": rep.get("created"),
                }
    return None


def list_tests(root: Path) -> list[dict]:
    from robotbench.testing.testfile import TestFileError, load

    out = []
    folder = root / "tests"
    if not folder.is_dir():
        return out
    for p in sorted(folder.glob("*" + SUFFIX)):
        row = {"name": p.name, "title": _stem(p.name), "runs": None, "error": None}
        try:
            spec = load(p)
            row.update(title=spec.name, runs=spec.runs)
        except (TestFileError, ValueError, OSError) as e:
            row["error"] = str(e)
        row["last"] = _last_report(root, p.name)
        out.append(row)
    return out


class TestsTab:
    def __init__(self, sess):
        self.sess = sess
        self.task: asyncio.Task | None = None
        self.stop = False

    @property
    def root(self) -> Path:
        return self.sess.project.root

    async def send(self, msg: dict) -> None:
        if self.sess.owner is not None:
            await self.sess.owner.send(msg)

    async def handle(self, msg: dict) -> None:
        kind = msg.get("type")
        if kind == "tests_list":
            await self.send(
                {"type": "tests", "files": await asyncio.to_thread(list_tests, self.root)}
            )
        elif kind == "test_run":
            if self.task is not None and not self.task.done():
                await self.send(
                    {
                        "type": "test_error",
                        "name": msg.get("name"),
                        "message": "A test is already running.",
                    }
                )
                return
            self.stop = False
            self.task = asyncio.create_task(self._run(str(msg.get("name")), msg.get("runs")))
        elif kind == "test_stop":
            self.stop = True

    async def _run(self, name: str, runs) -> None:
        from robotbench.testing import run as runner
        from robotbench.testing.testfile import TestFileError, load

        path = self.root / "tests" / Path(name).name
        try:
            spec = await asyncio.to_thread(load, path)
        except (TestFileError, ValueError, OSError) as e:
            await self.send({"type": "test_error", "name": name, "message": str(e), "ended": True})
            return
        n = spec.runs if runs is None else max(0, int(runs))
        await self.send({"type": "test_started", "name": name, "total": n + 1})
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue()

        def on_result(rec: dict) -> None:
            loop.call_soon_threadsafe(queue.put_nowait, rec)

        async def forward() -> None:
            while True:
                rec = await queue.get()
                if rec is None:
                    return
                await self.send(
                    {
                        "type": "test_result",
                        "name": name,
                        **{
                            k: rec.get(k)
                            for k in ("index", "label", "passed", "error", "score", "end")
                        },
                    }
                )

        fwd = asyncio.create_task(forward())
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
                    "message": f"The test failed: {e}",
                    "ended": True,
                }
            )
            return
        await queue.put(None)
        await fwd
        stamp = datetime.now().strftime("%Y-%m-%d-%H%M%S")
        folder = self.root / "reports" / f"{stamp}-{_stem(path.name)}"
        await asyncio.to_thread(runner.save, report, folder / "report.json")
        await self.send(
            {
                "type": "test_done",
                "name": name,
                "summary": report["summary"],
                "notes": report["notes"],
                "waiting_for_physics": report["waiting_for_physics"],
                "stopped_text": report["stopped_text"],
                "folder": folder.name,
            }
        )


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
