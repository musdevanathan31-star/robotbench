"""Measure live runs: the time per simulated second for both driving bases, and the line
follower on the Advanced Driving Base played live in the browser.

Run with ``uv run python scripts/liveruns_timing.py`` for the server measurements, and add
``--browser`` (with ``uv run --with playwright``) for the browser run. It needs the LDraw
library.

The server part runs each driving base's line follower on the line oval for 10 simulated
seconds at "As fast as possible" with physics on, and for 2 simulated seconds with physics
off, and prints the wall time per simulated second. That time counts the program, the world
step, the sensor reads and the frame recording, and leaves out building the world.
The browser part starts ``robotbench studio`` on a new Advanced Driving Base project, runs the
line follower at 1x and reports how long 30 simulated seconds took to play and how fast
the simulation ran.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
BASES = [
    ("Compact driving base", EXAMPLES / "spike" / "driving-base-simple.tdl.yaml", "line-follow.py"),
    (
        "Advanced Driving Base",
        EXAMPLES / "spike" / "advanced-driving-base" / "robot.tdl.yaml",
        "adb-line-follow.py",
    ),
]
SECONDS = 10.0
SECONDS_KINEMATIC = 2.0  # the kinematic model is slow on the Advanced Driving Base


def server() -> None:
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import live

    cat = default_catalog()
    for name, model, program in BASES:
        rob = live.load_robot(model, cat, None)
        src = (EXAMPLES / "programs" / program).read_text(encoding="utf-8")
        for physics in (True, False):
            secs = SECONDS if physics else SECONDS_KINEMATIC
            settings = live.Settings(physics=physics, seconds=secs, mat="line-oval", speed=0)
            run = live.LiveRun(
                rob, live.Program(program, "python", src), settings, live.line_start(rob)
            )
            t0 = time.perf_counter()
            run.begin()
            run.thread.join()
            wall = time.perf_counter() - t0
            per = 1 / run.rate() if run.rate() else float("nan")
            print(
                f"{name}, physics {'on' if physics else 'off'}: {per:.3f} s per simulated second "
                f"({run.rate():.2f}x real time), {len(rob.mech.bodies)} bodies, "
                f"{len(run.frames)} frames, {wall:.1f} s in all with the world build"
            )


def browser() -> int:
    from playwright.sync_api import Error as PlaywrightError
    from playwright.sync_api import sync_playwright

    from robotbench.studio import project as projects

    tmp = tempfile.mkdtemp()
    proj = projects.new_project(tmp, "Live timing", "advanced-driving-base")
    shutil.copy(EXAMPLES / "programs" / "adb-line-follow.py", proj.root / "programs")
    proc = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "robotbench.cli",
            "studio",
            str(proj.root),
            "--port",
            "0",
            "--no-browser",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env={**os.environ, "PYTHONUNBUFFERED": "1"},
    )
    try:
        url = None
        for line in proc.stdout:
            m = re.search(r"(http://127\.0\.0\.1:\d+/\S*)", line)
            if m:
                url = m.group(1)
                break
        with sync_playwright() as pw:
            try:
                b = pw.chromium.launch()
            except PlaywrightError:
                b = pw.chromium.launch(channel="msedge")
            page = b.new_page(viewport={"width": 1280, "height": 600})
            page.goto(url)
            page.wait_for_function(
                "window.studioTiming && window.studioTiming.sceneShownMs !== null", timeout=90_000
            )
            page.click('[data-tab="program"]')
            page.wait_for_timeout(1000)
            page.click("#pg-details-btn")  # run settings are in the Details panel
            page.click("#run-settings-button")
            page.select_option("#set-mat", "line-oval")
            page.click("#pg-details-btn")
            page.wait_for_timeout(3000)
            page.click("#run-go")
            t0 = time.time()
            page.wait_for_function(
                "window.liveTiming.run && window.liveTiming.run.frames > 0", timeout=120_000
            )
            first = time.time() - t0
            t1 = time.time()
            page.wait_for_function(
                "window.liveTiming.run && window.liveTiming.run.done "
                "&& window.liveTiming.run.played >= window.liveTiming.run.simT - 0.05",
                timeout=300_000,
            )
            run = page.evaluate("window.liveTiming.run")
            played = time.time() - t1
            print(
                f"Browser, Advanced Driving Base line follower at 1x: first frame {first:.1f} s "
                f"after Run, {run['simT']:.1f} simulated seconds played in {played:.1f} s, "
                f"simulation at {run['rate']:.2f}x real time, {run['frames']} frames"
            )
            b.close()
    finally:
        proc.terminate()
        proc.wait(10)
        projects.forget(proj.root)
    return 0


if __name__ == "__main__":
    if "--browser" in sys.argv:
        sys.exit(browser())
    server()
