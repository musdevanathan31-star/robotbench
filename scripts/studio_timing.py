"""Measure the studio's browser load time and model text edit time with Playwright.

Run with ``uv run --with playwright python scripts/studio_timing.py``. It needs the LDraw
library, and uses Playwright's Chromium when it's installed and Microsoft Edge when it isn't.

The script makes an Advanced Driving Base project in a temporary folder, starts
``robotbench studio`` on it, opens the page in headless Chromium and reads
``window.studioTiming`` from ``studio.js``. It prints the time from page navigation to the
scene drawn, then the time from each edit sent to its result drawn, and the time from the
last keystroke (which adds the page's 500 ms wait). It exits with 1 when the load takes
5 s or more or an edit takes 1 s or more.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
import time

from playwright.sync_api import Error as PlaywrightError
from playwright.sync_api import sync_playwright

from robotbench.studio import project as projects

LOAD_TARGET = 5.0
EDIT_TARGET = 1.0
WARMUP = 3.0  # the build notes measure with the server started 3 s before the page

# Each edit replaces the first text with the second. The color edits load a new mesh.
EDITS = [
    (
        "front_frame_pin_1: {part: pin-3-bush, color: red}",
        "front_frame_pin_1: {part: pin-3-bush, color: blue}",
    ),
    (
        "front_frame_pin_1: {part: pin-3-bush, color: blue}",
        "front_frame_pin_1: {part: pin-3-bush, color: red}",
    ),
    ("# step 1 (page 4)", "# Step 1 (page 4)"),
    ("# Step 1 (page 4)", "# step 1 (page 4)"),
]


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        proj = projects.new_project(tmp, "Timing")
        server = subprocess.Popen(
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
            for line in server.stdout:
                m = re.search(r"(http://127\.0\.0\.1:\d+/\S*)", line)
                if m:
                    url = m.group(1)
                    break
            if url is None:
                print("The server didn't start.")
                return 1
            time.sleep(WARMUP)
            return measure(url)
        finally:
            server.terminate()
            server.wait(10)
            projects.forget(proj.root)


def measure(url: str) -> int:
    failed = False
    with sync_playwright() as pw:
        try:
            browser = pw.chromium.launch()
        except PlaywrightError:
            # No Playwright Chromium for this Playwright version, so use the installed Edge.
            browser = pw.chromium.launch(channel="msedge")
        page = browser.new_page(viewport={"width": 1400, "height": 900})
        page.goto(url)
        page.wait_for_function(
            "window.studioTiming && window.studioTiming.sceneShownMs !== null", timeout=60_000
        )
        load = page.evaluate("window.studioTiming.sceneShownMs") / 1000
        parts = page.evaluate("window.studioTiming.partsLoaded")
        print(f"Load: {load:.2f} s from navigation to the scene drawn, {parts} meshes")
        failed |= load >= LOAD_TARGET

        for i, (old, new) in enumerate(EDITS):
            count = page.evaluate("window.studioTiming.edits.length")
            typed = page.evaluate(
                """([old, nw]) => {
                    const cm = document.querySelector('.CodeMirror').CodeMirror;
                    const text = cm.getValue();
                    if (!text.includes(old)) return null;
                    cm.setValue(text.replace(old, nw));
                    return performance.now();
                }""",
                [old, new],
            )
            if typed is None:
                print(f"Edit {i + 1}: text not found in the model file.")
                return 1
            page.wait_for_function(f"window.studioTiming.edits.length > {count}", timeout=30_000)
            sent = page.evaluate(f"window.studioTiming.edits[{count}]") / 1000
            total = (page.evaluate("performance.now()") - typed) / 1000
            print(
                f"Edit {i + 1}: {sent:.2f} s from edit sent to drawn, "
                f"{total:.2f} s from the keystroke"
            )
            failed |= sent >= EDIT_TARGET
            page.wait_for_timeout(800)
        browser.close()
    print("Over target." if failed else "Both targets met.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
