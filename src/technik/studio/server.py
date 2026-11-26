"""Start the studio app on 127.0.0.1 and open the browser."""

from __future__ import annotations

import os

# Placement runs in worker threads and uses small matrices. OpenBLAS's per-thread buffers
# for all cores failed to allocate in those threads on a busy machine, and one thread is
# as fast for 4x4 work. This has to be set before numpy loads.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import socket  # noqa: E402
import threading
import webbrowser
from pathlib import Path

from technik.studio import project as projects


def free_port(preferred: int) -> int:
    """``preferred`` when it's free, otherwise any free port."""
    for port in (preferred, 0):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
            except OSError:
                continue
            return s.getsockname()[1]
    raise OSError("No free port on 127.0.0.1.")


def run(project_dir: Path | None = None, port: int = 8780, open_browser: bool = True) -> None:
    import uvicorn

    from technik.studio.app import Studio, create_app

    projects.prune_recent()
    studio = Studio()
    url_path = "/"
    if project_dir is not None:
        if projects.is_project(project_dir):
            url_path = f"/?p={studio.add_root(project_dir)}"
            studio.prewarm(project_dir)
        else:
            print(f"{project_dir} isn't a project, so the start screen opens.")
    app = create_app(studio)
    port = free_port(port)
    url = f"http://127.0.0.1:{port}{url_path}"
    print(f"technik studio at {url}  (Ctrl+C to stop)")
    if open_browser:
        threading.Timer(1.0, webbrowser.open, args=(url,)).start()
    uvicorn.run(app, host="127.0.0.1", port=port, log_level="warning", ws="websockets-sansio")
