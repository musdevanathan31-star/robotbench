"""Start the studio app and open the browser.

On 127.0.0.1 (the default) the app serves this computer only. With ``--host 0.0.0.0`` or
another address it runs in server mode: a Chromebook on the same network opens the printed
link, which carries an access key, and projects come from one projects folder.
"""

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

from robotbench.studio import project as projects

LOCAL_HOSTS = ("127.0.0.1", "localhost", "::1")
# Projects made before the package rename on November 26, 2026 live in Documents	echnik.
_OLD_PROJECTS = Path.home() / "Documents" / "technik" / "projects"
DEFAULT_PROJECTS = (
    _OLD_PROJECTS
    if _OLD_PROJECTS.exists()
    else Path.home() / "Documents" / "robotbench" / "projects"
)


def free_port(preferred: int, host: str = "127.0.0.1") -> int:
    """``preferred`` when it's free, otherwise any free port."""
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    for port in (preferred, 0):
        with socket.socket(family, socket.SOCK_STREAM) as s:
            try:
                s.bind((host, port))
            except OSError:
                continue
            return s.getsockname()[1]
    raise OSError(f"No free port on {host}.")


def lan_address() -> str:
    """This computer's address on the local network, for the printed link. Connecting a
    UDP socket sends nothing; it only picks the interface the default route uses."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
        except OSError:
            return socket.gethostbyname(socket.gethostname())


def run(
    project_dir: Path | None = None,
    port: int = 8780,
    open_browser: bool = True,
    host: str = "127.0.0.1",
) -> None:
    import uvicorn

    from robotbench.studio.app import Studio, create_app, server_studio

    projects.prune_recent()
    server = host not in LOCAL_HOSTS
    url_path = "/"
    if server:
        # The projects folder is the given project's parent, the given folder itself, or
        # Documents\robotbench\projects.
        if project_dir is not None and projects.is_project(project_dir):
            folder = Path(project_dir).resolve().parent
        elif project_dir is not None and Path(project_dir).is_dir():
            folder = Path(project_dir).resolve()
        else:
            folder = DEFAULT_PROJECTS
        folder.mkdir(parents=True, exist_ok=True)
        studio = server_studio(folder)
        open_browser = False
    else:
        studio = Studio()
    if project_dir is not None and projects.is_project(project_dir):
        url_path = f"/?p={studio.add_root(project_dir)}"
        if not server:
            # In server mode the page at / lists every project in the folder.
            studio.start_token = studio.add_root(project_dir)
        studio.prewarm(project_dir)
    elif project_dir is not None and not server:
        print(f"{project_dir} isn't a project, so the start screen opens.")
    app = create_app(studio)
    port = free_port(port, host)
    if server:
        shown = lan_address() if host in ("0.0.0.0", "::", "") else host
        sep = "&" if "?" in url_path else "?"
        url = f"http://{shown}:{port}{url_path}{sep}key={studio.server_key}"
        print("robotbench studio is running as a server for this network.")
        print(f"Open this link in Chrome on a Chromebook on the same network:\n\n    {url}\n")
        print(f"Projects are in {studio.projects_dir}.")
        print(
            "Anyone on this network who has the link can open these projects and run "
            "programs on this computer. Share it only with your team, and stop the server "
            "with Ctrl+C when you're done."
        )
    else:
        url = f"http://127.0.0.1:{port}{url_path}"
        print(f"robotbench studio at {url}  (Ctrl+C to stop)")
    if open_browser:
        threading.Timer(1.0, webbrowser.open, args=(url,)).start()
    uvicorn.run(app, host=host, port=port, log_level="warning", ws="websockets-sansio")
