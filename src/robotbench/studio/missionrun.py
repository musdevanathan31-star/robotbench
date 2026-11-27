"""Run BIOGLOW start positions headlessly, the way the Program tab runs them.

``robotbench mission run "M01 push bar"`` makes a new BIOGLOW project in a temp folder with
the starter (or uses ``--project``), picks the start position, and runs its program with
physics on the field. The run goes through ``program_tab.ProgramTab``: ``on_position_pick``
then ``on_run_start``, with a session that has no browser. So the robot, its attachments
and mounts, the field world, the seed, the scoring and "What went wrong" are the ones the
app gives for the same start position and seed.

Each run writes a folder with ``trace.json`` (the Program tab's saved-run format, which
``robotbench mission video`` reads) and ``result.json``: the Program tab's result plus a
``mission`` block with the score per mission, the event lines, the end pose, whether the
robot ended in home, the score over time and the main problem in one line.

With ``all``, the runs go to worker processes, at most 6 at a time, and a summary table is
written to ``summary.md`` and printed. docs/build/missions.md describes the commands.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import re
import shutil
import tempfile
import time
import traceback
from pathlib import Path
from types import SimpleNamespace

MAX_WORKERS = 6
SCORE_EVERY_S = 0.25  # how often the score over time is sampled, in simulated seconds
DEFAULT_SECONDS = 30.0
RUN_TIMEOUT_S = 1800.0


# --- the project and its start positions ---------------------------------------------------


def new_bioglow_project(parent: Path) -> Path:
    """A new BIOGLOW project in ``parent``, made by the app's starter. It's left off the
    app's recent projects list."""
    from robotbench.studio import project

    proj = project.new_project(parent, "BIOGLOW mission runs", robot="bioglow")
    with contextlib.suppress(Exception):
        project.forget(str(proj.root))
    return proj.root


def positions(root: Path) -> list[dict]:
    from robotbench.studio import project

    return project.read_positions(root)


def find_position(root: Path, name: str) -> dict:
    """The start position named ``name``. Case and extra spaces don't matter, and a unique
    start of a name ("M01") is enough."""
    rows = positions(root)
    norm = lambda s: re.sub(r"\s+", " ", str(s)).strip().lower()  # noqa: E731
    want = norm(name)
    exact = [r for r in rows if norm(r["name"]) == want]
    if exact:
        return exact[0]
    starts = [r for r in rows if norm(r["name"]).startswith(want)]
    if len(starts) == 1:
        return starts[0]
    names = ", ".join(r["name"] for r in rows)
    if not starts:
        raise KeyError(f"There's no start position called {name}. The project has: {names}.")
    raise KeyError(
        f"{name} matches more than one start position: " + ", ".join(r["name"] for r in starts)
    )


def slug(name: str) -> str:
    s = re.sub(r"\(.*?\)", "", name)
    s = re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")
    return s[:60] or "run"


def mission_id(name: str) -> str | None:
    m = re.match(r"\s*(M\d\d)", name.upper())
    return m.group(1) if m else None


# --- full points of a mission, from the environment's scoring ------------------------------


def _count(patterns, bodies) -> int:
    import fnmatch

    pats = patterns if isinstance(patterns, list) else [patterns]
    return sum(1 for b in bodies if any(fnmatch.fnmatchcase(b, str(p)) for p in pats))


def _item_max(item: dict, bodies) -> int:
    if not isinstance(item, dict):
        return 0
    if "points_each" in item:
        return int(item["points_each"]) * _count(item.get("count", []), bodies)
    if "points" in item:
        return int(item["points"])
    if "one_of" in item:
        return max((_item_max(x, bodies) for x in item["one_of"]), default=0)
    return 0


def full_points(environment: Path, bodies) -> dict[str, int]:
    """Each mission's full points from environment.yaml's ``score`` lists: ``points``,
    ``points_each`` times the bodies the count matches, the best ``one_of`` branch. The
    opposing team's M07 bonus is included."""
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load((environment / "environment.yaml").read_text(encoding="utf-8"))
    out = {}
    for m in data.get("missions") or []:
        out[str(m["id"])] = sum(_item_max(i, bodies) for i in m.get("score") or [])
    return out


# --- one run --------------------------------------------------------------------------------


class _Owner:
    """The browser side of the session: it keeps every message the tab sends."""

    def __init__(self):
        self.messages: list[dict] = []

    async def send(self, msg: dict) -> None:
        self.messages.append(msg)

    def last(self, kind: str) -> dict | None:
        return next((m for m in reversed(self.messages) if m.get("type") == kind), None)


@contextlib.contextmanager
def score_sampler(environment: Path, every: float = SCORE_EVERY_S):
    """Sample the score while runs play: after a frame at least ``every`` simulated seconds
    after the last sample, score the field as it stands with the run's events so far. It
    reads the field and the events the run already took, so the run plays the same. Each
    run keeps its samples ``[t, total, {mission: points}, [condition texts passed],
    {mission: why it scores 0}]`` in ``run.score_samples``."""
    from robotbench.environment.load import load
    from robotbench.environment.scoring import score, summary
    from robotbench.physics.fieldstate import field_events
    from robotbench.studio import live

    env = load(environment).env
    original = live.LiveRun._frame

    def frame(self, force: bool = False, final: bool = False) -> None:
        original(self, force=force, final=final)
        world, hub = self.world, self.hub
        if world is None or hub is None or getattr(world, "field", None) is None:
            return
        samples = self.__dict__.setdefault("score_samples", [])
        t = float(hub.time)
        if samples and t + 1e-9 < samples[-1][0] + every and not final:
            return
        try:
            fs = world.field.world.field_state()
            s = summary(score(env, fs, field_events(list(world.events))))
        except Exception:  # the samples are for the video; the run goes on without them
            return
        passed = [
            f"{m['id']} {c['text']}"
            for m in s["list"]
            for c in m["conditions"]
            if c.get("passed") and c.get("points")
        ]
        zeroed = {m["id"]: m["zeroed"] for m in s["list"] if m.get("zeroed")}
        samples.append(
            [
                round(t, 3),
                s["total"],
                {k: v for k, v in s["missions"].items() if v},
                passed,
                zeroed,
            ]
        )

    live.LiveRun._frame = frame
    try:
        yield
    finally:
        live.LiveRun._frame = original


def _make_tab(root: Path):
    """A Program tab on the project, in a session with no browser."""
    from robotbench.parts.catalog import default_catalog
    from robotbench.studio import project as projects
    from robotbench.studio.meshes import MeshStore
    from robotbench.studio.program_tab import ProgramTab

    proj = projects.Project(root.resolve(), "BIOGLOW mission runs", _settings(root))
    owner = _Owner()
    catalog = default_catalog()
    sess = SimpleNamespace(project=proj, owner=owner, catalog=catalog, meshes=MeshStore(catalog))
    return ProgramTab(sess), owner


async def _run_position(
    tab, owner: _Owner, root: Path, name: str, seed: int, seconds: float, random_changes: bool
):
    """Pick the start position and press Run, as the page does. Returns the position, the
    finished LiveRun (or None) and the message when the run was refused."""
    from robotbench.studio import programs

    owner.messages.clear()
    pos = find_position(root, name)
    await tab.on_position_pick({"name": pos["name"]})
    if not pos.get("program"):
        raise RuntimeError(f"{pos['name']} has no program.")
    data = programs.read_program(root, pos["program"])
    msg = {
        "type": "run_start",
        "name": pos["program"],
        "kind": data["kind"],
        "text": data.get("text", ""),
        "workspace": data.get("workspace"),
        "settings": {
            "physics": True,
            "seconds": seconds,
            "mat": "field",
            "random_changes": random_changes,
            "speed": 0,
            "seed": seed,
        },
    }
    before = tab.run
    await tab.on_run_start(msg)
    refused = owner.last("run_refused")
    if refused is not None or tab.run is None or tab.run is before:
        why = (refused or {}).get("message") or "The run didn't start."
        return pos, None, why
    t0 = time.perf_counter()
    while owner.last("run_done") is None:
        if time.perf_counter() - t0 > RUN_TIMEOUT_S:
            tab.run.stop()
            raise TimeoutError(f"{pos['name']} didn't finish in {RUN_TIMEOUT_S:.0f} s.")
        await asyncio.sleep(0.05)
    # The Program tab keeps the run in runs/recent after run_done. Let it finish.
    if tab._pump is not None:
        with contextlib.suppress(Exception):
            await asyncio.wait_for(tab._pump, 120)
    return pos, tab.run, None


def _main_problem(res: dict) -> str:
    """The main problem of a run in one line, in the score box's words."""
    m = res["mission"]
    if m.get("error"):
        return m["error"]
    if m.get("refused"):
        return m["refused"]
    got, full = m.get("points"), m.get("full_points")
    causes = m.get("went_wrong") or []
    if got is not None and full and got >= full:
        if not m.get("in_home"):
            return "Scored in full. The robot didn't end in home."
        return "None. Scored in full and ended in home."
    failed = m.get("failed") or []
    parts = []
    if causes:
        parts.append(causes[0].get("text", "").rstrip("."))
    if failed:
        parts.append("Not done: " + failed[0])
    if res.get("reason") not in ("finished", None):
        parts.append(f"Program ended: {res.get('reason')}")
    return ". ".join(p for p in parts if p) + "." if parts else "No cause found."


def _finish(root: Path, out: Path, name: str, seed: int, pos, run, refused, error, t0) -> dict:
    """Save the run in ``out`` with the ``mission`` block in result.json. Called right
    after the run, while the field world still holds the run's end."""
    from robotbench.studio import field, live

    if out.exists():
        shutil.rmtree(out)
    settings = _settings(root)
    env_folder = Path(str(settings.get("environment")))
    phys = field.physics_folder(env_folder)
    pos = pos or {"name": name}
    mid = mission_id(pos["name"])
    mission: dict = {
        "position": pos["name"],
        "id": mid,
        "seed": seed,
        "error": error,
        "refused": refused,
        "environment_folder": str(env_folder),
        "physics_folder": str(phys) if phys else None,
        "docks": field.project_docks(settings, env_folder),
        "mission_models": _mission_models(phys, mid),
        "wall_s": round(time.perf_counter() - t0, 1),
    }
    if run is None:
        out.mkdir(parents=True, exist_ok=True)
        res = {
            "program": pos.get("program"),
            "reason": "error" if error else "refused",
            "mission": mission,
        }
        mission["main_problem"] = _main_problem(res)
        (out / "result.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
        return res
    run.save(out, glb=False, packed=False)
    res = json.loads((out / "result.json").read_text(encoding="utf-8"))
    score = run.score or {}
    fw = run.world.field.world if run.world is not None and run.world.field is not None else None
    end = None
    bodies: list[str] = []
    if fw is not None:
        x, y, h = fw.pose_of("robot")
        end = {"x_mm": round(x, 1), "y_mm": round(y, 1), "heading_deg": round(h, 1)}
        with contextlib.suppress(Exception):
            bodies = list(fw.field_state().bodies)
    full = full_points(phys, bodies) if phys is not None else {}
    this = next((m for m in score.get("list") or [] if m.get("id") == mid), None)
    failed = [c.get("text") for c in (this or {}).get("conditions") or [] if not c.get("passed")]
    mission.update(
        {
            "name": this.get("name") if this else None,
            "points": (score.get("missions") or {}).get(mid) if mid else None,
            "full_points": full.get(mid) if mid else None,
            "total": score.get("total"),
            "missions": {k: v for k, v in (score.get("missions") or {}).items() if v},
            "full_points_all": full,
            "conditions": this.get("conditions") if this else None,
            "failed": failed,
            "in_home": score.get("in_home"),
            "end_pose": end,
            "events": live.group_events(run.event_log),
            "went_wrong": run.went_wrong,
            "score_timeline": run.__dict__.get("score_samples", []),
            "robot_problems": run.robot.problems,
            "seconds": run.result.seconds if run.result else None,
            "run_wall_s": round(run.result.wall, 1) if run.result else None,
            "sim_rate": round(run.rate(), 3),
        }
    )
    res["mission"] = mission
    mission["main_problem"] = _main_problem(res)
    (out / "result.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    return res


def run_repeated(
    root: str | Path,
    name: str,
    out_dir: str | Path,
    times: int = 1,
    seed: int = 1,
    seconds: float = DEFAULT_SECONDS,
    random_changes: bool = False,
    samples_every: float | None = SCORE_EVERY_S,
) -> list[dict]:
    """Run one start position ``times`` times with the same seed on one Program tab, as
    pressing Run again does: the second run reuses the field world, reset by the seed. The
    runs go to ``<out_dir>/<slug>``, then ``<slug>-2`` and so on."""
    from robotbench.studio import field

    root = Path(root)
    phys = field.physics_folder(Path(str(_settings(root).get("environment"))))
    sampler = score_sampler(phys, samples_every) if samples_every else contextlib.nullcontext()

    async def go() -> list[dict]:
        tab, owner = _make_tab(root)
        results = []
        for k in range(times):
            out = Path(out_dir) / (slug(name) + (f"-{k + 1}" if k else ""))
            t0 = time.perf_counter()
            pos, run, refused, error = None, None, None, None
            try:
                pos, run, refused = await _run_position(
                    tab, owner, root, name, seed, seconds, random_changes
                )
            except Exception as e:  # report the failure in the table
                error = f"The run failed: {e}"
                traceback.print_exc()
            results.append(_finish(root, out, name, seed, pos, run, refused, error, t0))
        return results

    with sampler:
        return asyncio.run(go())


def run_one(
    root: str | Path,
    name: str,
    out_dir: str | Path,
    seed: int = 1,
    seconds: float = DEFAULT_SECONDS,
    random_changes: bool = False,
    samples_every: float | None = SCORE_EVERY_S,
) -> dict:
    """Run one start position and write ``<out_dir>/<slug>/trace.json`` and ``result.json``.
    Returns the result as saved."""
    return run_repeated(root, name, out_dir, 1, seed, seconds, random_changes, samples_every)[0]


def _mission_models(environment: Path | None, mid: str | None) -> list[str]:
    """The field models a mission scores, from environment.yaml."""
    if environment is None or not mid:
        return []
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load((environment / "environment.yaml").read_text(encoding="utf-8"))
    for m in data.get("missions") or []:
        if str(m.get("id")) == mid:
            return [str(x) for x in m.get("models") or []]
    return []


def _settings(root: Path) -> dict:
    from robotbench.studio import project as projects

    return projects._yaml().load((Path(root) / "project.yaml").read_text(encoding="utf-8")) or {}


# --- many runs ------------------------------------------------------------------------------


def _worker(job: dict) -> dict:
    """One run in a worker process, on its own copy of the project, because picking a
    start position writes project.yaml and positions.yaml."""
    work = Path(tempfile.mkdtemp(prefix="mission-run-"))
    try:
        root = work / "project"
        shutil.copytree(job["root"], root, ignore=shutil.ignore_patterns("runs"))
        (root / "runs").mkdir(exist_ok=True)
        return run_one(
            root,
            job["name"],
            job["out"],
            job["seed"],
            job["seconds"],
            job["random_changes"],
            job["samples_every"],
        )
    finally:
        shutil.rmtree(work, ignore_errors=True)


def run_many(
    root: Path,
    names: list[str],
    out_dir: Path,
    seed: int = 1,
    seconds: float = DEFAULT_SECONDS,
    random_changes: bool = False,
    workers: int = MAX_WORKERS,
    samples_every: float | None = SCORE_EVERY_S,
    on_result=None,
) -> list[dict]:
    """Run each start position in its own worker process, at most ``workers`` at a time.
    Each process builds its own field world, so a run never sees another run's field."""
    from concurrent.futures import ProcessPoolExecutor, as_completed

    jobs = [
        {
            "root": str(root),
            "name": n,
            "out": str(out_dir),
            "seed": seed,
            "seconds": seconds,
            "random_changes": random_changes,
            "samples_every": samples_every,
        }
        for n in names
    ]
    results: dict[str, dict] = {}
    n = max(1, min(workers, MAX_WORKERS, len(jobs)))
    with ProcessPoolExecutor(max_workers=n) as pool:
        futs = {pool.submit(_worker, j): j["name"] for j in jobs}
        for f in as_completed(futs):
            name = futs[f]
            try:
                r = f.result()
            except Exception as e:
                r = {
                    "mission": {
                        "position": name,
                        "error": f"The worker failed: {e}",
                        "main_problem": f"The worker failed: {e}",
                    }
                }
            results[name] = r
            if on_result is not None:
                on_result(r)
    return [results[n] for n in names]


# --- the summary table ----------------------------------------------------------------------


def _cell(text) -> str:
    return str(text if text is not None else "").replace("|", "/").replace("\n", " ")


def _events_cell(m: dict, limit: int = 3) -> str:
    lines = [e[1] if isinstance(e, list) else str(e) for e in m.get("events") or []]
    if not lines:
        return "None"
    more = f" (+{len(lines) - limit} more)" if len(lines) > limit else ""
    return "; ".join(lines[:limit]) + more


def summary_table(results: list[dict]) -> str:
    rows = [
        "| Run | Points | Total | Events | Ended in home | Main problem |",
        "|---|---|---|---|---|---|",
    ]
    for r in results:
        m = r.get("mission") or {}
        pts = m.get("points")
        full = m.get("full_points")
        points = f"{pts} of {full}" if pts is not None and full is not None else "not run"
        home = {True: "Yes", False: "No"}.get(m.get("in_home"), "")
        rows.append(
            "| "
            + " | ".join(
                _cell(v)
                for v in (
                    m.get("position"),
                    points,
                    m.get("total", ""),
                    _events_cell(m),
                    home,
                    m.get("main_problem"),
                )
            )
            + " |"
        )
    return "\n".join(rows) + "\n"


def write_summary(results: list[dict], out_dir: Path, seed: int) -> Path:
    stamp = time.strftime("%B %d, %Y at %H:%M").replace(" 0", " ")
    text = (
        f"# BIOGLOW mission runs\n\nRun on {stamp} with seed {seed}, physics on, no random "
        f"changes.\n\n" + summary_table(results)
    )
    path = Path(out_dir) / "summary.md"
    path.write_text(text, encoding="utf-8")
    return path
