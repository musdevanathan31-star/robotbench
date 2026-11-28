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
    tab,
    owner: _Owner,
    root: Path,
    name: str,
    seed: int,
    seconds: float,
    random_changes: bool,
    offset: tuple[float, float, float] | None = None,
):
    """Pick the start position and press Run, as the page does. ``offset`` (x mm, y mm,
    heading degrees) moves the robot from the position first, as a hand placement would.
    Returns the position, the finished LiveRun (or None) and the message when the run was
    refused."""
    from robotbench.studio import programs

    owner.messages.clear()
    pos = find_position(root, name)
    await tab.on_position_pick({"name": pos["name"]})
    if offset is not None:
        tab.start = await _shifted_start(tab, pos, offset)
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


async def _shifted_start(tab, pos: dict, offset: tuple[float, float, float]):
    """The start position moved by ``offset`` (x mm, y mm, heading degrees) on the mat."""
    from robotbench.studio import field

    dx, dy, dh = offset
    ref = await tab.reference()
    return field.start_from_mat(
        float(pos.get("x") or 0) + dx,
        float(pos.get("y") or 0) + dy,
        float(pos.get("heading") or 0) + dh,
        ref,
    )


# --- hand placement spread ------------------------------------------------------------------

SPREAD_MM = 5.0  # how far a hand placement can be off, in x and in y
SPREAD_DEG = 2.0  # and in heading
SPREAD_TRIES = 20  # draws per run before giving up on a start the robot fits in


async def _draw_offset(tab, pos: dict, rng, max_mm: float, max_deg: float):
    """A random offset within the limits that puts the robot in no wall or mission model,
    as a student placing it by hand can't, and how many draws were refused for that."""
    refused = 0
    for _ in range(SPREAD_TRIES):
        off = (
            rng.uniform(-max_mm, max_mm),
            rng.uniform(-max_mm, max_mm),
            rng.uniform(-max_deg, max_deg),
        )
        tab.start = await _shifted_start(tab, pos, off)
        if not await tab.check_start():
            return off, refused
        refused += 1
    return None, refused


def _spread_row(k: int, off, res: dict, target: int | None = None) -> dict:
    """One spread run. It passes when it scores at least ``target``, the unshifted run's
    points for the mission, and ends in home. ``full`` says whether it scored the mission's
    full points, bonuses included."""
    m = res.get("mission") or {}
    pts, full = m.get("points"), m.get("full_points")
    need = target if target is not None else full
    return {
        "run": k,
        "offset": None
        if off is None
        else {"x_mm": round(off[0], 2), "y_mm": round(off[1], 2), "heading_deg": round(off[2], 2)},
        "points": pts,
        "full": bool(full) and pts is not None and pts >= full,
        "in_home": m.get("in_home"),
        "passed": need is not None and pts is not None and pts >= need and bool(m.get("in_home")),
        "end_pose": m.get("end_pose"),
        "main_problem": m.get("main_problem"),
    }


def _spread_block(
    rows: list[dict],
    n: int,
    seed: int,
    max_mm: float,
    max_deg: float,
    refused: int,
    target: int | None = None,
) -> dict:
    """What the spread runs add up to: how many passed (at least ``target`` points, the
    unshifted run's, and in home), scored full points, and ended in home, and the worst run
    (fewest points, then not in home)."""
    ran = [r for r in rows if r["points"] is not None]
    worst = min(ran, key=lambda r: (r["points"], bool(r["in_home"])), default=None)
    return {
        "runs": n,
        "seed": seed,
        "max_mm": max_mm,
        "max_deg": max_deg,
        "target_points": target,
        "full_points": sum(r["full"] for r in rows),
        "in_home": sum(bool(r["in_home"]) for r in rows),
        "passed": sum(r["passed"] for r in rows),
        "not_run": n - len(ran),
        "refused_draws": refused,
        "worst": worst,
        "list": rows,
    }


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
    spread: int = 0,
    spread_mm: float = SPREAD_MM,
    spread_deg: float = SPREAD_DEG,
) -> list[dict]:
    """Run one start position ``times`` times with the same seed on one Program tab, as
    pressing Run again does: the second run reuses the field world, reset by the seed. The
    runs go to ``<out_dir>/<slug>``, then ``<slug>-2`` and so on.

    With ``spread``, that many more runs follow, each from the start position moved at
    random by up to ``spread_mm`` in x and in y and ``spread_deg`` in heading, as placing
    the robot by hand does. The moves come from the seed, so they repeat. These runs go to
    ``<out_dir>/<slug>-spread/01`` and so on, and the first run's result.json gets a
    ``spread`` block with the counts and the worst run."""
    import random

    from robotbench.studio import field

    root = Path(root)
    phys = field.physics_folder(Path(str(_settings(root).get("environment"))))
    sampler = score_sampler(phys, samples_every) if samples_every else contextlib.nullcontext()

    async def one(tab, owner, out: Path, offset=None) -> dict:
        t0 = time.perf_counter()
        pos, run, refused, error = None, None, None, None
        try:
            pos, run, refused = await _run_position(
                tab, owner, root, name, seed, seconds, random_changes, offset
            )
        except Exception as e:  # report the failure in the table
            error = f"The run failed: {e}"
            traceback.print_exc()
        return _finish(root, out, name, seed, pos, run, refused, error, t0)

    async def go() -> list[dict]:
        tab, owner = _make_tab(root)
        results = []
        for k in range(times):
            out = Path(out_dir) / (slug(name) + (f"-{k + 1}" if k else ""))
            results.append(await one(tab, owner, out))
        if spread > 0 and results:
            folder = Path(out_dir) / (slug(name) + "-spread")
            shutil.rmtree(folder, ignore_errors=True)
            pos = find_position(root, name)
            rng = random.Random(f"spread {seed} {slug(pos['name'])}")
            rows, refused = [], 0
            # A spread run passes on the points the unshifted run scored for the mission.
            target = (results[0].get("mission") or {}).get("points")
            for k in range(1, spread + 1):
                await tab.on_position_pick({"name": pos["name"]})
                off, n_refused = await _draw_offset(tab, pos, rng, spread_mm, spread_deg)
                refused += n_refused
                if off is None:
                    rows.append(
                        {
                            **_spread_row(k, None, {}),
                            "main_problem": (
                                f"No start in the spread fits the robot in {SPREAD_TRIES} draws."
                            ),
                        }
                    )
                    continue
                res = await one(tab, owner, folder / f"{k:02d}", off)
                rows.append(_spread_row(k, off, res, target))
            first = results[0]
            first.setdefault("mission", {})["spread"] = _spread_block(
                rows, spread, seed, spread_mm, spread_deg, refused, target
            )
            path = Path(out_dir) / slug(name) / "result.json"
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(first, indent=2), encoding="utf-8")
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
    spread: int = 0,
    spread_mm: float = SPREAD_MM,
    spread_deg: float = SPREAD_DEG,
) -> dict:
    """Run one start position and write ``<out_dir>/<slug>/trace.json`` and ``result.json``,
    then the ``spread`` runs ``run_repeated`` describes. Returns the result as saved."""
    return run_repeated(
        root,
        name,
        out_dir,
        1,
        seed,
        seconds,
        random_changes,
        samples_every,
        spread,
        spread_mm,
        spread_deg,
    )[0]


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
            job.get("spread", 0),
            job.get("spread_mm", SPREAD_MM),
            job.get("spread_deg", SPREAD_DEG),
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
    spread: int = 0,
    spread_mm: float = SPREAD_MM,
    spread_deg: float = SPREAD_DEG,
) -> list[dict]:
    """Run each start position in its own worker process, at most ``workers`` at a time.
    Each process builds its own field world, so a run never sees another run's field. A
    position's spread runs go in the same process, after its own run."""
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
            "spread": spread,
            "spread_mm": spread_mm,
            "spread_deg": spread_deg,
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


def spread_cell(m: dict) -> str:
    """The spread runs in one cell: how many scored the unshifted run's points and ended in
    home, how many scored full points and how many ended in home, and the worst run with its
    offset."""
    s = m.get("spread")
    if not s:
        return ""
    target = s.get("target_points")
    need = f"{target} or more points" if target is not None else "full points"
    text = (
        f"{s['passed']} of {s['runs']} scored {need} and ended in home "
        f"({s['full_points']} with full points, {s['in_home']} in home)"
    )
    w = s.get("worst")
    if w and not w.get("passed"):
        off = w.get("offset") or {}
        home = "in home" if w.get("in_home") else "not in home"
        text += (
            f". Worst: run {w['run']}, {w['points']} points, {home}, moved "
            f"x {off.get('x_mm', 0):+.1f} mm, y {off.get('y_mm', 0):+.1f} mm, "
            f"heading {off.get('heading_deg', 0):+.1f} degrees"
        )
    if s.get("not_run"):
        text += f". {s['not_run']} didn't run"
    return text


def summary_table(results: list[dict]) -> str:
    spread = any((r.get("mission") or {}).get("spread") for r in results)
    head = "| Run | Points | Total | Events | Ended in home | Main problem |"
    rule = "|---|---|---|---|---|---|"
    if spread:
        head += " Hand placement |"
        rule += "---|"
    rows = [head, rule]
    for r in results:
        m = r.get("mission") or {}
        pts = m.get("points")
        full = m.get("full_points")
        points = f"{pts} of {full}" if pts is not None and full is not None else "not run"
        home = {True: "Yes", False: "No"}.get(m.get("in_home"), "")
        cells = [
            m.get("position"),
            points,
            m.get("total", ""),
            _events_cell(m),
            home,
            m.get("main_problem"),
        ]
        if spread:
            cells.append(spread_cell(m))
        rows.append("| " + " | ".join(_cell(v) for v in cells) + " |")
    return "\n".join(rows) + "\n"


def write_summary(results: list[dict], out_dir: Path, seed: int) -> Path:
    stamp = time.strftime("%B %d, %Y at %H:%M").replace(" 0", " ")
    s = next(
        (
            (r.get("mission") or {}).get("spread")
            for r in results
            if (r.get("mission") or {}).get("spread")
        ),
        None,
    )
    placement = (
        f" Hand placement: {s['runs']} more runs per start position, each moved at random by "
        f"up to {s['max_mm']:g} mm in x and y and {s['max_deg']:g} degrees in heading."
        if s
        else ""
    )
    text = (
        f"# BIOGLOW mission runs\n\nRun on {stamp} with seed {seed}, physics on, no random "
        f"changes.{placement}\n\n" + summary_table(results)
    )
    path = Path(out_dir) / "summary.md"
    path.write_text(text, encoding="utf-8")
    return path


# --- the arm's start position --------------------------------------------------------------
#
# A BIOGLOW run with an arm starts with the arm turned up ``arm_start`` degrees from its pose
# in the attachment file, as the handout's start picture shows (missions.yaml, and
# ``arm_start`` in examples/fll/bioglow/handouts/make_handouts.py). The field world sets the
# robot down with the arm at its file pose, so before the program starts the run turns the arm
# motor until the arm is at ``arm_start``, lets it settle, and zeroes that motor's encoder. The
# program's motor degrees then count from the start position the handout shows.

ARM_TOLERANCE_DEG = 1.0  # close enough to arm_start
ARM_SHORT_DEG = 3.0  # farther than this from arm_start, the run says the arm is blocked
ARM_SPEED = 300.0  # deg/s of the arm motor while it turns to the start position
ARM_MOVE_S = 6.0  # longest time for one move toward arm_start
ARM_SETTLE_S = 0.5
ARM_TRIES = 4


def run_arm_start(run: dict) -> float | None:
    """The arm_start of a run in missions.yaml: degrees the arm is turned up from its pose in
    the building steps. A run with arm moves and no arm_start starts with the arm turned up 90
    degrees. None for a run without arm moves. make_handouts.py's ``arm_start`` uses the same
    rule."""
    if run.get("arm_start") is not None:
        return float(run["arm_start"])
    return 90.0 if any("arm" in st for st in run.get("route") or []) else None


def arm_start_of(pos: dict | None) -> float | None:
    """The arm_start of a start position. A BIOGLOW start position saved before positions.yaml
    kept arm_start gets it from its run in missions.yaml, matched by name and program."""
    if not pos:
        return None
    if "arm_start" in pos:
        return None if pos["arm_start"] is None else float(pos["arm_start"])
    from robotbench.studio import project

    try:
        f = project.examples_dir() / project.BIOGLOW / "handouts" / "missions.yaml"
        missions = project._yaml().load(f.read_text(encoding="utf-8")) or {}
    except Exception:
        return None
    for key, m in missions.items():
        runs = m.get("runs") or []
        for i, run in enumerate(runs, 1):
            name = f"{m.get('code', key.upper())} {run.get('name', i)}"
            program = f"{key}_run{i}.llsp3" if len(runs) > 1 else f"{key}.llsp3"
            if name == pos.get("name") and program == pos.get("program"):
                return run_arm_start(run)
    return None


class ArmProbe:
    """The arm a motor turns, read from the robot's mechanism.

    ``port`` and ``motor`` are the arm motor's hub port and part. ``arm`` is the attachment
    part (instance, body) that moves farthest when the motor turns, the part make_handouts.py
    measures the arm by. ``base`` is the hub, which the arm angle is measured against.
    ``axis`` is the arm's axle in the hub's frame, pointing so that a positive turn raises the
    arm. ``up_per_motor`` is arm degrees per SPIKE motor degree: 28/36 x 12/20 = 0.467 on the
    lift arm, negative when positive motor degrees lower the arm. ``rel0`` is the arm's
    rotation in the hub's frame at the file pose."""

    def __init__(self, port, motor, arm, base, axis, up_per_motor, rel0):
        self.port, self.motor, self.arm, self.base = port, motor, arm, base
        self.axis, self.up_per_motor, self.rel0 = axis, up_per_motor, rel0


_PROBES: dict = {}


def _rel(base_pose, arm_pose):
    return base_pose[:3, :3].T @ arm_pose[:3, :3]


def _turn_about(d, axis) -> float:
    """Signed degrees of the rotation matrix ``d`` about ``axis``."""
    import math

    import numpy as np

    w = 0.5 * np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]])
    c = (float(np.trace(d)) - 1.0) / 2.0
    return math.degrees(math.atan2(float(w @ axis), c))


def arm_probe(robot, hub) -> ArmProbe | None:
    """Turn each hub motor 10 degrees in the kinematic model and keep the one that moves an
    attachment part farthest. None when no motor moves an attachment, or the robot has no
    hub."""
    import numpy as np

    from robotbench.solve.kinematics import KinematicWorld

    key = (id(robot.mech), tuple(sorted((p, m.part_id) for p, m in hub.motors.items())))
    cached = _PROBES.get(key)
    if cached is not None and cached[0] is robot.mech:
        return cached[1]
    asm, mech = robot.asm, robot.mech
    hubs = [i.id for i in asm.placed() if i.part.kind == "hub"]
    atts = [
        (i.id, i.part.bodies[0].name)
        for i in asm.placed()
        if re.match(r"att\d+/", str(i.id)) and i.part.bodies and not i.hidden
    ]
    atts = [a for a in atts if a in mech.group_of]
    probe = None
    if hubs and atts:
        base = (hubs[0], asm.instances[hubs[0]].part.bodies[0].name)
        farthest = 2.0  # LDU an attachment part must move for 10 motor degrees
        for port, m in sorted(hub.motors.items()):
            kw = KinematicWorld(mech)
            if m.part_id not in kw.drives:
                continue
            before = {a: kw.body_pose(*a) for a in atts}
            b0 = kw.body_pose(*base)
            # The hub turns the kinematic model by minus the encoder's change, so -10 here is
            # +10 SPIKE degrees.
            kw.step(1.0, {m.part_id: -10.0})
            after = {a: kw.body_pose(*a) for a in atts}
            moved = {a: float(np.linalg.norm(after[a][:3, 3] - before[a][:3, 3])) for a in atts}
            tip = max(moved, key=moved.get)
            if moved[tip] <= farthest:
                continue
            rel0 = _rel(b0, before[tip])
            d = _rel(kw.body_pose(*base), after[tip]) @ rel0.T
            w = 0.5 * np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]])
            if np.linalg.norm(w) < 1e-6:
                continue
            axis = w / np.linalg.norm(w)
            turned = _turn_about(d, axis)
            # LDraw y points down, so the tip rises when its y gets smaller.
            if after[tip][1, 3] > before[tip][1, 3]:
                axis, turned = -axis, -turned
            farthest = moved[tip]
            probe = ArmProbe(port, m.part_id, tip, base, axis, turned / 10.0, rel0)
    _PROBES[key] = (mech, probe)
    return probe


def arm_angle(world, probe: ArmProbe) -> float:
    """Degrees the arm is turned up from its file pose, measured against the hub."""
    d = _rel(world.body_pose(*probe.base), world.body_pose(*probe.arm)) @ probe.rel0.T
    return _turn_about(d, probe.axis)


class ZeroedMotorWorld:
    """A dynamic hub world seen with some motors' angles shifted, so a hub encoder zeroed
    after the arm turned to its start position reads 0 there. Everything else goes to the
    world unchanged."""

    def __init__(self, world, offsets: dict[str, float]):
        self.__dict__["_world"] = world
        self.__dict__["_offsets"] = dict(offsets)

    def __getattr__(self, name):
        return getattr(self.__dict__["_world"], name)

    def __setattr__(self, name, value):
        setattr(self._world, name, value)

    def step(self, dt, refs):
        off = self._offsets
        # A ref can carry more than (angle, speed), such as the flag of a braking motor
        # (``MujocoWorld.step``), so only the angle is shifted.
        self._world.step(dt, {k: (r[0] + off.get(k, 0.0), *r[1:]) for k, r in refs.items()})

    def motor_angle(self, motor):
        a, v = self._world.motor_angle(motor)
        return a - self._offsets.get(motor, 0.0), v


def _zero_motor(hub, m) -> None:
    """Zero the motor's encoder where it stands, as the program's 0."""
    world = hub.world
    dynamic = getattr(world, "dynamic", False) and m.part_id in getattr(world, "_act", {})
    raw = m.measured if (dynamic and m.measured is not None) else m.position
    if dynamic:
        offsets = {}
        if isinstance(world, ZeroedMotorWorld):
            offsets, world = dict(world._offsets), world._world
        offsets[m.part_id] = offsets.get(m.part_id, 0.0) + raw
        hub.world = ZeroedMotorWorld(world, offsets)
        m.measured, m.measured_speed = 0.0, 0.0
    m.offset += raw
    m.position, m.velocity, m.goal = 0.0, 0.0, 0.0
    m.mode, m.command_done = "stop", True


def start_arm(run) -> dict | None:
    """Turn the arm of a LiveRun to the start position's arm_start (``run.meta``), let it
    settle, zero the arm motor's encoder, and start the hub's clock from 0. Runs after
    ``LiveRun._prepare`` and before the program. Returns what it did, for result.json, or
    None when the run has no arm_start or the robot has no arm."""
    from robotbench.spike.hub import TICK, VirtualHub

    up = (run.meta or {}).get("arm_start")
    hub = run.hub
    if up is None or hub is None:
        return None
    probe = arm_probe(run.robot, hub)
    if probe is None:
        return None
    m = hub.motors[probe.port]
    world = hub.world
    tick = VirtualHub.tick  # the hub's own tick, without the run's frames and checks
    at_file = arm_angle(world, probe)
    dynamic = getattr(world, "dynamic", False)
    for _ in range(ARM_TRIES):
        err = float(up) - arm_angle(world, probe)
        if abs(err) <= ARM_TOLERANCE_DEG:
            break
        if not dynamic:
            # The kinematic model turns the arm in one step, 100 times faster than hub ticks.
            # It turns by minus the encoder's change, as in VirtualHub.tick.
            deg = err / probe.up_per_motor
            t = max(1.0, abs(deg) / 90.0)
            world.step(t, {m.part_id: -deg / t}, max_deg=10.0)
            continue
        m.run_to_position(m.position + err / probe.up_per_motor, ARM_SPEED)
        end = hub.time + ARM_MOVE_S
        while not m.command_done and hub.time < end - 1e-9:
            tick(hub)
        if not m.command_done:  # stalled: hold where the arm stopped
            if m.measured is not None:
                m.position = m.measured
            m.stop()
        for _ in range(int(round(ARM_SETTLE_S / TICK))):
            tick(hub)
    if m.measured is not None:
        m.position = m.measured  # hold the arm where it settled
    at_start = arm_angle(world, probe)
    short = float(up) - at_start
    if abs(short) > ARM_SHORT_DEG and hasattr(run, "_app_line"):
        way = "up" if short > 0 else "down"
        run._app_line(
            f"The arm can't turn {way} to its start position. It stopped {abs(short):.0f} "
            f"degrees short, because a part of the robot is in the way."
        )
    _zero_motor(hub, m)
    # The program's clock, trace and the run's event times start now.
    hub.time, hub.ticks = 0.0, 0
    tr = hub.trace
    for lst in (tr.times, tr.poses, tr.pose_times, tr.events, *tr.motors.values()):
        lst.clear()
    rw = run.world
    if rw is not None:
        if getattr(rw, "field", None) is not None:
            rw.field.world.events()  # nothing from the arm's move
        rw.event_t0 = float(getattr(rw.hub_world, "time", 0.0))
    return {
        "arm_start": float(up),
        "port": probe.port,
        "at_file_pose": round(at_file, 1),
        "at_start": round(at_start, 1),
        "reached": abs(short) <= ARM_SHORT_DEG,
        "arm_per_motor": round(probe.up_per_motor, 3),
    }
