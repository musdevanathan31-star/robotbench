"""Run a test: one run in perfect conditions, then N runs with random changes.

Each run goes to a worker process, one per CPU core, and builds its own world, so runs
share nothing. A run is fully described by its seed and its settings, and ``replay`` runs
it again from a report record with the same drawn values.

The report is a plain mapping that goes to JSON as it is. Its layout is in
docs/build/testrunner.md.
"""

from __future__ import annotations

import os
import statistics
import time
import traceback
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor, as_completed
from concurrent.futures.process import BrokenProcessPool
from datetime import UTC, datetime
from pathlib import Path

from robotbench.testing.changes import BY_KEY, CHANGES, OFF, Settings, describe, draw

FIND_RUNS = 5  # runs per change in "Find what breaks it"


# --- one run ------------------------------------------------------------------------------


def run_one(spec, settings: Settings, seed: int, index: int = 0, label: str = "random") -> dict:
    """Run the test once with the given settings and seed. Never raises: an error in the
    model or the program is recorded in the run and fails it."""
    from robotbench.testing import checks as chk
    from robotbench.testing import world as adapter

    t0 = time.perf_counter()
    drawn = draw(settings, seed, adapter.mission_models(spec))
    rec: dict = {
        "index": index,
        "label": label,
        "seed": seed,
        "levels": {k: v for k, v in settings.levels.items() if v != OFF},
        "drawn": drawn,
        "drawn_words": [describe(k, v) for k, v in drawn.items()],
        "applied": [],
        "waiting_for_physics": [],
        "end": None,
        "max_tilt_deg": None,
        "score": None,
        "checks": [],
        "passed": False,
        "error": None,
    }
    try:
        if spec.kind == "match":
            raise RuntimeError("Match tests need match runs from the FLL environment work (M16).")
        built = adapter.build(spec, drawn, seed=seed)
        rec["applied"], rec["waiting_for_physics"] = built.applied, built.waiting
        off = drawn.get("start_position", {"x_mm": 0.0, "y_mm": 0.0, "heading_deg": 0.0})
        adapter.place(
            built,
            spec,
            spec.start.x + off["x_mm"],
            spec.start.y + off["y_mm"],
            spec.start.heading + off["heading_deg"],
        )
        rec["start"] = adapter.pose(built, spec)
        hub = built.hub
        worst = [0.0]
        original = hub.tick

        def tick():
            original()
            worst[0] = max(worst[0], adapter.tilt_deg(built))

        hub.tick = tick
        _run_program(spec.program, hub, spec.seconds)
        rec["sim_seconds"] = round(hub.time, 3)
        rec["end"] = adapter.pose(built, spec)
        rec["max_tilt_deg"] = round(worst[0], 2)
        scored, why = chk.score(spec, built)
        if scored is not None:
            rec["score"] = scored.get("total")
            rec["missions"] = scored.get("missions")
        rec["checks"] = chk.evaluate(spec.checks, rec["end"], worst[0], scored, why)
        rec["passed"] = all(c["result"] != "fail" for c in rec["checks"])
    except Exception as e:
        rec["error"] = f"{type(e).__name__}: {e}"
        rec["traceback"] = traceback.format_exc(limit=6)
    rec["wall_seconds"] = round(time.perf_counter() - t0, 2)
    return rec


def _run_program(program: Path, hub, seconds: float) -> None:
    if program.suffix.lower() in (".llsp3", ".llsp", ".blocks", ".txt"):
        from robotbench.spike.blocks.run import run_blocks_file

        run_blocks_file(program, hub, seconds)
        return
    from robotbench.spike.runner import run_program

    run_program(program.read_text(encoding="utf-8"), hub, str(program), seconds, settle=0.0)


def _job(args):
    return run_one(*args)


# --- many runs ----------------------------------------------------------------------------


def run_seed(spec, i: int) -> int:
    """Seed of run i (0 is the perfect-conditions run)."""
    return int(spec.seed) * 100_000 + i


def _pool(
    jobs: list[tuple],
    workers: int | None,
    on_result: Callable | None,
    should_stop: Callable[[], bool] | None,
) -> tuple[list[dict], bool]:
    """Run jobs in worker processes. Returns the records in job order and whether it
    stopped early.

    If a worker process dies (most often from running out of memory), the jobs it had
    not finished run again with half as many workers, down to one job at a time in this
    process.
    """
    workers = pick_workers(len(jobs), workers)
    results: dict[int, dict] = {}
    stopped = False
    while len(results) < len(jobs) and not stopped:
        todo = [k for k in range(len(jobs)) if k not in results]
        if workers == 1:
            for k in todo:
                if should_stop and should_stop():
                    stopped = True
                    break
                results[k] = _job(jobs[k])
                if on_result:
                    on_result(results[k])
            break
        try:
            stopped = _pool_once(jobs, todo, workers, results, on_result, should_stop)
        except BrokenProcessPool:
            workers = max(1, workers // 2)
    return [results[k] for k in sorted(results)], stopped


def _pool_once(jobs, todo, workers, results, on_result, should_stop) -> bool:
    stopped = False
    saved = {v: os.environ.get(v) for v in THREAD_VARS}
    # One math-library thread per worker: the workers already fill the cores, and each
    # OpenBLAS thread reserves its own buffers.
    os.environ.update({v: "1" for v in THREAD_VARS})
    try:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            futs = {ex.submit(_job, jobs[k]): k for k in todo}
            try:
                for f in as_completed(futs):
                    results[futs[f]] = f.result()
                    if on_result:
                        on_result(results[futs[f]])
                    if should_stop and should_stop():
                        stopped = True
                        break
            except KeyboardInterrupt:
                stopped = True
            if stopped:
                for f in futs:
                    f.cancel()
    finally:
        for v, old in saved.items():
            if old is None:
                os.environ.pop(v, None)
            else:
                os.environ[v] = old
    return stopped


THREAD_VARS = ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")
WORKER_MB = 700  # memory one worker needs for the compact driving base, with headroom


def pick_workers(jobs: int, asked: int | None = None) -> int:
    """Worker processes for a number of jobs: the number asked for, or one per CPU core,
    no more than the jobs and no more than the free memory holds."""
    if asked:
        return max(1, min(asked, jobs))
    n = min(os.cpu_count() or 1, jobs)
    free = _free_memory_mb()
    if free is not None:
        n = min(n, max(1, int(free // WORKER_MB)))
    return max(1, n)


def _free_memory_mb() -> float | None:
    """Memory that new processes can still commit, in MB, or None if unknown."""
    try:
        if os.name == "nt":
            import ctypes

            class Status(ctypes.Structure):
                _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [
                    (n, ctypes.c_ulonglong)
                    for n in ("phys", "avail_phys", "page", "avail_page", "virt", "avail_virt", "x")
                ]

            s = Status()
            s.length = ctypes.sizeof(Status)
            if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s)):
                return None
            return min(s.avail_phys, s.avail_page) / 2**20
        pages = os.sysconf("SC_AVPHYS_PAGES") * os.sysconf("SC_PAGE_SIZE")
        return pages / 2**20
    except (OSError, ValueError, AttributeError):
        return None


def run_test(
    spec,
    runs: int | None = None,
    workers: int | None = None,
    on_result: Callable | None = None,
    should_stop: Callable[[], bool] | None = None,
) -> dict:
    """Run the test and return its report."""
    runs = spec.runs if runs is None else runs
    t0 = time.perf_counter()
    perfect = Settings.preset_only("perfect-conditions")
    jobs = [(spec, perfect, run_seed(spec, 0), 0, "perfect")]
    jobs += [(spec, spec.settings, run_seed(spec, i), i, "random") for i in range(1, runs + 1)]
    n_workers = pick_workers(len(jobs), workers)
    records, stopped = _pool(jobs, n_workers, on_result, should_stop)
    perfect_rec = next((r for r in records if r["label"] == "perfect"), None)
    random_recs = [r for r in records if r["label"] == "random"]
    report = {
        "report": 0.1,
        "created": datetime.now(UTC).isoformat(timespec="seconds"),
        "test": spec.to_dict(),
        "file": str(spec.path) if spec.path else None,
        "inputs": _inputs(spec),
        "random_changes": spec.settings.summary(),
        "waiting_for_physics": _waiting(spec.settings, spec),
        "notes": _notes(spec),
        "perfect": perfect_rec,
        "runs": random_recs,
        "stopped": stopped,
        "stopped_text": f"Stopped after {len(random_recs)} of {runs} runs" if stopped else None,
        "summary": summarize(perfect_rec, random_recs, spec),
        "elapsed_seconds": round(time.perf_counter() - t0, 1),
        "workers": n_workers,
    }
    return report


def find_what_breaks(
    spec, runs_each: int = FIND_RUNS, workers: int | None = None, on_result: Callable | None = None
) -> dict:
    """Run the test runs_each times with each random change on its own at A lot, and list
    the changes by how many runs failed. Changes the physics doesn't apply yet are listed
    as waiting for physics and not run."""
    from robotbench.testing import world as adapter

    t0 = time.perf_counter()
    can = adapter.supported(spec)
    keys = [c.key for c in CHANGES if c.available and c.key in can]
    jobs = []
    for n, key in enumerate(keys):
        s = spec.settings.only(key)
        for i in range(1, runs_each + 1):
            jobs.append((spec, s, run_seed(spec, 50_000 + n * 100 + i), i, key))
    records, _ = _pool(jobs, workers, on_result, None)
    rows = []
    for key in keys:
        recs = [r for r in records if r["label"] == key]
        failed = sum(1 for r in recs if not r["passed"])
        rows.append(
            {
                "change": key,
                "name": BY_KEY[key].name,
                "failed": failed,
                "runs": len(recs),
                "text": f"{BY_KEY[key].name}, {failed} of {len(recs)} failed",
                "records": recs,
            }
        )
    rows.sort(key=lambda r: (-r["failed"], keys.index(r["change"])))
    waiting = [
        {
            "change": c.key,
            "name": c.name,
            "text": f"{c.name}, waiting for physics"
            if c.available
            else f"{c.name}, not available yet",
        }
        for c in CHANGES
        if c.key not in keys
    ]
    return {
        "find_what_breaks": rows,
        "not_run": waiting,
        "elapsed_seconds": round(time.perf_counter() - t0, 1),
    }


def replay(spec, record: dict) -> dict:
    """Run a recorded run again with its seed and settings."""
    s = Settings.preset_only("perfect-conditions")
    s.numbers = spec.settings.numbers
    s.levels.update(record.get("levels") or {})
    return run_one(
        spec, s, int(record["seed"]), int(record.get("index", 0)), record.get("label", "random")
    )


# --- report pieces ------------------------------------------------------------------------


def summarize(perfect: dict | None, runs: list[dict], spec) -> dict:
    scores = [r["score"] for r in runs if r.get("score") is not None]
    passed = sum(1 for r in runs if r["passed"])
    per_check = []
    for k, c in enumerate(spec.checks):
        res = [r["checks"][k]["result"] for r in runs if len(r["checks"]) > k]
        per_check.append(
            {
                "label": c.label(),
                "passed": res.count("pass"),
                "failed": res.count("fail"),
                "skipped": res.count("skipped"),
                "runs": len(runs),
            }
        )
    ends = [r["end"] for r in runs if r.get("end")]
    out = {
        "perfect": None
        if perfect is None
        else {
            "passed": perfect["passed"],
            "score": perfect.get("score"),
            "text": ("Passed" if perfect["passed"] else "Failed")
            + (f", score {perfect['score']:g}" if perfect.get("score") is not None else ""),
        },
        "random": {
            "passed": passed,
            "runs": len(runs),
            "pass_rate": round(passed / len(runs), 4) if runs else None,
            "text": f"{passed} of {len(runs)} passed",
            "score": None
            if not scores
            else {
                "lowest": min(scores),
                "middle": statistics.median(scores),
                "highest": max(scores),
            },
            "errors": sum(1 for r in runs if r.get("error")),
        },
        "checks": per_check,
        "end_positions": {
            "perfect": perfect.get("end") if perfect else None,
            "runs": [
                {"index": r["index"], "passed": r["passed"], **r["end"]}
                for r in runs
                if r.get("end")
            ],
            "spread_mm": _spread(ends),
        },
    }
    if perfect and perfect["passed"] and passed < len(runs):
        out["advice"] = (
            "Passes in perfect conditions and fails with random changes. "
            "Run Find what breaks it to see which change causes the failures."
        )
    return out


def _spread(ends: list[dict]) -> dict | None:
    if not ends:
        return None
    xs, ys = [e["x_mm"] for e in ends], [e["y_mm"] for e in ends]
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    far = max(((x - mx) ** 2 + (y - my) ** 2) ** 0.5 for x, y in zip(xs, ys, strict=True))
    return {
        "mean_x_mm": round(mx, 2),
        "mean_y_mm": round(my, 2),
        "x_range_mm": round(max(xs) - min(xs), 2),
        "y_range_mm": round(max(ys) - min(ys), 2),
        "farthest_from_mean_mm": round(far, 2),
    }


def _waiting(settings: Settings, spec=None) -> list[str]:
    from robotbench.testing import world as adapter

    can = adapter.supported(spec)
    return [BY_KEY[k].name for k, v in settings.levels.items() if v != OFF and k not in can]


def _notes(spec) -> list[str]:
    notes = []
    if spec.attachments:
        notes.append("Attachments are listed but not loaded yet. The run uses the model alone.")
    if spec.start.area:
        notes.append(
            f"The start area {spec.start.area} isn't checked yet. "
            "The run uses the start x, y and heading."
        )
    if spec.start.arms:
        notes.append("Arm angles at the start aren't set yet.")
    if spec.variants or spec.referee_setup not in ("random", "none", ""):
        notes.append("Referee setup and variants need the FLL environment work (M16).")
    return notes


def _inputs(spec) -> dict:
    import hashlib

    out = {}
    for name in ("model", "program", "field"):
        p = getattr(spec, name)
        if p is not None and p.is_file():
            out[name] = {"path": str(p), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
    return out


def save(report: dict, path: str | Path) -> Path:
    import json

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, indent=1), encoding="utf-8")
    return path
