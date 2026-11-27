"""Run a test: one run in perfect conditions, then N runs with random changes.

The perfect run goes first. If it fails, the random runs don't run: the program has to
work on a perfect robot and a perfect table before random changes can say anything about
it, and the report's ``gate`` says so in a sentence for the student.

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

# What Find what breaks it suggests for each change that fails runs, in words a 9-year-old
# FLL student uses. One suggestion per change; edit them here.
SUGGESTIONS = {
    "dusty_wheels": "Try a slower speed, or speed up and slow down gently.",
    "one_wheel_slips": "Try a slower speed, or speed up and slow down gently.",
    "dusty_mat": "Try a slower speed, or speed up and slow down gently.",
    "bumpy_mat": "Try a slower speed.",
    "start_position": "Square the robot against the wall or a jig before each run.",
    "wobbly_gears": (
        "Move the arm the last few degrees from the same side every time, or use fewer gears."
    ),
    "worn_tires": "Stop on a line or against the wall, not after a set distance.",
    "table_not_level": "Use the gyro to drive straight.",
    "low_battery": "Drive slower, so the motors have power left over.",
    "room_light": (
        "Check the light reading on this table before each match, "
        "or use a bigger gap between black and white."
    ),
    "mission_models": "Line up on the model or a line near it, not on a distance from home.",
    "bendy_beams": "Make long arms stiffer with a second beam.",
}

PERFECT = "even with a perfect robot and a perfect table"
FIX_FIRST = "Fix the program first, then test random changes."


def gate_text(perfect: dict | None) -> str | None:
    """What the student reads when the perfect run fails, or None when it passes."""
    if perfect is None or perfect.get("passed"):
        return None
    if perfect.get("error"):
        return f"Your program stops with an error {PERFECT}. {FIX_FIRST}"
    failed = next((c for c in perfect.get("checks") or [] if c.get("result") == "fail"), None)
    kind = (failed or {}).get("kind")
    if kind == "score":
        pts, need, m = failed.get("points", 0), failed.get("at_least", 0), failed.get("mission")
        head = (
            f"Your program misses {m}"
            if not pts
            else f"Your program gets {pts:g} points on {m}, not {need:g},"
        )
    elif kind == "total":
        pts, need = failed.get("points", 0), failed.get("at_least", 0)
        head = f"Your program scores {pts:g} points, not {need:g},"
    elif kind == "robot_end":
        head = f"The robot ends {_cm(failed.get('distance_mm', 0))} from the spot"
    elif kind == "no_tip":
        head = "The robot tips over"
    elif kind == "robot_in_home":
        head = "The robot ends outside home"
    else:
        head = "Your program fails"
    return f"{head} {PERFECT}. {FIX_FIRST}"


def _cm(mm: float) -> str:
    cm = round(float(mm) / 10)
    return "less than 1 cm" if cm < 1 else f"{cm} cm"


def far_text(mm: float) -> str:
    """'Ended up to 4 cm from where the perfect run ended'."""
    if round(mm / 10) < 1:
        return "Ended less than 1 cm from where the perfect run ended"
    return f"Ended up to {_cm(mm)} from where the perfect run ended"


def _off_mm(rec: dict, perfect: dict | None) -> float | None:
    """How far the run's end is from the perfect run's end, in mm."""
    a, b = rec.get("end"), (perfect or {}).get("end")
    if not a or not b:
        return None
    return round(((a["x_mm"] - b["x_mm"]) ** 2 + (a["y_mm"] - b["y_mm"]) ** 2) ** 0.5, 1)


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
            raise RuntimeError("Match tests can't run yet.")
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

    Jobs run in worker processes even when there is one job, so the server process never
    builds a field. Only workers=1 runs them here. If a worker process dies (most often
    from running out of memory), the jobs it had not finished run again with half as many
    workers, down to one job at a time in this process.
    """
    in_process = workers == 1  # asked for, as with --workers 1
    workers = pick_workers(len(jobs), workers)
    results: dict[int, dict] = {}
    stopped = False
    while len(results) < len(jobs) and not stopped:
        todo = [k for k in range(len(jobs)) if k not in results]
        if in_process:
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
            in_process = workers == 1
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
    """Run the test and return its report.

    The perfect run of each program goes first. A program whose perfect run fails gets no
    random runs. With ``compare`` in the test, each program's runs are labeled with its
    place in the list ("1:perfect", "1:random"), and the main program's are not.
    """
    runs = spec.runs if runs is None else runs
    t0 = time.perf_counter()
    sides = [spec] + [spec.with_program(prog, name) for name, prog in spec.compare]
    perfect = Settings.preset_only("perfect-conditions")
    first = [(s, perfect, run_seed(spec, 0), 0, _tag(k, "perfect")) for k, s in enumerate(sides)]
    done, stopped = _pool(first, workers, on_result, should_stop)
    by_label = {r["label"]: r for r in done}
    second = []
    for k, s in enumerate(sides):
        p = by_label.get(_tag(k, "perfect"))
        if p is not None and p["passed"]:
            second += [
                (s, spec.settings, run_seed(spec, i), i, _tag(k, "random"))
                for i in range(1, runs + 1)
            ]
    rest: list[dict] = []
    if second and not stopped:
        rest, stopped = _pool(second, workers, on_result, should_stop)

    def side(k: int) -> tuple[dict | None, list[dict]]:
        recs = [r for r in rest if r["label"] == _tag(k, "random")]
        return by_label.get(_tag(k, "perfect")), recs

    perfect_rec, random_recs = side(0)
    if stopped and perfect_rec is None:
        stopped_text = "Stopped during the perfect run"
    elif stopped:
        stopped_text = f"Stopped after {len(random_recs)} of {runs} runs"
    else:
        stopped_text = None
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
        "gate": gate_text(perfect_rec),
        "stopped": stopped,
        "stopped_text": stopped_text,
        "summary": summarize(perfect_rec, random_recs, spec),
        "elapsed_seconds": round(time.perf_counter() - t0, 1),
        "workers": pick_workers(max(1, len(second)), workers),
    }
    if spec.compare:
        report["program_name"] = spec.program_name or spec.program.stem
        report["compare"] = []
        for k, (name, prog) in enumerate(spec.compare, 1):
            p, rr = side(k)
            report["compare"].append(
                {
                    "name": name,
                    "program": str(prog),
                    "label": _tag(k, ""),
                    "perfect": p,
                    "runs": rr,
                    "gate": gate_text(p),
                    "summary": summarize(p, rr, sides[k]),
                }
            )
        report["side_by_side"] = side_by_side(report)
    return report


def _tag(k: int, label: str) -> str:
    """The label of a run of program k in a comparison: k 0 is the test's own program."""
    return label if k == 0 else f"{k}:{label}"


def side_by_side(report: dict) -> str:
    """'Without the gyro: 7 of 10. With the gyro: 9 of 10.'"""
    rows = [(report.get("program_name"), report.get("perfect"), report.get("runs") or [])]
    rows += [(c["name"], c.get("perfect"), c.get("runs") or []) for c in report["compare"]]
    parts = []
    for name, p, rr in rows:
        if p is not None and not p.get("passed"):
            parts.append(f"{name}: fails the perfect run.")
        else:
            parts.append(f"{name}: {sum(1 for r in rr if r['passed'])} of {len(rr)}.")
    return " ".join(parts)


def find_what_breaks(
    spec, runs_each: int = FIND_RUNS, workers: int | None = None, on_result: Callable | None = None
) -> dict:
    """Run the test runs_each times with each random change on its own at A lot, and list
    the changes by how many runs failed. Changes the physics doesn't apply yet are listed
    as waiting for physics and not run.

    A perfect run goes first. If it fails, nothing else runs and ``gate`` says why. Each
    row gives how far its runs ended from the perfect run's end, a suggestion for that
    change, and the failing run that ended farthest off (``watch``)."""
    from robotbench.testing import world as adapter

    t0 = time.perf_counter()
    can = adapter.supported(spec)
    keys = [c.key for c in CHANGES if c.available and c.key in can]
    waiting = [
        {
            "change": c.key,
            "name": c.name,
            "text": f"{c.name} doesn't do anything yet"
            if c.available
            else f"{c.name} isn't in the app yet",
        }
        for c in CHANGES
        if c.key not in keys
    ]
    first, _ = _pool(
        [(spec, Settings.preset_only("perfect-conditions"), run_seed(spec, 0), 0, "perfect")],
        workers,
        on_result,
        None,
    )
    perfect = first[0] if first else None
    gate = gate_text(perfect)
    if gate:
        return {
            "find_what_breaks": [],
            "not_run": waiting,
            "perfect": perfect,
            "gate": gate,
            "elapsed_seconds": round(time.perf_counter() - t0, 1),
        }
    jobs = []
    for n, key in enumerate(keys):
        s = spec.settings.only(key)
        for i in range(1, runs_each + 1):
            jobs.append((spec, s, run_seed(spec, 50_000 + n * 100 + i), i, key))
    records, _ = _pool(jobs, workers, on_result, None)
    rows = []
    for key in keys:
        recs = [r for r in records if r["label"] == key]
        for r in recs:
            r["off_mm"] = _off_mm(r, perfect)
        failed = [r for r in recs if not r["passed"]]
        offs = [r["off_mm"] for r in recs if r.get("off_mm") is not None]
        far = max(offs) if offs else None
        worst = max(failed, key=lambda r: r.get("off_mm") or 0.0) if failed else None
        rows.append(
            {
                "change": key,
                "name": BY_KEY[key].name,
                "failed": len(failed),
                "runs": len(recs),
                "text": f"{BY_KEY[key].name}, {len(failed)} of {len(recs)} failed",
                "far_mm": far,
                "far_text": None if far is None else far_text(far),
                "tip": SUGGESTIONS.get(key) if failed else None,
                "watch": worst["index"] if worst else None,
                "records": recs,
            }
        )
    rows.sort(key=lambda r: (-r["failed"], -(r["far_mm"] or 0.0), keys.index(r["change"])))
    return {
        "find_what_breaks": rows,
        "not_run": waiting,
        "perfect": perfect,
        "gate": None,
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
    if spec.start.area:
        notes.append(
            f"The start area {spec.start.area} isn't checked yet. "
            "The run starts from the start position's spot."
        )
    if spec.start.arms:
        notes.append("Arm angles at the start aren't set yet.")
    if spec.variants or spec.referee_setup not in ("random", "none", ""):
        notes.append("Tests always set up the mission models exactly, on the usual field.")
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
