"""Checks on a finished run, and the hook into environment scoring.

Each check gives "pass", "fail" or "skipped". A skipped check doesn't count against the
run, and the report says why it was skipped. Score, total and robot-in-home checks need a
field that is an FLL environment folder. With a mat image they are skipped.

The scoring hook calls ``robotbench.environment.scoring.score_run(field, world, hub)``. It
returns None for a mat image, or a mapping with ``total`` (points) and ``missions`` (mission
id to points), and ``in_home`` (True or False) when the world reports where the robot ended.
"""

from __future__ import annotations

import math


def score(spec, built) -> tuple[dict | None, str | None]:
    """The run's score from the environment package, or (None, reason) without it."""
    try:
        from robotbench.environment import scoring  # type: ignore[import-not-found]
    except ImportError:
        return None, "The app can't score runs on this computer yet."
    fn = getattr(scoring, "score_run", None)
    if fn is None:
        return None, "The app can't score runs on this computer yet."
    try:
        out = fn(spec.field, built.world, built.hub)
    except Exception as e:  # a scoring bug shouldn't lose the rest of the run
        return None, f"Scoring failed: {e}"
    if out is None:
        return None, "This mat has no missions to score."
    return dict(out), None


def evaluate(
    checks, end: dict, max_tilt: float, scored: dict | None, why_no_score: str | None
) -> list[dict]:
    out = []
    for c in checks:
        p = c.params
        r = {"kind": c.kind, "label": c.label()}
        if c.kind == "robot_end":
            dist = math.hypot(end["x_mm"] - p["x"], end["y_mm"] - p["y"])
            r.update(
                result="pass" if dist <= p["within_mm"] else "fail",
                detail=f"ended {dist:.0f} mm from the point",
                distance_mm=round(dist, 2),
            )
        elif c.kind == "no_tip":
            r.update(
                result="pass" if max_tilt < p["max_tilt_deg"] else "fail",
                detail=f"leaned up to {max_tilt:.0f} degrees",
            )
        elif scored is None:
            r.update(result="skipped", detail=why_no_score or "No score for this run.")
        elif c.kind == "score":
            pts = float((scored.get("missions") or {}).get(p["mission"], 0))
            r.update(
                result="pass" if pts >= p["at_least"] else "fail",
                detail=f"{pts:g} points",
                points=pts,
                mission=p["mission"].upper(),
                at_least=p["at_least"],
            )
        elif c.kind == "total":
            pts = float(scored.get("total", 0))
            r.update(
                result="pass" if pts >= p["at_least"] else "fail",
                detail=f"{pts:g} points",
                points=pts,
                at_least=p["at_least"],
            )
        elif c.kind == "robot_in_home":
            home = scored.get("in_home")
            if home is None:
                r.update(
                    result="skipped",
                    detail="The app couldn't tell whether the robot ended in home.",
                )
            else:
                r.update(
                    result="pass" if home else "fail",
                    detail="ended in home" if home else "ended outside home",
                )
        out.append(r)
    return out
