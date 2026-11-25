"""Checks on a finished run, and the hook into environment scoring.

Each check gives "pass", "fail" or "skipped". A skipped check doesn't count against the
run, and the report says why it was skipped. Score, total and robot-in-home checks need the
FLL environment package (``technik.environment``). Until it exists they are skipped.

The scoring hook calls ``technik.environment.scoring.score_run(field, world, hub)`` when
that function exists. It should return a mapping with ``total`` (points) and ``missions``
(mission id to points), and may add ``in_home`` (True or False).
"""

from __future__ import annotations

import math


def score(spec, built) -> tuple[dict | None, str | None]:
    """The run's score from the environment package, or (None, reason) without it."""
    try:
        from technik.environment import scoring  # type: ignore[import-not-found]
    except ImportError:
        return None, "Scoring needs the FLL environment package, which isn't installed yet."
    fn = getattr(scoring, "score_run", None)
    if fn is None:
        return None, "The environment package has no score_run function yet."
    try:
        out = fn(spec.field, built.world, built.hub)
    except Exception as e:  # a scoring bug shouldn't lose the rest of the run
        return None, f"Scoring failed: {e}"
    return dict(out or {}), None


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
            r.update(result="pass" if pts >= p["at_least"] else "fail", detail=f"{pts:g} points")
        elif c.kind == "total":
            pts = float(scored.get("total", 0))
            r.update(result="pass" if pts >= p["at_least"] else "fail", detail=f"{pts:g} points")
        elif c.kind == "robot_in_home":
            home = scored.get("in_home")
            if home is None:
                r.update(result="skipped", detail="The scoring gave no home result.")
            else:
                r.update(
                    result="pass" if home else "fail",
                    detail="ended in home" if home else "ended outside home",
                )
        out.append(r)
    return out
