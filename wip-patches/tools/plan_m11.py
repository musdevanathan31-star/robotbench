"""M11 run 2 and M14 run 1 candidates."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import planner as pl  # noqa: E402


def fmt(route):
    return " ".join(f"{k[0]}{v}" for s in route for k, v in s.items() if k in ("drive", "turn", "arm"))


# M11 run 2: working pose (1730, 550) facing west. Drive north from x0 to y 550, turn west, drive in.
rows = []
for x0 in range(1740, 1900, 10):
    if not pl.in_launch(x0, 110, 90, pl.W):
        continue
    d_in = round((x0 - 1730) / 10)
    route = [{"drive": 44}, {"turn": 90}, {"arm": -70}, {"drive": d_in}, {"arm": 20}, {"turn": -20},
             {"drive": -12}, {"arm": 40}, {"turn": 110}]
    # home: drive south until back in the launch area
    x, y, h = pl.end_pose((x0, 110, 90), route)
    for d in range(30, 48):
        r2 = route + [{"drive": d}]
        if pl.in_home(*pl.end_pose((x0, 110, 90), r2), pl.W):
            route = r2
            break
    c, who, wall = pl.clearance((x0, 110, 90), route, ["m11"])
    rows.append((c, x0, who, wall, pl.in_home(*pl.end_pose((x0, 110, 90), route), pl.W), route))
rows.sort(key=lambda r: -r[0])
print("== m11 run2")
for c, x0, who, wall, home, route in rows[:5]:
    print(f"  {c:.0f} {who} wall {wall:.0f} home {home} x0 {x0}: {fmt(route)}")
