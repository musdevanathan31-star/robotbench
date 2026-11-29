"""Search new routes for the five handout runs that touch other models.

Each run keeps its working pose (where the robot meets its mission model). The search varies the
start position and the approach headings, and scores every candidate by its smallest clearance to
models other than the run's own, along the whole route out and back.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from route_clear import B, CELL, F, H, S, W, body_pts, sweep  # noqa: E402

D = {k.replace("_", "-"): v for k, v in np.load(HERE.parent / "dists.npz").items()}
R = 483


def clearance(start, route, own, ignore_moves=()):
    run = {"start": dict(zip(("x", "y", "heading"), start)), "route": route}
    worst, wall = 1e9, 1e9
    who = None
    for x, y, h, i in sweep(run):
        p = body_pts(x, y, h)
        wall = min(wall, p[:, 1].min(), (H - p[:, 1]).min(), (p[:, 0] + 181).min(), (W + 181 - p[:, 0]).min())
        if i in ignore_moves:
            continue
        inside = (p[:, 0] >= 0) & (p[:, 0] < W) & (p[:, 1] >= 0) & (p[:, 1] < H)
        if not inside.any():
            continue
        ix = (p[inside, 0] / CELL).astype(int)
        iy = ((H - p[inside, 1]) / CELL).astype(int).clip(0, int(H / CELL) - 1)
        for mid, dt in D.items():
            if mid in own:
                continue
            d = dt[iy, ix].min()
            if d < worst:
                worst, who = d, (mid, i)
    return worst, who, wall


def in_launch(x, y, h, corner):
    p = body_pts(x, y, h)
    return np.hypot(p[:, 0] - corner, p[:, 1]).max() <= R


def in_home(x, y, h, corner):
    p = body_pts(x, y, h)
    ok = (np.hypot(p[:, 0] - corner, p[:, 1]) <= R) | ((p[:, 0] < 0) if corner == 0 else (p[:, 0] > W))
    return bool(ok.all())


def end_pose(start, route):
    x, y, h = start
    for st in route:
        if "drive" in st:
            x += st["drive"] * 10 * math.cos(math.radians(h))
            y += st["drive"] * 10 * math.sin(math.radians(h))
        elif "turn" in st:
            h += st["turn"]
    return x, y, h


def meet(p, h1, e, h2):
    """Distances (t1, t2) so p + t1 u(h1) = e - t2 u(h2)."""
    u1 = np.array([math.cos(math.radians(h1)), math.sin(math.radians(h1))])
    u2 = np.array([math.cos(math.radians(h2)), math.sin(math.radians(h2))])
    A = np.array([u1, u2]).T
    if abs(np.linalg.det(A)) < 1e-6:
        return None
    t = np.linalg.solve(A, np.array(e) - np.array(p))
    return t[0], t[1]


def legs(x0, y0, off, h1, e, hf):
    """drive off, turn to h1, drive, turn to hf, drive to e. None if the legs don't meet forward."""
    p = (x0, y0 + off * 10)
    if abs(h1 - hf) < 0.5:
        # one leg: p must lie on the line
        t = meet(p, h1 + 90, e, hf)
        return None
    t = meet(p, h1, e, hf)
    if t is None or t[0] < 50 or t[1] < 0:
        return None
    d1, d2 = round(t[0] / 10), round(t[1] / 10)
    mv = [{"drive": off}, {"turn": h1 - 90}, {"drive": d1}, {"turn": hf - h1}]
    if d2:
        mv.append({"drive": d2})
    return mv, d1, d2


def reverse(mv):
    out = []
    for st in reversed(mv):
        if "drive" in st:
            out.append({"drive": -st["drive"]})
        elif "turn" in st:
            out.append({"turn": -st["turn"]})
    return out


def search(name, own, corner, e, hf, interaction, xs, h1s, off=5, y0=110, extra=None):
    best = []
    for x0 in xs:
        if not in_launch(x0, y0, 90, corner):
            continue
        for h1 in h1s:
            r = legs(x0, y0, off, h1, e, hf)
            if r is None:
                continue
            mv, d1, d2 = r
            route = mv + interaction + reverse(mv)
            if extra:
                route = extra(mv, interaction)
            ex = end_pose((x0, y0, 90), route)
            c, who, wall = clearance((x0, y0, 90), route, own)
            home = in_home(*ex, corner)
            best.append((c, x0, h1, route, who, wall, home, ex))
    best.sort(key=lambda b: -b[0] if b[6] and b[5] > 3 else 1e9)
    print(f"== {name}")
    for c, x0, h1, route, who, wall, home, ex in best[:4]:
        print(f"  clear {c:.0f} mm ({who}), wall {wall:.0f}, home {home}, start x {x0}, h1 {h1}: "
              + " ".join(f"{k[0]}{v}" for st in route for k, v in st.items() if k in ("drive", "turn", "arm")))
    return best


if __name__ == "__main__":
    which = sys.argv[1:]
    if not which or "m06" in which:
        # Working pose: (1360, 1072) facing north, then turn west and reverse into the ant.
        inter = [{"turn": 90}, {"drive": -20}, {"drive": 20}, {"turn": 90}]
        def m06_route(mv, inter):
            # after the push the robot faces south; drive back down the north leg, then the diagonal
            d1, d2 = mv[2]["drive"], mv[4]["drive"] if len(mv) > 4 else 0
            a = mv[1]["turn"]
            return mv + inter + [{"drive": d2}, {"turn": a}, {"drive": d1}]
        search("m06", ["m06-07"], W, (1228, 940), 90, inter, range(1560, 1760, 10), range(100, 175, 3), extra=m06_route)
    if not which or "m07" in which:
        inter = [{"arm": -25}, {"drive": -25}, {"arm": 40}]
        def m07_route(mv, inter):
            back = [dict(st) for st in reverse(mv)]
            back[0]["drive"] += 25  # the pull already backed 25 cm along the last leg
            return mv + inter + back
        search("m07", ["m06-07"], W, (1561, 686), 113, inter, range(1600, 1900, 10), list(range(95, 113, 2)) + list(range(115, 150, 2)), off=6, extra=m07_route)
    if not which or "m14a" in which:
        T = (1035.3, 659.9)
        for hf in range(135, 181, 5):
            e = (T[0] - 200 * math.cos(math.radians(hf)), T[1] - 200 * math.sin(math.radians(hf)))
            inter = [{"arm": -45}, {"arm": 45}]
            search(f"m14 run1 hf {hf}", ["m14"], W, e, hf, inter, range(1600, 1900, 10), range(hf - 40, hf + 30, 3), off=6)
    if not which or "m14b" in which:
        e = (1216.5, 670)
        for hp in range(120, 181, 10):
            inter = [{"turn": 180 - hp}, {"arm": -40}, {"drive": -12}, {"arm": 40}, {"turn": -(180 - hp)}]
            search(f"m14 run2 hp {hp}", ["m14"], W, e, hp, inter, range(1600, 1900, 10), range(hp - 50, hp + 30, 3))
    if not which or "m11" in which:
        e = (1730, 550)
        inter = [{"arm": -70}, {"drive": 10}, {"arm": 20}, {"turn": -20}, {"drive": -12}, {"arm": 40}]
        def m11_route(mv, inter):
            # after the pull, face south and drive home
            return mv + inter
        for h1 in (90,):
            pass
        search("m11 run2", ["m11"], W, (1830, 550), 180, inter, range(1700, 1900, 10), range(90, 175, 3), off=0)
