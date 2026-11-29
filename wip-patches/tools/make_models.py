"""Copy the fll-sim BIOGLOW mission model imports into examples/fll/bioglow/field/models/,
and rebuild M05 from its LDraw file with every part placed."""
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(r"D:\noscm\claude\lego-technik-render")
LIB = REPO / "examples/library/github-martijas--fll-sim"
LDR = REPO / "refs/library/github-martijas--fll-sim/apps/desktop/resources/missions"
OUT = REPO / "examples/fll/bioglow/field/models"

MODELS = {
    "m01": "Mission 1 Drone Survey: drone, cable and launch pad",
    "m01-stand": "Mission 1 Drone Survey: survey stand",
    "m02": "Mission 2 Exploding Seeds",
    "m03": "Mission 3 Flip the Rock",
    "m04": "Mission 4 Lucky Leaves: nest, leaves and katydid",
    "m05": "Mission 5 Reaching Roots",
    "m06-07": "Missions 6 Leafcutter Frenzy and 7 Humongous Fungus",
    "m08-09": "Missions 8 Tangled and 9 Research Platform",
    "m10a": "Mission 10 Fragile Microhabitats: snail habitat",
    "m10b": "Mission 10 Fragile Microhabitats: spider habitat",
    "m11": "Mission 11 Window to the Past",
    "m12": "Mission 12 Forest Elder: tree",
    "m12-post": "Mission 12 Forest Elder: post",
    "m13": "Mission 13 Keystone Species (interchangeable model)",
    "m14": "Mission 14 Seeds of Renewal (interchangeable model)",
    "m15": "Mission 15 Biocentric Architecture (interchangeable model)",
}


def euler(r: np.ndarray) -> tuple[float, float, float]:
    """XYZ angles for R = Rz @ Ry @ Rx, the order TDL's place uses."""
    sb = -r[2, 0]
    b = math.asin(max(-1.0, min(1.0, sb)))
    if abs(math.cos(b)) > 1e-6:
        a = math.atan2(r[2, 1], r[2, 2])
        c = math.atan2(r[1, 0], r[0, 0])
    else:
        a = math.atan2(-r[1, 2], r[1, 1])
        c = 0.0
    return tuple(round(math.degrees(v), 4) + 0.0 for v in (a, b, c))


def placed_tdl(ldr: Path, name: str) -> str:
    parts, stmts = [], []
    count = {}
    for line in ldr.read_text(encoding="latin1").splitlines():
        t = line.split()
        if len(t) < 15 or t[0] != "1":
            continue
        color = int(t[1])
        pos = np.array(list(map(float, t[2:5])))
        rot = np.array(list(map(float, t[5:14]))).reshape(3, 3)
        num = t[14].lower().removesuffix(".dat")
        count[num] = count.get(num, 0) + 1
        pid = f"p{num}_{count[num]}".replace("-", "_")
        parts.append(f"  {pid}: {{part: \"ldraw:{num}\", color: {color}}}")
        p = [round(v / 20.0, 4) + 0.0 for v in pos]
        e = euler(rot)
        stmts.append(f"  - {{place: {pid}, pose: {{pos: [{p[0]}, {p[1]}, {p[2]}], rot: [{e[0]}, {e[1]}, {e[2]}]}}}}")
    return "\n".join([
        "tdl: 0.1", f"name: {name}", "", "parts:", *parts, "", "connect:", *stmts, ""])


def header(k: str, extra: list[str]) -> str:
    lines = [
        f"# {MODELS[k]}, BIOGLOW 2026-27 field.",
        f"# Source: {k}.ldr from github.com/martijas/fll-sim (apps/desktop/resources/missions), which",
        "# rebuilds the mission models from FIRST's BIOGLOW building instructions. That repository",
        "# states no license, and the models are FIRST and LEGO designs, so keep this folder private.",
        *extra,
        "# Model coordinates are LDraw (LDU, -Y up). environment.yaml gives the pose on the mat.",
    ]
    return "\n".join(lines) + "\n"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for k in MODELS:
        if k == "m05":
            body = placed_tdl(LDR / "m05.ldr", "m05")
            extra = [
                "# The library import of M05 moves 63 of its 77 parts (axles at 36.87 degrees and loops",
                "# that don't close), so this file places every part where the LDraw file has it. It has",
                "# no joints until the import is fixed.",
            ]
        else:
            src = LIB / f"apps-desktop-resources-missions-{k}.tdl.yaml"
            body = src.read_text(encoding="utf-8")
            extra = [f"# Imported as examples/library/github-martijas--fll-sim/{src.name}."]
        (OUT / f"{k}.tdl.yaml").write_text(header(k, extra) + body, encoding="utf-8")
        print("wrote", k)


if __name__ == "__main__":
    sys.exit(main())
