"""Print the pose after each move of a route given inline as YAML. usage: sim.py x y h "[{turn: 45}, {drive: 30}]" """
import math, sys
from ruamel.yaml import YAML
x, y, h = map(float, sys.argv[1:4])
for st in YAML(typ="safe").load(sys.argv[4]):
    if "drive" in st:
        d = st["drive"] * 10; x += d * math.cos(math.radians(h)); y += d * math.sin(math.radians(h))
    elif "turn" in st:
        h += st["turn"]
    print(st, f"-> ({x:.0f}, {y:.0f}) h {h % 360:.0f}")
