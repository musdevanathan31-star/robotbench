"""Rescale handouts/missions.yaml from a 2020 mm mat to the 2000 mm mat."""
import re
import sys
from pathlib import Path

p = Path(sys.argv[1]) / "missions.yaml"
s = p.read_text(encoding="utf-8")
K = 2000 / 2020


def start(mo):
    area, x = mo.group(1), int(mo.group(2))
    nx = x if area == "red" else x - 20
    return f"start: {{area: {area}, x: {nx},"


s, n1 = re.subn(r"start: \{area: (red|blue), x: (\d+),", start, s)


def target(mo):
    return f"{{x: {round(int(mo.group(1)) * K)}, y:"


def targets(mo):
    return re.sub(r"\{x: (\d+), y:", target, mo.group(0))


s, n2 = re.subn(r"targets: \[.*\]", targets, s)


def rep(old, new, count=1):
    global s
    assert s.count(old) == count, (old, s.count(old))
    s = s.replace(old, new)


# M01: front ended 10.5 mm past the target going east.
rep("        - {drive: 68, speed: 300, note: \"Push the scan marker east.", "        - {drive: 67, speed: 300, note: \"Push the scan marker east.")
rep("        - {drive: 68, note: \"Return to the red launch area.\"}", "        - {drive: 67, note: \"Return to the red launch area.\"}")
# M14: both runs start 1 cm closer to the east edge, which puts the routes back where they were.
a, b = s.index("\nm14:"), s.index("\nm15:")
blk = s[a:b]
assert blk.count("x: 1780,") == 1 and blk.count("x: 1830,") == 1
assert blk.count("wheels 22 cm from the blue east edge line") == 1
assert blk.count("wheels 17 cm from the blue east edge line") == 1
blk = blk.replace("x: 1780,", "x: 1790,").replace("x: 1830,", "x: 1840,")
blk = blk.replace("wheels 22 cm from the blue east edge line", "wheels 21 cm from the blue east edge line")
blk = blk.replace("wheels 17 cm from the blue east edge line", "wheels 16 cm from the blue east edge line")
s = s[:a] + blk + s[b:]
# M15: front ended 7 mm past the target going west.
rep("        - {drive: 10, speed: 250, note: \"Keep going until the arm reaches past the house.\"}",
    "        - {drive: 9, speed: 250, note: \"Keep going until the arm reaches past the house.\"}")
rep("        - {drive: -26, note: \"Return to the blue launch area.\"}", "        - {drive: -25, note: \"Return to the blue launch area.\"}")
p.write_text(s, encoding="utf-8")
print("starts", n1, "target lists", n2)
