"""Apply the M06 sled changes to models/m06-07.tdl.yaml."""
import re, sys
from pathlib import Path
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\scripts")
from connect_placed import statement
from robotbench.tdl.assemble import load
from robotbench.tdl.importer import Piece, find_links

F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
SHIFT = -6.0  # studs along LDraw X: the start pose has the sled pulled out
SLED = "p91988_1 p32028_1 p4510_1 p32028_2 p3039_1 p3623_1 p14719_1 p3039_2 p3023b_6 p3743_1 p3743_2 p3743_3 p35480_1 p2654a_1 p2654a_2".split()
FIG = "p2540_1 p88072_1 p2540_2 p32828_1 p32828_2 plate_2x2_round_axle_1 p85861_1 p15395_1 plate_2x2_round_axle_2 p3262_1 p85861_2 p85861_3 p3484_1 p3484_2 p3484_3 p3484_4 p3484_5 p3484_6 p3565_1".split()
MOVED = set(SLED) | set(FIG)

text = F.read_text(encoding="utf-8")
lines = text.split("\n")
asm = load(F)
pieces = [Piece(i, x.part.name, x.color, x.matrix) for i, x in asm.instances.items()
          if i in SLED and x.matrix is not None]
have = {(c.male, c.male_conn, c.female, c.female_conn) for c in asm.connections}
new = [ln for ln in find_links(asm.catalog, pieces)
       if (ln.male, ln.male_conn, ln.female, ln.female_conn) not in have]
print(len(new), "new sled links")

PLACE = re.compile(r"^(\s*- \{place: )(\w+)(, pose: \{pos: \[)([-\d.]+)(, .*)$")
out, anchor_line = [], None
for n, line in enumerate(lines):
    m = PLACE.match(line)
    if m and m.group(2) in MOVED:
        x = float(m.group(4)) + SHIFT
        line = f"{m.group(1)}{m.group(2)}{m.group(3)}{x:.3f}{m.group(5)}"
    out.append(line)
    if line.strip().startswith("- {insert: p2654a_2.stud[3], into: p3023b_6.antistud[3]"):
        ind = re.match(r"\s*", line)[0]
        out.append(f"{ind}# The sled is one rigid piece: every plate sits on two or more studs.")
        for ln in new:
            out.append(statement(ln, ln.male, ind, "", ""))
F.write_text("\n".join(out), encoding="utf-8")
