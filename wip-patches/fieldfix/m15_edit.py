import re, sys
from pathlib import Path
sys.path.insert(0, r"D:\noscm\claude\lego-technik-render\scripts")
from connect_placed import statement
from robotbench.tdl.assemble import load
from robotbench.tdl.importer import Piece, find_links
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m15.tdl.yaml")
SLED = "p3710_3 p3666_2 p4477_1 p4477_2 p32028_1 p4510_1 p32028_2 p4510_2 p3666_3 p3023b_7 p2431_1 p6636_2 p6636_3 p10202_1 p3001_1".split()
SHIFT = 4.0  # studs along the model's Z: the start has the skylight pulled out the back
asm = load(F)
pieces = [Piece(i, x.part.name, x.color, x.matrix) for i, x in asm.instances.items() if i in SLED]
have = {(c.male, c.male_conn, c.female, c.female_conn) for c in asm.connections}
new = [ln for ln in find_links(asm.catalog, pieces) if (ln.male, ln.male_conn, ln.female, ln.female_conn) not in have]
print(len(new), "links")
lines = F.read_text(encoding="utf-8").split("\n")
PLACE = re.compile(r"^(\s*- \{place: )(\w+)(, pose: \{pos: \[)([-\d.]+), ([-\d.]+), ([-\d.]+)(\].*)$")
out = []
for line in lines:
    m = PLACE.match(line)
    if m and m.group(2) in SLED:
        z = float(m.group(6)) + SHIFT
        line = f"{m.group(1)}{m.group(2)}{m.group(3)}{m.group(4)}, {m.group(5)}, {z:.3f}{m.group(7)}"
    out.append(line)
    if m and m.group(2) == "p3001_1":
        ind = re.match(r"\s*", line)[0]
        out.append(f"{ind}# The sliding assembly is one rigid piece: its plates sit on each other's studs.")
        for ln in new:
            out.append(statement(ln, ln.male, ind, "", ""))
F.write_text("\n".join(out), encoding="utf-8")
