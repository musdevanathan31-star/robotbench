from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
from robotbench.tdl.importer import Piece, find_links
from robotbench.solve.mechanism import analyze
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m08-09.tdl.yaml")
asm = load(F); m = analyze(asm)
G = m.ground; gp = m.group_of[("beam_15_3", "main")]
adj = {}
for j in m.joints:
    a, b = m.group_of[j.a], m.group_of[j.b]
    adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
comp = {G}; todo = [G]
while todo:
    g = todo.pop()
    for o in adj.get(g, []):
        if o not in comp:
            comp.add(o); todo.append(o)
hold = m.group_of[("beam_bent_3x7_2", "main")]
print("platform cluster groups", len(comp), "parts", sum(len(m.bodies[g]) for g in comp), "contains hold group?", hold in comp)
plat = {i for g in comp for i, _ in m.bodies[g]}
pieces = [Piece(i, x.part.name, x.color, x.matrix) for i, x in asm.instances.items() if x.matrix is not None and not x.hidden]
have = {frozenset((c.male, c.female)) for c in asm.connections}
for ln in find_links(asm.catalog, pieces):
    if (ln.male in plat) != (ln.female in plat):
        print("cross link", ln.joint, ln.male, ln.male_conn, ln.station, "->", ln.female, ln.female_conn, "joined" if frozenset((ln.male, ln.female)) in have else "")
for i in sorted(plat):
    inst = asm.instances[i]
    if inst.part.name in ("ldraw:2477",) or "L" in inst.part.name or i.startswith("p2477"):
        print(i, inst.part.name, (inst.matrix[:3, 3] * 0.4).round(1))
