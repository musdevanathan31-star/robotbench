import re
from pathlib import Path
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
a = load(F); m = analyze(a)
base = {i for i, _ in m.bodies[m.ground]}
adj = {}
for c in a.connections:
    adj.setdefault(c.male, set()).add(c.female); adj.setdefault(c.female, set()).add(c.male)
seen = {"beam_1_1"}; todo = ["beam_1_1"]
while todo:
    x = todo.pop()
    for y in adj.get(x, ()):
        if y in seen or y in base: continue
        seen.add(y); todo.append(y)
text = F.read_text(encoding="utf-8")
placed = re.findall(r"\{place: (\w+),", text)
print(len(seen), "parts in the trap assembly")
print("placed:", [p for p in placed if p in seen])
print("touching base via:", sorted({(x, y) for x in seen for y in adj.get(x, ()) if y in base}))
