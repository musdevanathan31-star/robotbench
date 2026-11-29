from pathlib import Path
import numpy as np
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m08-09.tdl.yaml")
asm = load(F); m = analyze(asm)
adj = {}
for j in m.joints:
    a, b = m.group_of[j.a], m.group_of[j.b]
    adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
seen = {}; comps = []
for g in range(len(m.bodies)):
    if g in seen: continue
    c = {g}; todo = [g]
    while todo:
        x = todo.pop()
        for o in adj.get(x, []):
            if o not in c: c.add(o); todo.append(o)
    for x in c: seen[x] = len(comps)
    comps.append(c)
for p in ["beam_9_1","beam_9_2","beam_9_3","beam_11_6","p3456_1","beam_7_5"]: print(p, seen[m.group_of[(p,"main")]])
hold = m.group_of[("beam_bent_3x7_2", "main")]
for k, c in enumerate(comps):
    parts = [i for g in c for i, _ in m.bodies[g]]
    P = np.array([asm.instances[i].matrix[:3, 3] for i in parts]) * 0.4
    tag = "TRUNK" if hold in c else ("GROUND" if m.ground in c else "")
    if len(parts) >= 2:
        print(k, tag, len(parts), "y", round(-P[:, 1].max()), "..", round(-P[:, 1].min()), "z", round(P[:, 2].min()), "..", round(P[:, 2].max()), [p for p in parts if p.startswith(("beam_9", "beam_11", "beam_15", "p2477", "frame", "beam_L", "p3456", "beam_7"))][:10])
