from pathlib import Path
from robotbench.tdl.assemble import load
from robotbench.solve.mechanism import analyze
from robotbench.environment.load import load as eload
env = eload(Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026")).env
rock = [str(p) for p in env.model("m03").bodies["rock"]]
asm = load(Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m03.tdl.yaml")); m = analyze(asm)
gp = m.group_of[("p64782_2", "main")]
print("platform group", gp, [i for i, _ in m.bodies[gp]])
links = {m.group_of[(p, "main")] for p in ["beam_5_1", "beam_5_2", "beam_bent_4x6_1", "beam_bent_4x6_2"]}
base = m.ground
adj = {}
for j in m.joints:
    a, b = m.group_of[j.a], m.group_of[j.b]
    adj.setdefault(a, set()).add(b); adj.setdefault(b, set()).add(a)
# groups reachable from the platform without passing through links or base
comp = {gp}; todo = [gp]
while todo:
    g = todo.pop()
    for o in adj.get(g, ()):
        if o in comp or o in links or o == base: continue
        # stop at groups that also touch a link or base (pins joining platform to links)
        comp.add(o); todo.append(o)
for p in rock:
    g = m.group_of.get((p, "main"))
    tag = "PLATFORM" if g in comp else ("LINK" if g in links else ("BASE" if g == base else "other"))
    nb = sorted({q for o in adj.get(g, ()) for q, _ in m.bodies[o]})[:4]
    print(f"{p:16s} g{g:<4} {tag:8s} neighbors {nb}")
parts = sorted({i for g in comp for i, _ in m.bodies[g]})
print(len(parts)); print(", ".join(parts))
