from pathlib import Path
from robotbench.physics.field import FieldWorld
R = Path(r"D:\noscm\claude\lego-technik-render\examples"); ENV = R / "environments" / "bioglow-2026"
w = FieldWorld(R / "spike" / "driving-base-simple.tdl.yaml", ENV, start=(250, 200, 45))
o = next(o for o in w._owners if o.name == "tree")
dd = o.names["detached"]
for k, v in dd.items(): print(k, {a: b for a, b in v.items() if a != "parts"})
for p in ("beam_7_5", "beam_bent_3x7_3", "p3456_1", "beam_15_1"):
    g = o.mech.group_of.get((p, "main")); print(p, g, o.names["joints"].get(g))
