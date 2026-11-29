import sys
from robotbench.parts.catalog import default_catalog
cat = default_catalog()
for n in sys.argv[1:]:
    p = cat.get(n)
    print("==", n, getattr(p, "kind", ""))
    for c in p.connectors:
        print(f"  {c.name:14s} {c.kind:10s} c={c.center.round(1)} ax={c.axis.round(2)} L={c.length:.0f} slide={c.slide}")
