"""All lined-up connector links among a set of parts (find_links), marking ones already joined."""
import sys
from pathlib import Path
from robotbench.tdl.assemble import load
from robotbench.tdl.importer import Piece, find_links
asm = load(Path(sys.argv[1]))
S = set(sys.argv[2].split(","))
other = len(sys.argv) > 3 and sys.argv[3] == "any"
pieces = [Piece(i, x.part.name, x.color, x.matrix) for i, x in asm.instances.items()
          if x.matrix is not None and not x.hidden and (other or i in S)]
have = {(c.male, c.male_conn, c.female, c.female_conn) for c in asm.connections}
for ln in find_links(asm.catalog, pieces):
    if ln.male not in S and ln.female not in S:
        continue
    tag = "HAVE" if (ln.male, ln.male_conn, ln.female, ln.female_conn) in have else "new "
    print(tag, ln.joint, ln.male, ln.male_conn, ln.station, "->", ln.female, ln.female_conn, ln.sigma, ln.theta)
print("diags:", [(d.code, d.message[:80]) for d in asm.diagnostics if d.severity == "error"][:5])
