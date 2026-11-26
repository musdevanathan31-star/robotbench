"""Write examples/library/INDEX.md from examples/library/import-report.json.

usage: python scripts/library_index.py
"""

import collections
import hashlib
import json
import sys
from datetime import date
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8")
LIB = Path("examples/library")
NAMES = {
    "ldraw-omr": "LDraw Official Model Repository",
    "bricksafe-philo": "Philippe Hurbain, Bricksafe",
    "brickhub": "BrickHub",
    "github-CrispStrobe--brickwright-lite": "CrispStrobe/brickwright-lite (possibly generated)",
}


def share(x):
    return max(0.0, 1 - x["placed"] / max(1, x["parts"]))


def status(x):
    if x["errors"] == 0 and share(x) >= 0.7:
        return "connected"
    return "mostly placed" if x["errors"] == 0 else "has errors"


report = json.loads((LIB / "import-report.json").read_text(encoding="utf-8"))
seen, rows, dups = set(), [], 0
for x in report:
    if "fail" in x:
        continue
    h = hashlib.sha256(Path(x["file"]).read_bytes()).hexdigest()
    if h in seen:
        dups += 1
        continue
    seen.add(h)
    rows.append(x)
fails = [x for x in report if "fail" in x]
cnt = collections.Counter(status(x) for x in rows)
d = date.today()
lines = [
    "# Assembly library index",
    "",
    f"Generated from `import-report.json` on {d:%B} {d.day}, {d.year}. {len(rows)} distinct models "
    f"after removing {dups} byte-identical copies, and {len(fails)} files failed to import. "
    "The Status column gives how far each import got.",
    "",
    f"- connected ({cnt['connected']}): no errors, and at least 70% of the parts join by "
    "connectors, so `robotbench describe` gives a mechanism report.",
    f"- mostly placed ({cnt['mostly placed']}): no errors, but more than 30% of the parts sit at "
    "fixed positions. These are usually brick-built models or parts missing from the catalog.",
    f"- has errors ({cnt['has errors']}): `robotbench validate` reports at least one error, usually "
    "a part the catalog doesn't know or a connection that doesn't fit.",
    "",
    "| Model | Parts | Connected | Errors | Status |",
    "|---|---:|---:|---:|---|",
]
cur = None
for x in sorted(rows, key=lambda x: (x["source"], x["tdl"])):
    if x["source"] != cur:
        cur = x["source"]
        name = NAMES.get(cur, cur.replace("github-", "GitHub ").replace("--", "/"))
        lines.append(f"| {name} | | | | |")
    t = x["tdl"].replace("examples/library/", "")
    stem = Path(t).name.replace(".tdl.yaml", "")
    lines.append(f"| [{stem}]({t}) | {x['parts']} | {share(x):.0%} | {x['errors']} | {status(x)} |")
(LIB / "INDEX.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
print(len(rows), dict(cnt), "failed", len(fails))
