"""Import every LDraw model under the given source dirs into examples/library as TDL.

Each file runs as its own `robotbench import` subprocess with a timeout, so one slow model
can't stall the batch. Results go to OUT/import-report.json, updated after every file.

usage: uv run python scripts/import_library.py examples/library refs/library refs/library-io
"""
import json
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8")
OUT = Path(sys.argv[1])
SRCS = [Path(a) for a in sys.argv[2:]]
TIMEOUT = 300
PART_HDR = re.compile(rb"^0\s+!LDRAW_ORG\s+(Unofficial_)?(Part|Subpart|Primitive|Shortcut)", re.M | re.I)
SKIP_DIRS = {"lego", "parts", "p", "s"}
STATS = re.compile(r"\((\d+) parts, (\d+) connections, (\d+) errors\)")


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")


def candidates():
    for src in SRCS:
        for p in sorted(src.rglob("*")):
            if not p.is_file() or p.suffix.lower() not in (".ldr", ".mpd"):
                continue
            if p.name.lower() == "ldconfig.ldr":
                continue
            rel = p.relative_to(src)
            if SKIP_DIRS & {x.lower() for x in rel.parts[1:-1]}:
                continue
            if PART_HDR.search(p.read_bytes()[:4000]):
                continue
            yield src, p


def dest_for(src: Path, p: Path) -> Path:
    rel = p.relative_to(src)
    stem = slug("-".join(rel.parts[1:-1] + (p.stem,)))[-90:]
    if src.name == "library-io":
        stem = "studio-" + stem
    return OUT / rel.parts[0] / (stem + ".tdl.yaml")


def work(item):
    src, p = item
    dest = dest_for(src, p)
    rec = {"source": p.relative_to(src).parts[0], "file": str(p).replace("\\", "/"),
           "tdl": str(dest).replace("\\", "/")}
    dest.parent.mkdir(parents=True, exist_ok=True)
    t = time.time()
    try:
        r = subprocess.run(["uv", "run", "--no-sync", "robotbench", "import", str(p), "-o", str(dest)],
                           capture_output=True, text=True, encoding="utf-8", errors="replace",
                           timeout=TIMEOUT)
        m = STATS.search(r.stdout)
        if r.returncode or not m:
            rec["fail"] = (r.stderr.strip().splitlines() or ["exit %d" % r.returncode])[-1][:300]
        else:
            rec.update(parts=int(m[1]), connections=int(m[2]), errors=int(m[3]))
            text = dest.read_text(encoding="utf-8")
            rec["placed"] = len(re.findall(r"^\s*-\s*\{?\s*place:", text, re.M))
    except subprocess.TimeoutExpired:
        rec["fail"] = f"timeout after {TIMEOUT} s"
    rec["seconds"] = round(time.time() - t, 1)
    return rec


if __name__ == "__main__":
    files = list(candidates())
    print(len(files), "model files", flush=True)
    out = []
    with ThreadPoolExecutor(4) as ex:
        for r in ex.map(work, files):
            out.append(r)
            print("FAIL" if "fail" in r else "ok", r["file"], r.get("parts"), r.get("fail", ""), flush=True)
            if len(out) % 20 == 0:
                (OUT / "import-report.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    (OUT / "import-report.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    ok = [r for r in out if "fail" not in r]
    print(f"done: {len(ok)} imported, {len(out) - len(ok)} failed", flush=True)
