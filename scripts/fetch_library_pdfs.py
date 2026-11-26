"""Download the PDF (and other non-LDraw) instruction files listed in the survey YAMLs.

usage: python fetch_pdfs.py SOURCES_DIR OUT_DIR SKIP_URLS_TXT
"""
import hashlib
import json
import re
import sys
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import yaml

sys.stdout.reconfigure(encoding="utf-8")
SRC, OUT, SKIP = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
MAX = 300 * 1024 * 1024
UA = {"User-Agent": "Mozilla/5.0 (robotbench-library-fetch)"}
skip = set(SKIP.read_text(encoding="utf-8").split()) if SKIP.exists() else set()

SURVEYS = {"survey-lego-education": "lego-education", "survey-related-sets": "related-sets",
           "survey-digital-models": "digital-models"}


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")[:70]


jobs, seen = [], set()
for f, short in SURVEYS.items():
    for e in yaml.safe_load((SRC / f"{f}.yaml").read_text(encoding="utf-8")):
        urls = e.get("file_urls") or ([e["file_url"]] if e.get("file_url") else [])
        for u in urls:
            if not isinstance(u, str):
                continue
            base = urllib.parse.unquote(u.split("?")[0].rsplit("/", 1)[-1])
            ext = base.rsplit(".", 1)[-1].lower()
            if short == "digital-models" and ext in ("ldr", "mpd", "io"):
                continue  # already fetched into refs/library
            if u in skip or u in seen:
                continue
            seen.add(u)
            group = e.get("family") or e.get("set") or ""
            dest = OUT / short / slug(str(group)) / slug(e["name"]) / base
            jobs.append((short, e["name"], u, dest))


def fetch(job):
    short, name, url, dest = job
    rec = {"survey": short, "model": name, "url": url, "path": str(dest.relative_to(OUT))}
    if dest.exists() and dest.stat().st_size > 0:
        rec["bytes"] = dest.stat().st_size
        rec["note"] = "already present"
        return rec
    try:
        req = urllib.request.Request(url, headers=UA)
        with urllib.request.urlopen(req, timeout=120) as r:
            ctype = r.headers.get("Content-Type", "")
            data = r.read(MAX + 1)
        if len(data) > MAX:
            raise ValueError("over size cap")
        if dest.suffix.lower() == ".pdf" and not data.startswith(b"%PDF"):
            raise ValueError(f"not a PDF (content-type {ctype}, starts {data[:20]!r})")
    except Exception as ex:  # noqa: BLE001
        rec["error"] = str(ex)
        print("FAIL", name, url, ex, flush=True)
        return rec
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(data)
    rec.update(bytes=len(data), sha256=hashlib.sha256(data).hexdigest())
    print("ok", len(data), rec["path"], flush=True)
    return rec


print(f"{len(jobs)} files to fetch, {len(skip)} URLs skipped as already in refs/spike-bi", flush=True)
with ThreadPoolExecutor(4) as ex:
    manifest = list(ex.map(fetch, jobs))
(OUT / "manifest.json").write_text(json.dumps(manifest, indent=1), encoding="utf-8")
ok = [m for m in manifest if "error" not in m]
print(f"done: {len(ok)} files, {sum(m['bytes'] for m in ok) / 1e6:.0f} MB, "
      f"{len(manifest) - len(ok)} failures", flush=True)
