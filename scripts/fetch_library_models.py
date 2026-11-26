"""Download free LDraw and Studio model files listed in survey-digital-models.yaml."""
import hashlib
import json
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8")
OUT = Path(sys.argv[1])
EXT = (".ldr", ".mpd", ".io", ".lxf", ".lcd")
MAX = 8 * 1024 * 1024
UA = {"User-Agent": "robotbench-library-fetch"}

DIRECT = {
    "ldraw-omr": [
        "https://library.ldraw.org/media/omr_models/1533/51515-1_Blast.mpd",
        "https://library.ldraw.org/media/omr_models/1532/40413-1.mpd",
        "https://library.ldraw.org/media/omr_models/1530/31313-1_Spike3r.mpd",
        "https://library.ldraw.org/media/omr_models/1531/31313-1_Track3r.mpd",
        "https://library.ldraw.org/media/omr_models/1711/8527-1_Tri-bot-Base.mpd",
        "https://library.ldraw.org/media/omr_models/1775/8527-1_Tri-bot.mpd",
        "https://library.ldraw.org/media/omr_models/1776/8527-1_Basket-Tri-bot.mpd",
        "https://library.ldraw.org/media/omr_models/1777/8527-1_QuickDraw-Tri-bot.mpd",
        "https://library.ldraw.org/media/omr_models/1778/8527-1_Whacker-Tri-bot.mpd",
    ],
    "bricksafe-philo": [
        "https://bricksafe.com/files/Philo/spike-prime-line-following-rodent/Rodent.mpd",
        "https://bricksafe.com/files/Philo/spike-prime-color-sorter/Sorter.mpd",
        "https://bricksafe.com/files/Philo/spikeman/Spikeman-1.mpd",
    ],
    "brickhub": [
        "https://brickhub.org/i/data/560/Spike%20Prime%20Rodent.mpd",
        "https://brickhub.org/i/data/910/45678%20-%20Compact%20Robot%20Base%20for%20FLL%20Super%20Powered.mpd",
        "https://brickhub.org/i/data/352/FLL%20solving%20robot%20prototype%202.mpd",
        "https://brickhub.org/i/data/351/FLL%20solving%20robot%20prototype%201.mpd",
        "https://brickhub.org/i/data/592/Kevin%205%20FLL%20Robot%20by%20Mindstorms%20Man%20SWARM.io.mpd",
    ],
}

# repo, ref, path prefixes (empty = whole repo), name filter
GITHUB = [
    ("martijas/fll-sim", "HEAD", ["apps/desktop/resources/"], None),
    ("mrubens/fll-practice", "HEAD", ["models/"], None),
    ("dlech/pybricks-voice", "HEAD", ["pybricks_voice/models/"], None),
    ("kuboaki/spike_transporter", "HEAD", [""], None),
    ("tools-for-fll/VirtualSpike", "HEAD", ["models/"], None),
    ("qwolilowp/lego_rbot_yellow2_spike", "HEAD", ["CADfiles/"], None),
    ("qwolilowp/lego_rbot_carobo3", "HEAD", ["CADfiles/"], None),
    ("daewonlee81-glitch/mindstorms-cad", "HEAD", ["classes/"], None),
    ("GTACAus/roboarm", "HEAD", [""], None),
    ("GalaxyCrew2/PATI", "HEAD", ["3D Model/"], None),
    ("frosetrain/sprint", "HEAD", [""], None),
    ("Zylex2902/RemoteHub", "HEAD", ["site/app/bricks/"], None),
    ("telemarkfirst/telemarkfirst.github.io", "HEAD", ["scripts/assets/"], "fll"),
    ("LasseD/buildinginstructions.js", "HEAD", ["models/"], "fll"),
    ("CrispStrobe/brickwright-lite", "HEAD", ["overlay/scratch-gui/static/sim-lab/models/"], None),
    ("pybricks/pybricks-api", "HEAD", ["doc/main/cad/"], None),
    ("BerghammerJ22013/mindstorms", "claude/friendly-galileo-a7qtiw", ["model/"], None),
]


def get(url: str) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=60) as r:
        data = r.read(MAX + 1)
    if len(data) > MAX:
        raise ValueError("over size cap")
    return data


manifest = []


def save(group: str, rel: str, url: str) -> None:
    dest = OUT / group / rel
    try:
        data = get(url)
    except Exception as e:  # noqa: BLE001
        manifest.append({"group": group, "path": rel, "url": url, "error": str(e)})
        print("FAIL", url, e)
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(data)
    manifest.append({
        "group": group, "path": rel, "url": url, "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    })
    print("ok", len(data), group, rel)


for group, urls in DIRECT.items():
    for u in urls:
        save(group, urllib.parse.unquote(u.rsplit("/", 1)[1]), u)

for repo, ref, prefixes, filt in GITHUB:
    group = "github-" + repo.replace("/", "--")
    try:
        api = f"https://api.github.com/repos/{repo}/git/trees/{urllib.parse.quote(ref, safe='')}?recursive=1"
        tree = json.loads(get(api))["tree"]
    except Exception as e:  # noqa: BLE001
        manifest.append({"group": group, "url": repo, "error": f"tree: {e}"})
        print("FAIL tree", repo, e)
        continue
    for t in tree:
        p = t["path"]
        if t["type"] != "blob" or not p.lower().endswith(EXT):
            continue
        if not any(p.startswith(x) for x in prefixes):
            continue
        if filt and filt not in p.lower().rsplit("/", 1)[-1]:
            continue
        if t.get("size", 0) > MAX:
            manifest.append({"group": group, "path": p, "error": "over size cap"})
            continue
        raw = f"https://raw.githubusercontent.com/{repo}/{ref}/{urllib.parse.quote(p)}"
        save(group, p, raw)
        time.sleep(0.05)

(OUT / "manifest.json").write_text(json.dumps(manifest, indent=1), encoding="utf-8")
ok = [m for m in manifest if "error" not in m]
print(f"done: {len(ok)} files, {sum(m['bytes'] for m in ok)/1e6:.1f} MB, {len(manifest)-len(ok)} failures")
