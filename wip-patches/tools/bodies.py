"""Turn .ldr line ranges into body and joint part ids for environment.yaml.

Each body lists one part id per rigid group it covers (the mechanism solver's groups), which is
what technik.environment.field.body_boxes reads. Prints a JSON map:
{entry id: {"bodies": {name: [ids]}, "joints": {name: id}}}.
"""
import json
import sys
from pathlib import Path

from technik.solve.mechanism import analyze
from technik.tdl.assemble import load

REPO = Path(r"D:\noscm\claude\lego-technik-render")
MODELS = REPO / "examples/environments/bioglow-2026/models"
LABELS = Path(__file__).resolve().parent.parent / "labels"

ALL = (0, 10**6)

# entry id: (model file stem in models/, label file, prefix for ids in the entry's file, spec)
# spec bodies: name -> list of (from line, to line); "rest" means every line not named by another body.
SPEC = {
    "m01": ("m01", "m01", "", {
        "bodies": {"drone": [(54, 102)], "scan-marker": [(190, 190)]}, "joints": {}}),
    "m01-stand": ("m01-stand", "m01-stand", "", {"bodies": {"lidar-map": [(22, 50)]}, "joints": {}}),
    "m02": ("m02", "m02", "", {
        "bodies": {"stalk": [(1, 103)], "seed-1": [(104, 125)], "seed-2": [(126, 139)],
                   "seed-3": [(255, 268)]}, "joints": {}}),
    "m03": ("m03", "m03", "", {"bodies": {"rock": [(54, 311)]},
                               "joints": {"flag": (113, "beam_bent_4x6_1")}}),
    "m04": ("m04", "m04", "", {
        "bodies": {"nest": [(1, 107)], "leaf-1": [(110, 122)], "leaf-2": [(150, 162)],
                   "katydid": [(191, 209)]}, "joints": {}}),
    "m05": ("m05", "m05", "", {"bodies": {}, "joints": {"root": (122, "p32524_1")}}),
    "m06": ("m06-07", "m06-07", "", {
        "bodies": {"nest": [(217, 316)], "ant": [(73, 105), (179, 214)], "fragment-1": [(319, 325)],
                   "fragment-2": [(328, 334)], "fragment-3": [(337, 343)], "fragment-4": [(346, 352)]},
        "joints": {}}),
    "m07": ("m06-07", "m06-07", "", {"bodies": {}, "joints": {"mycelium": (404, "beam_15_1")}}),
    "tree": ("m08-09", "m08-09", "", {
        "bodies": {"trunk": [(6, 81)], "vine": [(731, 811)], "seed": [(924, 940)]},
        "joints": {"platform": (456, "beam_15_3"), "camera-trap": (26, "p2477_1")}}),
    "m11": ("m11", "m11", "", {"bodies": {"root-cover": [(6, 39)]},
                               "joints": {"root-cover": (17, "p3033_1")}}),
    "m12": ("m12", "m12", "tree/", {"bodies": {"support-tie": [(161, 191)]}, "joints": {}}),
    "m13": ("m13", "m13", "", {"bodies": {"platform": [(179, 213)]},
                               "joints": {"young-trees": (230, "beam_7_5")}}),
    "m14": ("m14", "m14", "", {"bodies": {"station": [(6, 263)]}, "joints": {}}),
    "m15": ("m15", "m15", "m15/", {
        "bodies": {"building": [(6, 122)], "hatch": [(123, 177)]},
        "joints": {"hatch": (123, "p32249_1"), "skylight": (293, "p10202_1"),
                   "canopy": (409, "p3030_1")}}),
}


def read_tsv(stem):
    rows = []
    for line in (LABELS / f"{stem}.tsv").read_text(encoding="utf-8").splitlines():
        n, c, tid, *_ = line.split("\t")
        rows.append((int(n), c, tid))
    return rows


def main():
    only = sys.argv[1:]
    out = {}
    for entry, (stem, label, prefix, spec) in SPEC.items():
        if only and entry not in only:
            continue
        asm = load(MODELS / f"{stem}.tdl.yaml")
        mech = analyze(asm)
        rows = [(n, c, t) for n, c, t in read_tsv(label) if t != "?"]
        named = {}
        for name, ranges in spec["bodies"].items():
            if ranges == "rest":
                continue
            named[name] = [t for n, _, t in rows if any(a <= n <= b for a, b in ranges)]
        taken = {t for ids in named.values() for t in ids}
        for name, ranges in spec["bodies"].items():
            if ranges == "rest":
                named[name] = [t for _, _, t in rows if t not in taken]
        bodies = {}
        for name, ids in named.items():
            seen, keep = set(), []
            for t in ids:
                g = mech.group_of.get((t, "main"))
                if g is None or g in seen:
                    continue
                seen.add(g)
                keep.append(prefix + t)
            bodies[name] = keep
        joints = {}
        for name, (line, tid) in spec["joints"].items():
            assert any(t == tid for _, _, t in rows), (entry, name, tid)
            joints[name] = prefix + tid
        out[entry] = {"bodies": bodies, "joints": joints}
        print(entry, {k: len(v) for k, v in bodies.items()}, file=sys.stderr)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
