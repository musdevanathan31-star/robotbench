"""Print each BIOGLOW handout page to a color PDF with headless Edge, then report page counts.

Usage: print_pdfs.py [m01 m02 ...]
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import fitz

REPO = Path(r"D:\noscm\claude\lego-technik-render")
PAGES = REPO / "examples" / "fll" / "bioglow" / "handouts"
OUT = REPO / "out" / "bioglow-handouts"
EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    keys = sys.argv[1:] or sorted(p.stem for p in PAGES.glob("m[0-9][0-9].html"))
    with tempfile.TemporaryDirectory() as prof:
        for key in keys:
            src = PAGES / f"{key}.html"
            dst = OUT / f"{key}.pdf"
            if dst.exists():
                dst.unlink()
            subprocess.run(
                [EDGE, "--headless=new", "--disable-gpu", f"--user-data-dir={prof}",
                 "--no-pdf-header-footer", "--run-all-compositor-stages-before-draw",
                 "--virtual-time-budget=20000", f"--print-to-pdf={dst}", src.as_uri()],
                check=False, capture_output=True, timeout=180,
            )
            if not dst.exists():
                print(f"{key}: no PDF written")
                continue
            d = fitz.open(dst)
            print(f"{key}: {d.page_count} pages, {dst.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
