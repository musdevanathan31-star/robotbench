# Assembly library

This folder collects SPIKE Prime and related LEGO robot models in TDL so you can compare how drive bases, gear reductions, lift arms, grippers and attachment mounts are built. The models from the LEGO Education building-instructions page are transcribed separately into `examples/spike/competition/` and `examples/spike/lessons/`. This folder holds everything else.

## Source survey

The three files in `sources/` list every set of building instructions and every model file found on November 24, 2026.

The free LDraw and Studio files were downloaded on November 24, 2026 into `refs/library/`, one folder per source: 599 files (320 `.ldr`, 267 `.mpd`, 12 `.io`), 42 MB. `refs/` is in `.gitignore`, so the files stay out of the repository. `refs/library/manifest.json` gives the URL, size and SHA-256 of each file.

The instruction PDFs, plus a few `.zip`, `.lxf` and `.mpd` files listed alongside them, were downloaded the same day into `refs/library-pdf/`: 341 files, 3.9 GB, sorted by survey, set or family, and model. `refs/library-pdf/manifest.json` gives each file's URL and SHA-256. The 48 LEGO Education PDFs already in `refs/spike-bi/` weren't downloaded again.

| File | Entries | What it covers |
|---|---|---|
| `survey-lego-education.yaml` | 43 | SPIKE Prime Core Set 45678 and Expansion Set 45680/45681 models from education.lego.com. 42 have direct PDF links, and Getting Started 2 is in the SPIKE App only. |
| `survey-related-sets.yaml` | 230 | Robot Inventor 51515 (11), FLL mission models 2020 to 2026 (104), FLL team robots (9), third-party SPIKE robots such as PrimeLessons Droid Bot and the CMU builds (23), EV3 Education (64), EV3 31313 (18) and SPIKE Essential (1). 216 have direct PDF links. |
| `survey-books.yaml` | 30 | Books and free guides: Isogawa's 10 idea books, Kmiec's Technic Builder's Guide, the Valk and Benedettelli MINDSTORMS books, two Packt SPIKE Prime and Robot Inventor books, and free material from Sariel, PrimeLessons and Pybricks. The No Starch titles sell as DRM-free PDFs for $14.99 to $27.99. None comes with LDraw or Studio files. |
| `survey-digital-models.yaml` | 65 | LDraw, Studio and Mecabricks files from the LDraw OMR, BrickHub, Bricksafe, GitHub, Rebrickable and Mecabricks. 38 are LDraw files, and 38 are free with a direct URL. |

## Imported models

The downloaded LDraw files were imported on November 25, 2026 into one folder per source under `examples/library/`. Each Studio `.io` file holds an LDraw copy of its model as `model.ldr`. Those copies were extracted to `refs/library-io/` and imported with a `studio-` prefix. [INDEX.md](INDEX.md) lists all 444 distinct models with their part counts, the share of parts joined by connectors, and the error count. 248 of them import with no errors and at least 70% of their parts connected. `import-report.json` holds the raw numbers. Regenerate the index with `python scripts/library_index.py` after a re-import.

To re-run the import after a change to the importer or the catalog, run `uv run python scripts/import_library.py examples/library refs/library refs/library-io`. It runs each file in its own process with a 5-minute limit. `scripts/fetch_library_models.py` and `scripts/fetch_library_pdfs.py` download the source files again.

## Assembly patterns

`scripts/mine_patterns.py` finds the joints and part neighborhoods that recur across the connected models and writes each one as a small TDL file under `patterns/`. [patterns/PATTERNS.md](patterns/PATTERNS.md) lists them with the number of distinct designs each appears in, and `patterns/patterns.json` adds the models where each was found. The general tables group parts into families (straight beam, frame, pin, 3L pin, medium motor), and the exact tables use catalog part names. Copies of the same robot from different sources count as one design. CrispStrobe models are counted separately, because they may be generated. Re-run the script after a re-import.

## Two ways in

LDraw files (`.ldr`, `.mpd`) go straight through `technik import`, which writes TDL by matching connectors. The import turns parts it can't connect into `place` statements, so each imported model needs a check with `technik validate` and `technik describe` before you trust its mechanism report.

PDF instructions have to be transcribed by hand, as the Advanced Driving Base was. That takes a few hours per model and still needs a second pass against the books.

## Licenses

The LDraw OMR and BrickHub files are CC BY 2.0 (CCAL 2.0) or public domain. `mrubens/fll-practice`, `kuboaki/spike_transporter` and `dlech/pybricks-voice` are MIT. Most other GitHub repositories, Bricksafe and Rebrickable state no license. PrimeLessons and FLLTutorials designs are CC BY-NC-SA 4.0.

The LEGO Education site allows downloads for non-commercial personal use and forbids republishing its content for public or commercial purposes without written permission from LEGO A/S. Transcriptions of LEGO Education, LEGO and FIRST instructions can stay in this repository while it's private, but publishing them would need that permission.
