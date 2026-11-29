# Assembly library

This folder collects SPIKE Prime robots and other LEGO robot models written in TDL, so you can compare how different builders make drive bases, gear reductions, lift arms, grippers and attachment mounts. TDL is this repository's text format for LEGO models, and a TDL file lists each part and how it connects to the others. The models from LEGO Education's building-instructions page are copied by hand into `examples/spike/competition/` and `examples/spike/lessons/` instead, and this folder holds everything else.

## Source survey

The four files in `sources/` list every set of building instructions and every model file that was found on November 24, 2026.

LDraw is a free file format that describes a LEGO model one part at a time, and Studio is BrickLink's building program, which saves `.io` files. The free LDraw and Studio files were downloaded on November 24, 2026 into `refs/library/`, with one folder for each source. There are 599 files (320 `.ldr`, 267 `.mpd` and 12 `.io`), and together they take up 42 MB.

`refs/` is listed in `.gitignore`, so git keeps these files out of the repository. `refs/library/manifest.json` gives the URL, the size and the SHA-256 of each file. A SHA-256 is a long code worked out from a file's contents, and any change to the file gives a different code.

The instruction PDFs were downloaded the same day into `refs/library-pdf/`, along with a few `.zip`, `.lxf` and `.mpd` files that were listed next to them. That's 341 files and 3.9 GB, sorted into folders by survey, by set or family, and by model. `refs/library-pdf/manifest.json` gives each file's URL and SHA-256. The 48 LEGO Education PDFs that were already in `refs/spike-bi/` weren't downloaded a second time.

| File | Entries | What it covers |
|---|---|---|
| `survey-lego-education.yaml` | 43 | SPIKE Prime Core Set 45678 and Expansion Set 45680/45681 models from education.lego.com. 42 have direct PDF links, and Getting Started 2 is in the SPIKE App only. |
| `survey-related-sets.yaml` | 230 | Robot Inventor 51515 (11), FLL mission models 2020 to 2026 (104), FLL team robots (9), third-party SPIKE robots such as PrimeLessons Droid Bot and the CMU builds (23), EV3 Education (64), EV3 31313 (18) and SPIKE Essential (1). 216 have direct PDF links. |
| `survey-books.yaml` | 30 | Books and free guides. They are Isogawa's 10 idea books, Kmiec's Technic Builder's Guide, the Valk and Benedettelli MINDSTORMS books, two Packt SPIKE Prime and Robot Inventor books, and free material from Sariel, PrimeLessons and Pybricks. The No Starch titles sell as DRM-free PDFs for $14.99 to $27.99. None comes with LDraw or Studio files. |
| `survey-digital-models.yaml` | 65 | LDraw, Studio and Mecabricks files from the LDraw OMR, BrickHub, Bricksafe, GitHub, Rebrickable and Mecabricks. 38 are LDraw files, and 38 are free with a direct URL. |

## Imported models

On November 25, 2026, the downloaded LDraw files were imported into TDL, with one folder for each source under `examples/library/`. Each Studio `.io` file has an LDraw copy of its model inside it, saved as `model.ldr`. Those copies were pulled out into `refs/library-io/` and imported with a `studio-` prefix.

A connector is a spot on a part where another part attaches, such as a pin hole or a stud. [INDEX.md](INDEX.md) lists all 444 different models with how many parts each one has, what share of those parts are joined by connectors and how many errors it has. Of the 444, 248 import with no errors and with at least 70% of their parts connected. `import-report.json` has the raw numbers. After you import again, run `python scripts/library_index.py` to rebuild the index.

To run the import again after a change to the importer or the catalog, run `uv run python scripts/import_library.py examples/library refs/library refs/library-io`. It runs each file in its own process and stops any file that takes longer than 5 minutes. `scripts/fetch_library_models.py` and `scripts/fetch_library_pdfs.py` download the source files again.

## Assembly patterns

`scripts/mine_patterns.py` looks through the connected models for joints and groups of neighboring parts that show up again and again. It writes each one as a small TDL file in `patterns/`.

[patterns/PATTERNS.md](patterns/PATTERNS.md) lists the patterns with the number of different designs each one appears in, and `patterns/patterns.json` also names the models where each pattern was found. The general tables sort parts into families (straight beam, frame, pin, 3L pin, medium motor), and the exact tables use the part names from the catalog.

When the same robot comes from more than one source, all its copies count as one design. Models from CrispStrobe are counted separately, because a program may have generated them. Run the script again after each new import.

## Adding a model

LDraw files (`.ldr` and `.mpd`) can go straight through `technik import`, which writes TDL by matching up the connectors on neighboring parts. When the import can't connect a part, it writes that part as a `place` statement, which sets the part at a fixed position without joining it to anything. That's why you should check each imported model with `technik validate` and `technik describe` before you trust what its mechanism report says about how it moves.

PDF instructions have to be copied into TDL by hand, the way the Advanced Driving Base was. That takes a few hours for each model, and the result still needs a second check against the book.

## Licenses

The files from the LDraw OMR (Official Model Repository) and BrickHub are CC BY 2.0 (CCAL 2.0) or public domain. `mrubens/fll-practice`, `kuboaki/spike_transporter` and `dlech/pybricks-voice` are MIT. Most other GitHub repositories, Bricksafe and Rebrickable don't state a license. PrimeLessons and FLLTutorials designs are CC BY-NC-SA 4.0.

The LEGO Education website lets people download its files for non-commercial personal use. It doesn't allow anyone to republish its content for public or commercial purposes without written permission from LEGO A/S. The hand-made copies of LEGO Education, LEGO and FIRST instructions can stay in this repository while it's private, but publishing them would need that permission.
