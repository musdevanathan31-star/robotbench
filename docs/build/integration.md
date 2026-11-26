# Build integration

Branch `build/integration` holds the seven build packages merged together, plus the code that connects them. It was built in worktree `worktree-wf_a59077fe-16a-15`. The worktree started at `b67d80f` (the master commits that add the FLL field world and the BIOGLOW field), not at `702b6be`, so those three master commits are in this branch too.

To pick up from here, run `git merge --no-edit build/integration` in your worktree and read this file.

## What merged

Each branch was merged with `git merge --no-edit` in the order below, and `refs/heads/build/integration` was moved to each merge commit.

| Branch | Merge commit | Notes |
|---|---|---|
| `build/shell` | `3e55b32` | Clean |
| `build/adb` | `d8b0c8e` | Clean |
| adb verify fix `3bf6768` | `9bca41d` | Clean |
| `build/catalog` | `7e1f2f5` | `README.md` merged automatically |
| `build/environment` | `db5f121` | `src/robotbench/cli.py` merged automatically |
| `build/testrunner` | `58b9a1e` | `src/robotbench/cli.py` merged automatically |
| testrunner verify fix `d15d091` | `2f3ca1d` | Clean |
| `build/liveruns` | `6d7572a` | `docs/virtual-environment.md` merged automatically |
| liveruns verify fixes up to `2508556` | `dd75bde` | Clean |
| `build/builder` | `7895c24` | Two conflicts, below |

The verify agents for adb, testrunner and liveruns couldn't move their `build/*` refs from their worktrees, so their fixes were only on `worktree-wf_a59077fe-16a-8`, `-6` and `-13`. Each fix branch is a fast-forward of its `build/*` branch, so this branch merges those commits right after the package branch. The `build/adb`, `build/testrunner` and `build/liveruns` refs themselves still point at the old commits. The liveruns fixes add `docs/build/liveruns.md` and change `.gitignore` so `docs/build/` is tracked.

## Conflicts

Both conflicts came from `build/liveruns` and `build/builder` editing the same lines in the shell's files. Both sides were kept.

In `src/robotbench/studio/app.py`, the WebSocket loop had the Program tab's `program_tab.MESSAGES` branch on one side and the builder's `kind == "build"` branch on the other. The loop now has both, Program tab first. Ruff then flagged the import block, which the merge had left out of order, and `ruff check --fix` sorted it.

In `src/robotbench/data/web/index.html`, the help table's keyboard rows had the run shortcuts on one side and the builder shortcuts on the other. Both sets are in the table. Each side had its own Esc row, so they're now one row that reads "Stop the run in the Program tab, or put the part back in the list in the Build tab". The two Esc handlers don't clash in code: `program.js` acts only while a run is going, and `builder.js` acts only while a part is being carried.

No test failed after the merges, so no merge fix commits were needed.

## Connections between packages

Three commits connect the packages where they meet. None of them touch `src/robotbench/physics/`.

`f119d05` scores test runs with `robotbench.environment`. `robotbench.environment.scoring.score_run(field, world, hub)` is the hook that `robotbench.testing.checks.score` already called. It returns None for a mat image, so score, total and robot-in-home checks are skipped with the reason "The field is a mat image, so there are no missions to score." For an environment folder (or its `environment.yaml`) it returns the total, the points per mission id, a list for display and the environment's name. A world whose `state()` gives a `FieldState` is scored as it stands, with its events, and the result has `in_home`. Every other world is scored on the field as it was set up, through `StaticField` with placeholder body boxes, and the result has `static_field: true`. `robotbench.testing.world.build` no longer refuses an environment field. It uses the environment's mat image and printed mat size, so start positions in the test file are in the environment's mat coordinates.

`a3d6694` fills the Program tab's score panel. When `project.yaml` has `environment:` (a folder path, absolute or relative to the project), `ProgramTab._score` scores each finished run before `run_done` goes out. `run_done` carries `score`, and `program.js` shows the total and each mission with points, such as "T3 Markers standing 10". A missing folder shows "Environment not found", and a scoring error shows "Scoring failed" with the message. The panel clears when the next run starts. Saved runs write `environment` and `score` into `result.json`, and a replayed run shows the saved score.

`41f32f6` adds the Tests tab. `src/robotbench/studio/tests_tab.py` handles `tests_list`, `test_run` and `test_stop`, and `src/robotbench/data/web/tests.js` draws the tab. The tab lists `tests/*.test.yaml` with each file's title and its last report, runs the picked test with `robotbench.testing.run.run_test` in a thread (the runs go to worker processes the same way as `robotbench spike test`), fills one cell per run as it finishes, and shows the perfect-conditions result, the random-changes pass count, the score range, one line per check, the advice line and the changes waiting for physics. The report is saved as `reports/<date>-<test>/report.json`.

`tests/test_integration.py` covers all three. One test in it runs the line-follow example on the training camp environment for 1 s and checks it scores 10 (the two markers standing at their start, mission T3).

The Tests tab was also checked in Edge through Playwright at 1280x600 on a scratch project with the line-follow test at 2 runs. The list, the cells, the summary and the saved report all appeared, with no page errors. The Program tab's score panel wasn't checked in a browser. Its server side is covered by the tests.

## Test result

`uv sync`, then `uv run pytest -q`: 309 passed in 165 s. Slow tests and library tests are included, `tests/test_adb.py` among them. The run straight after the last merge, before the connection commits, gave 302 passed in 170 s.

`ruff check` is clean on every file changed here. It still reports eight problems in the builder's files (`builder.py`, `buildinfo.py`, `buildsession.py`, `sheets.py`), which are six long lines, one import order and one unused loop variable. They came with `build/builder` and weren't changed here.

## What's left, by milestone

### M13, app shell and Advanced Driving Base

- The Describe and Ports tabs in Build are placeholders. After an edit only placement diagnostics show: `run_checks` and the overlap check don't run, and parts named in a diagnostic aren't colored red.
- Whole-file undo and redo with 2 s typing steps.
- The start screen has no Download parts library button, no native folder picker and no Locate folder for a missing project. Show project folder shows the path and doesn't open Explorer.
- three.js, CodeMirror and Blockly load from pinned unpkg URLs. The milestone asks for vendored libraries.
- A takeover from a second `robotbench studio` process rewrites the lock without telling the first server.
- A project opened from the start screen pays the 6 to 10 s first placement, because only a project named on the command line is prewarmed.
- The context bar's Environment dropdown still shows "None" and is disabled. It doesn't read `project.yaml` yet, so you set the environment by editing `project.yaml`.
- `tests/test_adb.py` checks 0 overlaps and that both wheels and both casters are within 1 mm of the robot's lowest point, and it passes here. The dozer on the ADB still has 10 overlap errors, nine inside the dozer and one at `dozer/front_ring` against `adb/front/left_post_pin_1`.

### M14, live runs

- Compare with run (a saved run as a transparent ghost robot).
- Clicking the force sensor in the 3D view. The Ports tab's Press button works.
- The My blocks category, because the block interpreter has no procedures.
- The block workspace layout is lost on save.
- Program starts, referee setup, variants and named start positions wait for M16, and the Random changes panel is M17.
- `RunWorld` in `studio/live.py` doesn't use `physics.field.FieldWorld` yet, so a live run has no mission models and its score is the field as set up.

### M15, contact and sensors

Not in these branches. It's the physics session's work.

### M16, FLL environments

- The Field and Match tabs are still placeholders. Environment import, two-mark placement, area drawing and mat photo straightening belong there.
- The BIOGLOW mission models need transcribing, with bodies and joints filled with TDL part ids, then joint limits and box sizes tuned with Check scoring.
- Check the M06 fragment count (4) and the M14 seed count (4) against the building instructions.
- `physics.field.FieldWorld.state()` returns a plain dict with names like `m03/flag`. Nothing converts it to the `FieldState` that scoring reads (names like `m03.flag`, boxes for areas). Once that adapter exists, `score_run` scores the moved models and reports `in_home`.
- The exit check, a scored run on an imported field that matches a hand count, needs that adapter and physics contact.
- Random referee placement at reset isn't applied.

### M17, test runner

- Inputs aren't copied into the report folder. The report keeps SHA-256 hashes.
- Attachments, arm angles at the start, start areas, referee setup, variants and match tests are parsed and noted in the report, and wait for M16.
- Nine random changes wait for physics: per-tire friction, low battery, table tilt, mat patches and waves, worn tires, room light, mission model offsets and bendy beams.
- The Tests tab has no setup form. You write the `.test.yaml` file by hand. It also has no end-position plot, score plot, runs table, Find what breaks it button, replay, or HTML report export.
- The exit check needs a 20-run report for one mission with a real mission score, which needs the M16 field world.

### M18, builder

- Check the Build tab in a browser against `docs/ux/studio-ux.md`: keyboard access to the palette and the chooser, connector markers near the cursor, and the Try panel.
- The library offers only the starting robots and `examples/fll/bioglow`. A wider library needs a folder layout agreed with the shell package.
- Clear the eight ruff findings in the builder's files.

### M19, catalog

- Super Clean-Up books 1 and 2 and Track Your Packages book 2 still use a pose, because their joints don't close in the solver (`src/robotbench/tdl/assemble.py`).
- The Break Dance link needs a ball joint with two free angles in the solver.
- Going the Distance has no connector for a 1x1 round tile in the hole of a 2x2 round tile.
- The Ideas the LEGO Way eye brick has no free hole for its pins.
- The dozer can join the ADB frame once the two red bush pins move one stud.
- Parts in the 45678 and 45681 inventories that no example uses aren't checked.
- Six files stack bricks on the bottom tubes instead of the antistuds, so the upper brick sits 8 LDU too low.
- Solver state carries over between loads in one process. Loading the cube before Coach gives Coach two E401 errors. Each file loaded alone is clean.
