# Build notes: app shell (M13)

Branch `build/shell`. This file records what's done, what's left, and what the live-runs, builder and other packages need to know to build on the shell.

## Status

Done:

- `robotbench studio [PROJECT_DIR]` starts a Starlette app on uvicorn at 127.0.0.1 (port 8780, or a free one) and opens the browser. With a project folder it opens that project, and without one it opens the start screen.
- Project folders in the UX spec's format. "New project" always makes a new folder, and adds " 2", " 3" when the name is taken.
- One session per project. A second tab gets "This project is open in another tab." with "Open here instead".
- The mesh cache, one `.glb` per LDraw part and color, served at `/mesh/<key>.glb`.
- `/ws` sends the scene and transform updates and accepts model text edits. Placement runs on the server through `tdl.assemble`, and diagnostics go back to the page.
- The page in `src/robotbench/data/web/`: top bar, the five tabs, a context bar per tab, the Build area with the model text pane, the 3D view and the Checks tab. Field, Program, Match and Tests show the empty-state text from the UX spec.
- Unsent edits are kept in browser storage and shown as "N changes not saved" until the server confirms them. They're sent again on reconnect.
- Speedups in shared code, needed for the 1 s edit target (see "Changes outside studio").
- The field of a project's environment in the 3D view, and a simple Field tab (see "The field").
- The starting choice "BIOGLOW 2026-27: Advanced Driving Base on the BIOGLOW field". It sets `environment` to the repository's `examples/fll/bioglow/field`, copies every attachment in `examples/fll/bioglow` into `attachments/` and every `.llsp3` in `handouts/programs` into `programs/`, and writes one start position per run in `handouts/missions.yaml`, named like "M01 push bar", with its attachments, mount statements and program. The first one is the project's start.
- At start, `robotbench studio` drops recent projects whose folder is gone or sits under a Temp, tmp or scratchpad folder or the system temp folder (`project.prune_recent`).

Left for later packages or a later pass:

- Describe and Ports tabs are placeholders. Validation beyond placement (`run_checks`, the overlap check) isn't run after an edit yet. Parts named in a diagnostic aren't colored red in the 3D view, because diagnostics don't carry instance ids.
- Undo and redo across the whole file (the UX spec's 2 s typing steps). CodeMirror's own undo works inside the text pane.
- The start screen has no "Download parts library" button. It tells the student to run `robotbench ldraw fetch`. There's no folder picker: folders are typed as paths, because a browser page can't open a native folder dialog.
- "Show project folder" shows the path in the top bar. It doesn't open Explorer.
- Recent projects have "Remove from list" but no "Locate folder".
- The Advanced Driving Base fix (0 overlaps, wheels and casters on the floor) is model data, not shell code, and isn't done here.
- The plan says to vendor three.js, Blockly and the code editor. This package loads them from pinned unpkg URLs, as the build instructions say: three.js 0.160.0 and CodeMirror 5.65.16.

## Measurements

Measured on November 25, 2026 on this machine, with other build agents running at the same time.

| What | Result | Target |
|---|---|---|
| Advanced Driving Base, browser load: page navigation to the scene drawn, `robotbench studio PROJECT` started 3 s before | 0.73 s | under 5 s |
| Same, first run with an empty mesh cache, server already warm | 1.75 s | under 5 s |
| Model text edit, edit sent to the moved pin drawn, Chromium | 0.24 to 0.33 s over 6 edits | under 1 s |
| Same, counted from the last keystroke (includes the 500 ms wait) | 0.75 to 0.85 s | |
| Server only (`tests/test_studio.py::test_server_session`): connect to scene plus all 49 meshes fetched, after prewarm | 0.25 s | under 5 s |
| Server only: edit sent to transforms received | 0.25 to 0.41 s | under 1 s |
| Placement of the Advanced Driving Base, first time in a fresh process | 6 to 10 s | |

The first placement in a fresh process is slow because the catalog loads part meshes and closes two loops. `robotbench studio PROJECT` places the robot in a background thread as soon as the server starts, so the browser's first request finds the work done. A project opened from the start screen pays that cost on its first open.

The browser numbers come from `window.studioTiming` in the page (`sceneShownMs` and `edits`), read with Playwright. `uv run --with playwright python scripts/studio_timing.py` repeats the measurement on a new Advanced Driving Base project and exits with 1 when a target is missed. A run on November 25, 2026 gave a 0.95 s load and 0.18 to 0.21 s per edit (0.70 to 0.73 s from the keystroke), in headless Edge. The server numbers are printed by `uv run pytest tests/test_studio.py -k server_session -s`, which also asserts both targets.

## Server module layout

| Module | What it holds |
|---|---|
| `studio/server.py` | `run(project_dir, port, open_browser)`: picks a port, prewarms the project, opens the browser, runs uvicorn. Sets `OPENBLAS_NUM_THREADS=1` before numpy loads, because OpenBLAS failed to allocate its per-thread buffers in placement threads on a busy machine |
| `studio/app.py` | `create_app(studio)`, the routes, and `Studio`: the shared catalog, mesh store, sessions, project tokens and prewarmed placements |
| `studio/session.py` | `Session` (one per project): the owner tab, the lock file, file reads and writes, and the placement loop. `Client` wraps one WebSocket |
| `studio/scene.py` | `place_text(text, source, catalog, meshes)` returns a `Placement`: instances, diagnostics, counts and time. `PLACE_LOCK` keeps one placement at a time in the process |
| `studio/meshes.py` | `MeshStore`, `mesh_key(ldraw, color)`, `parse_key(key)` |
| `studio/project.py` | Project folder format, `new_project`, `open_project`, the recent list, starting robots |
| `data/web/index.html`, `studio.css`, `studio.js` | The page. `studio.js` has the `View` class (three.js scene, orbit controls, view buttons, double-click to center) and the project screen |
| `cli.py` | `robotbench studio`, 11 lines that call `studio.server.run` |

To add a tab's content, replace its `<section id="area-NAME">` in `index.html` and add the code to `studio.js` or a new module file next to it. The 3D view is one element, `#view3d`, moved into the area that shows it. Program and Field should move it into their own slot the same way Build does.

To add a message type, add a branch in the `ws` handler in `app.py` and a method on `Session`, and a case in `onMessage` in `studio.js`.

## HTTP routes

| Route | Use |
|---|---|
| `GET /` | The page. `?p=<token>` opens a project, and no `p` shows the start screen |
| `GET /web/<file>` | Page files, sent with `Cache-Control: no-cache` |
| `GET /mesh/<key>.glb` | One part in one color. 404 if the part can't be found |
| `GET /api/start` | `{library, library_error, recent, starters, default_parent, opened}` |
| `POST /api/new` | `{name, parent, robot, make_parent}` returns `{token, path}` or `{error}` |
| `POST /api/open` | `{path}` returns `{token, path}` or `{error}` |
| `POST /api/forget` | `{path}` removes a recent project |
| `WS /ws?p=<token>&tab=<id>` | The session |

A token is the first 12 hex digits of the SHA-1 of the project's resolved path in lower case. The server only opens tokens it has seen through the command line, `/api/new`, `/api/open` or the recent list. The tab id lives in `sessionStorage`, so a reload keeps it.

## Mesh keys and transforms

A mesh key is the LDraw file name in lower case without `.dat`, with `/` written as `~`, then `-` and the LDraw color code: `3713-71`, `s~3069bs01-0`. Files are written to `<cache>/studio-meshes/<library stamp hash>/<key>.glb` with `export_part_glb`, so a new LDraw library gets a new folder.

Each `.glb` holds one node at the origin in glTF axes (meters, +Y up). An instance's matrix is `gltf_matrix(instance.matrix @ body.matrix)`: the LDraw placement converted with `(x, -y, -z) * 0.0004`. It's sent as 16 numbers in column-major order, rounded to 6 decimals, which is the order three.js `Matrix4.fromArray` reads. The page clones the part's template, sets `matrixAutoUpdate = false` and copies the matrix in.

## WebSocket messages

Every message is a JSON object with a `type`.

From the page to the server:

| Type | Fields | Meaning |
|---|---|---|
| `edit` | `file`, `text`, `id` | The whole text of a project file. `id` increases with every edit the tab sends |
| `open_file` | `file` | Show another model file (owner only) |
| `take_over` | | Ask for the project held by another tab |
| `released` | | Answer to `release`: this tab has sent its edits and lets go |
| `ping` | `t` | Answered with `pong` |
| `field_get` | | Answered with `field_loading` and `field`, or `field_none` or `field_error` |

From the server to the page:

| Type | Fields | Meaning |
|---|---|---|
| `project` | `name`, `root`, `files`, `file` | This tab now holds the project. `files` lists the robot, attachments, pieces and jigs |
| `file` | `file`, `text` | The text of the file on screen. If the page has unsaved edits for it, it shows and sends those instead |
| `placing` | `file` | A placement started. The page shows "Placing" after 300 ms |
| `scene` | placement fields, `instances` | A new set of instances. Each is `{id, part, ldraw, color, mesh, m}` |
| `transforms` | placement fields, `m` | Same instances and meshes as the last scene. `m` maps instance id to its new matrix, only for instances that moved |
| `diagnostics` | placement fields, `kept_last: true`, `message` | The edit has errors and the last good model stays on screen. `message` is "Showing the last model that placed. Fix line N to update." |
| `saved` | `file`, `id` | The file is written with the text of edit `id` |
| `save_failed` | `file`, `id`, `message` | Not written, for example because another tab holds the project |
| `locked` | `message` | Another tab or another `robotbench studio` holds the project |
| `release` | | Another tab wants the project. Send unsaved edits, then `released` |
| `released` | `message` | This tab no longer holds the project |
| `field_loading` | | The server is building the field |
| `field` | see "The field" | The project's environment field |
| `field_none` | | The project has no environment |
| `field_error` | `message` | The environment folder is missing or its models can't be placed |
| `error` | `message`, `fatal` | Shown in the top bar |
| `pong` | `t` | Answer to `ping`, with the page's `t` |

Placement fields are `file`, `seq`, `name`, `diagnostics`, `errors`, `warnings`, `parts` and `seconds`. A diagnostic is `{code, path, message, fix, line, severity}`, from `Diagnostic.to_dict` plus `severity`. A `path` with a `:` comes from an imported file, and the page doesn't mark those lines in the text pane.

Instance ids are the TDL instance ids (`front/frame`, `hub`), with `.<body>` added for a part's second and later bodies. The live-runs package can send body poses with the same ids in `transforms` messages. A frame of the Advanced Driving Base is 238 instances, about 40 to 45 KB as JSON when every instance moves. Float32 binary would be 238 x 64 bytes, about 15 KB, if 30 frames per second turns out to need it.

Edits that arrive while a placement runs are placed together when it finishes, so a fast typist never queues more than one placement.

## The field

A project whose `project.yaml` has `environment:` (a folder, absolute or relative to the project) gets the field in the 3D view. `studio/field.py` reads the folder's `environment.yaml` in the format of `examples/fll/bioglow/field` (see its README): the table and walls, the mat image, size and offset, the areas as `quarter_circle`, `rect` and `union`, and each model file's pose `at: [x, y, heading]`, with the interchangeable models placed on their docks by `dock_setup`.

Each model file is placed on its own in a child process (`python -m robotbench.studio.field FOLDER OUT`), because placing all 16 BIOGLOW models in one TDL file takes more than 25 minutes, and because the solver keeps state between loads in one process. The pose is then applied to every part. The result, one mesh key and one matrix per part body, is written to `<cache>/studio-fields/<hash>.json`. The hash covers `environment.yaml`, every model file, the parts catalog and the poses, so an edit to any of them builds the field again.

The page sends `field_get` after `project`. `robotbench studio PROJECT` also builds the field in a background thread at start. After the field message the server writes the field's part meshes in a background thread.

Measured on November 26, 2026 for BIOGLOW, with other build agents running: 12.9 s to build the field with an empty field cache (16 models, 2,147 part bodies, 529 meshes), 0.06 s from the disk cache. In the browser the field was drawn 1.3 s after page navigation with both caches warm.

Coordinates: the origin is the mat's south-west corner. Mat millimeters run x east and y north. MuJoCo uses the same axes in meters with z up, so a live run's start position is in mat coordinates. In glTF, x is east, y is up and -z is north.

The `field` message:

| Field | Meaning |
|---|---|
| `name` | The environment's name, such as "BIOGLOW 2026-27" |
| `folder` | The environment folder |
| `table` | `{inside_mm, surface_mm, wall_height_mm, wall_thickness_mm, mat_offset_mm}`. `mat_offset_mm` is the mat's south-west corner from the inside south-west corner of the walls |
| `mat` | `{size_mm, image}`. `image` is true when `GET /mat/field.png?p=<token>` has the mat image |
| `areas` | `[{name, color, lines}]`. Each line is a closed outline as `[[x, y], ...]` in mat mm. A `union` gives one line per part |
| `instances` | `[{id, model, part, mesh, m}]`, the same format as `scene` instances. `id` is `<model id>/<instance id>` |
| `models` | `[{id, parts, errors, seconds}]`, one per model file |
| `seconds`, `cached` | Time to get the instances, and whether they came from the disk cache |
| `physics` | The environment folder FieldWorld reads, or null (see "Mission models in runs") |
| `docks` | The dock choice the models are placed with, dock id to model id |

`field.js` draws the field in its own three.js group, separate from the robot's instances, so `scene` and `transforms` never touch it: a 19 mm board, four walls, the mat image on a plane at y = 0, the area outlines and the model parts. It shows "Loading the field" while the server builds and the parts load. `window.studio.fieldView` has `show(on)`, `frame()`, `state` and `info`. The Field tab shows the field, and the Program tab shows it when the mat is the environment's.

## Mission models in runs

With physics on, a run on the environment's mat uses the physics session's `FieldWorld` (docs/build/fieldruns.md), and mission models block the robot and move with it. With physics off they're drawn only, and Run settings says "With physics off, mission models don't block the robot."

The models on screen come from the folder `FieldWorld` reads, so their names, files and poses match the simulation. That's the project's environment folder when `robotbench.environment` can read it. The older studio format of `examples/fll/bioglow/field` can't be read that way, so for it the field takes its models from the folder in `examples/environments` with the same season, `bioglow-2026`, and keeps the table, mat image and area outlines of the project's folder. There's one entry per physical model, named as `FieldWorld` names it (`m06` holds M06 and M07, `tree` holds M08 and M09), and the interchangeable models sit on the project's docks: `docks:` in `project.yaml`, or for a BIOGLOW project made before that setting the team choice of M13 on the mine dock, M14 on the farm dock and M15 on the city dock.

`run_started` has `field` when the run uses `FieldWorld`, and null otherwise:

| Field | Meaning |
|---|---|
| `models` | `[{model, main, parts}]`, one per field instance `model`, in `FieldWorld`'s order. `main` is the field group of most of the model's parts. `parts` maps a part body id (the instance id after `<model>/`) to its field group, only for the parts outside `main` |
| `groups` | The number of field groups, one per rigid body of every model |

Each frame of such a run has two more maps, in the same glTF matrix format as `g`:

| Field | Meaning |
|---|---|
| `f` | Model index (its place in `models`, as a string) to the transform from where the field message drew the model to where its main body is now |
| `fg` | Field group (as a string) to its own transform, only for groups that moved apart from their model's main body, such as a hinged part or a loose piece |
| `ev` | `[[t, text]]`, unplanned contacts in this frame, such as "Hit M07 at 12.4 s". The page lists them in the score box |

The page draws each field instance at `fg[group]`, else `f[model]`, times the matrix from the field message, and at the field message's matrix when the frame has neither. So every frame is complete, and dragging the timeline shows the field at that moment. The models stay where the last frame shown put them until the next run starts, and that run's first frame puts them back where the reset put them. A model still where it's drawn costs nothing in a frame. On BIOGLOW a frame carries the 15 models' `f` entries, about 2 KB, because `FieldWorld` lowers each model to rest on the mat.

`field.js` keeps the instances in `fieldView.models`, with `fieldView.setRun(field)` and `fieldView.applyRun(frame)`. `program.js` calls them from `runStarted` and `applyPoses`.

## The one-tab lock

`Session.owner` is the tab that holds the project. The owner's tab id and the server's process id are written to `.studio-lock.json` in the project folder and removed when the owner disconnects. A tab that connects while another tab holds the project gets `locked`. "Open here instead" sends `take_over`, the server sends `release` to the owner, waits up to 3 s for `released` or a disconnect, then gives the project to the new tab.

If `.studio-lock.json` names another process that's still running, a second `robotbench studio` on the same project reports "This project is open in another robotbench studio window." Taking over from there rewrites the lock, but the first server isn't told, so both could write the files. That case needs a check before each write if it turns out to matter.

## Changes outside studio

These are small and change no results. The packages that merge `build/shell` get them too.

- `solve/loops.py` keeps the joint angles of each loop it closed, keyed by the connections on the loop. A later placement of the same loop tries the saved angles first and uses them only if every loop still closes. Placing the Advanced Driving Base again dropped from about 2 s to about 0.4 s of build time, with identical part positions. `test_loop_cache_places_the_same` checks the positions.
- `tdl/parse.py` keeps parsed imported files. A cached file is used only when its text and the text of every file it imports are unchanged, and the caller gets a deep copy. `Document.deps` lists the imported files with their text. Parsing the Advanced Driving Base's five files dropped from about 0.4 s to about 0.04 s.
- `parts/connectors.py`: `Connector.frame` computes the cross product by hand. `np.cross` cost about 10 times as much on 3-vectors, and placement calls it about 25,000 times for the Advanced Driving Base.
- `export/gltf.py` has `export_part_glb` and `gltf_matrix`. The mesh and material code is a class `_Meshes` that `export_glb` uses too, and both write through a temporary file.

## Dependencies

`starlette`, `uvicorn` and `websockets` are in `pyproject.toml` and `uv.lock`. uvicorn runs with `ws="websockets-sansio"`.

## Notes for the physics session

Live runs send body poses in `run_frames` (docs/build/liveruns.md) and field model poses as described in "Mission models in runs", not as `transforms` messages.

## Testing

`tests/test_studio.py` has 10 tests. Three need the LDraw library and skip without it, and the session test is marked `slow`. A TestClient must be used as a context manager when a test opens two WebSockets, so both run on one event loop the way uvicorn runs them (the `clients` fixture does this).

## Open problems

- M13 also asks for the Advanced Driving Base fix. On November 25, 2026, `robotbench validate --collisions examples/spike/advanced-driving-base/robot.tdl.yaml` reported 234 parts placed with 0 errors and 0 warnings. No test checks that both wheels and both casters touch the floor, so that half of the exit criterion is unverified.
- The web libraries load from unpkg, so the page needs a network connection on first load. M13 asks for them to be vendored.
