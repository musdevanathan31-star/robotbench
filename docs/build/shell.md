# Build notes: app shell (M13)

Branch `build/shell`. This file records what's done, what's left, and what the live-runs, builder and other packages need to know to build on the shell.

## Status

Done:

- `technik studio [PROJECT_DIR]` starts a Starlette app on uvicorn at 127.0.0.1 (port 8780, or a free one) and opens the browser. With a project folder it opens that project, and without one it opens the start screen.
- Project folders in the UX spec's format. "New project" always makes a new folder, and adds " 2", " 3" when the name is taken.
- One session per project. A second tab gets "This project is open in another tab." with "Open here instead".
- The mesh cache, one `.glb` per LDraw part and color, served at `/mesh/<key>.glb`.
- `/ws` sends the scene and transform updates and accepts model text edits. Placement runs on the server through `tdl.assemble`, and diagnostics go back to the page.
- The page in `src/technik/data/web/`: top bar, the five tabs, a context bar per tab, the Build area with the model text pane, the 3D view and the Checks tab. Field, Program, Match and Tests show the empty-state text from the UX spec.
- Unsent edits are kept in browser storage and shown as "N changes not saved" until the server confirms them. They're sent again on reconnect.
- Speedups in shared code, needed for the 1 s edit target (see "Changes outside studio").

Left for later packages or a later pass:

- Describe and Ports tabs are placeholders. Validation beyond placement (`run_checks`, the overlap check) isn't run after an edit yet. Parts named in a diagnostic aren't colored red in the 3D view, because diagnostics don't carry instance ids.
- Undo and redo across the whole file (the UX spec's 2 s typing steps). CodeMirror's own undo works inside the text pane.
- The start screen has no "Download parts library" button. It tells the student to run `technik ldraw fetch`. There's no folder picker: folders are typed as paths, because a browser page can't open a native folder dialog.
- "Show project folder" shows the path in the top bar. It doesn't open Explorer.
- Recent projects have "Remove from list" but no "Locate folder".
- The Advanced Driving Base fix (0 overlaps, wheels and casters on the floor) is model data, not shell code, and isn't done here.
- The plan says to vendor three.js, Blockly and the code editor. This package loads them from pinned unpkg URLs, as the build instructions say: three.js 0.160.0 and CodeMirror 5.65.16.

## Measurements

Measured on November 25, 2026 on this machine, with other build agents running at the same time.

| What | Result | Target |
|---|---|---|
| Advanced Driving Base, browser load: page navigation to the scene drawn, `technik studio PROJECT` started 3 s before | 0.73 s | under 5 s |
| Same, first run with an empty mesh cache, server already warm | 1.75 s | under 5 s |
| Model text edit, edit sent to the moved pin drawn, Chromium | 0.24 to 0.33 s over 6 edits | under 1 s |
| Same, counted from the last keystroke (includes the 500 ms wait) | 0.75 to 0.85 s | |
| Server only (`tests/test_studio.py::test_server_session`): connect to scene plus all 49 meshes fetched, after prewarm | 0.25 s | under 5 s |
| Server only: edit sent to transforms received | 0.25 to 0.41 s | under 1 s |
| Placement of the Advanced Driving Base, first time in a fresh process | 6 to 10 s | |

The first placement in a fresh process is slow because the catalog loads part meshes and closes two loops. `technik studio PROJECT` places the robot in a background thread as soon as the server starts, so the browser's first request finds the work done. A project opened from the start screen pays that cost on its first open.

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
| `cli.py` | `technik studio`, 11 lines that call `studio.server.run` |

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
| `locked` | `message` | Another tab or another `technik studio` holds the project |
| `release` | | Another tab wants the project. Send unsaved edits, then `released` |
| `released` | `message` | This tab no longer holds the project |
| `error` | `message`, `fatal` | Shown in the top bar |
| `pong` | `t` | Answer to `ping`, with the page's `t` |

Placement fields are `file`, `seq`, `name`, `diagnostics`, `errors`, `warnings`, `parts` and `seconds`. A diagnostic is `{code, path, message, fix, line, severity}`, from `Diagnostic.to_dict` plus `severity`. A `path` with a `:` comes from an imported file, and the page doesn't mark those lines in the text pane.

Instance ids are the TDL instance ids (`front/frame`, `hub`), with `.<body>` added for a part's second and later bodies. The live-runs package can send body poses with the same ids in `transforms` messages. A frame of the Advanced Driving Base is 238 instances, about 40 to 45 KB as JSON when every instance moves. Float32 binary would be 238 x 64 bytes, about 15 KB, if 30 frames per second turns out to need it.

Edits that arrive while a placement runs are placed together when it finishes, so a fast typist never queues more than one placement.

## The one-tab lock

`Session.owner` is the tab that holds the project. The owner's tab id and the server's process id are written to `.studio-lock.json` in the project folder and removed when the owner disconnects. A tab that connects while another tab holds the project gets `locked`. "Open here instead" sends `take_over`, the server sends `release` to the owner, waits up to 3 s for `released` or a disconnect, then gives the project to the new tab.

If `.studio-lock.json` names another process that's still running, a second `technik studio` on the same project reports "This project is open in another technik studio window." Taking over from there rewrites the lock, but the first server isn't told, so both could write the files. That case needs a check before each write if it turns out to matter.

## Changes outside studio

These are small and change no results. The packages that merge `build/shell` get them too.

- `solve/loops.py` keeps the joint angles of each loop it closed, keyed by the connections on the loop. A later placement of the same loop tries the saved angles first and uses them only if every loop still closes. Placing the Advanced Driving Base again dropped from about 2 s to about 0.4 s of build time, with identical part positions. `test_loop_cache_places_the_same` checks the positions.
- `tdl/parse.py` keeps parsed imported files. A cached file is used only when its text and the text of every file it imports are unchanged, and the caller gets a deep copy. `Document.deps` lists the imported files with their text. Parsing the Advanced Driving Base's five files dropped from about 0.4 s to about 0.04 s.
- `parts/connectors.py`: `Connector.frame` computes the cross product by hand. `np.cross` cost about 10 times as much on 3-vectors, and placement calls it about 25,000 times for the Advanced Driving Base.
- `export/gltf.py` has `export_part_glb` and `gltf_matrix`. The mesh and material code is a class `_Meshes` that `export_glb` uses too, and both write through a temporary file.

## Dependencies

`starlette`, `uvicorn` and `websockets` are in `pyproject.toml` and `uv.lock`. uvicorn runs with `ws="websockets-sansio"`.

## Notes for the physics session

The shell doesn't use the physics code yet. Live runs (M14) will need `world.poses()` from SIM-38 keyed by TDL instance id and body, in LDraw coordinates, so the server can convert them with `gltf_matrix` and send them as `transforms`.

## Testing

`tests/test_studio.py` has 10 tests. Three need the LDraw library and skip without it, and the session test is marked `slow`. A TestClient must be used as a context manager when a test opens two WebSockets, so both run on one event loop the way uvicorn runs them (the `clients` fixture does this).

## Open problems

- M13 also asks for the Advanced Driving Base fix. On November 25, 2026, `technik validate --collisions examples/spike/advanced-driving-base/robot.tdl.yaml` reported 234 parts placed with 0 errors and 0 warnings. No test checks that both wheels and both casters touch the floor, so that half of the exit criterion is unverified.
- The web libraries load from unpkg, so the page needs a network connection on first load. M13 asks for them to be vendored.
