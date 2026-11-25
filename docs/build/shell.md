# Build notes: app shell (M13)

Branch `build/shell`. This file records what's done, what's next, and what other packages need to know.

## Done

- `solve/loops.py` keeps the joint angles of each loop it closed, keyed by the connections on the loop. Placing the same model again checks the saved angles against every loop and skips the solve when they still close. A warm re-placement of the Advanced Driving Base went from about 3 s to about 0.5 s on this machine, with identical part positions.
- `export/gltf.py` has `export_part_glb(catalog, ldraw, color, path)` for one part in one color, and `gltf_matrix(m)` to turn an LDraw placement into glTF axes. `export_glb` uses the same mesh code, and both write through a temporary file.

## Next

- `src/technik/studio/`: project folder, mesh cache, scene, session, Starlette app, WebSocket.
- Web page in `src/technik/data/web/`.
- `technik studio` command, timing script, numbers.
