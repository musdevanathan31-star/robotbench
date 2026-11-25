# Build notes: environment package (M16, no new physics)

Branch `build/environment`. Code is in `src/technik/environment/`, tests in `tests/test_environment_*.py`.

`.gitignore` ignores every folder named `build`, so this file was added with `git add -f`. Later edits to it are tracked normally.

## Done

- `geometry.py`: oriented boxes, footprints seen from above, and the completely in, partly in and outside tests against polygon areas. Touching an outline counts as in (BIOGLOW rule 23). `outside_by` gives how far a shape reaches out of an area.
- `state.py`: `BodyState`, `FieldState`, `FieldEvent` and `MatchSetup`, described below.
- `schema.py`: pydantic models of `environment.yaml`.
- `scoring.py`: the scoring engine with every condition kind in the UX spec.
- `load.py`: reads a folder and lists its problems.

## Next

- Match rules from assembly bounding boxes (inspection, launch, home sections, tokens).
- `examples/environments/training-camp/` with a generated mat image.
- `examples/environments/bioglow-2026/` with hand-checked tests for all 15 missions.
- `technik environment check FOLDER`.
