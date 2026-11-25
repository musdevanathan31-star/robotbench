# Catalog package (M19)

Branch `build/catalog`. The goal is that every Core Set 45678 and Expansion Set 45681 build in `examples/spike/` uses only catalog parts, with no `place` statement or posed `use` where a part can connect.

## Done

- Added seven parts to `src/technik/data/catalog.yaml` that the examples used as `ldraw:` references, and replaced the references with the catalog names.

| Catalog name | LDraw | Part |
|---|---|---|
| `brick-2x4` | 3001 | Brick 2 x 4 |
| `plate-2x8` | 3034 | Plate 2 x 8 |
| `brick-curved-2x2` | 15068 | Slope Brick Curved 2 x 2 x 0.667 |
| `brick-curved-8x2` | 42918 | Slope Brick Curved 8 x 2 |
| `pin-with-hole` | 15100 | Technic Pin with Friction with Perpendicular Pin Hole |
| `tile-1x1-round-eye` | 98138p07 | Tile 1 x 1 Round with Eye Pattern |
| `cross-block-2x3` | 32557 | Technic Cross Block 2 x 3 (Pin/Pin/Twin Pin) |

- `overrides.yaml` fixes the LDCad data of the two curved slopes: 15068 gets four antistuds on its flat underside and no stud, and 42918 loses a pin and a stud that the data reads from the tube under its high end.

## Next

- Convert `place` statements and posed `use` statements to connections, file by file.
- Add a test that every SPIKE example uses only catalog parts.

## Decisions

- An anchor's own `place` statement stays. So does a `place` for a separate object that touches nothing, such as the four crates, the two marker wheels or loose game bricks.

## Notes for other packages

- None yet.
