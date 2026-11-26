# Catalog package (M19)

Branch `build/catalog`. The goal is that every Core Set 45678 and Expansion Set 45681 build in `examples/spike/` uses only catalog parts, with no `place` statement or posed `use` where a part can connect.

## Done

Seven parts that the examples used as `ldraw:` references are in `src/robotbench/data/catalog.yaml`, and the examples now use the catalog names.

| Catalog name | LDraw | Part |
|---|---|---|
| `brick-2x4` | 3001 | Brick 2 x 4 |
| `plate-2x8` | 3034 | Plate 2 x 8 |
| `brick-curved-2x2` | 15068 | Slope Brick Curved 2 x 2 x 0.667 |
| `brick-curved-8x2` | 42918 | Slope Brick Curved 8 x 2 |
| `pin-with-hole` | 15100 | Technic Pin with Friction with Perpendicular Pin Hole |
| `tile-1x1-round-eye` | 98138p07 | Tile 1 x 1 Round with Eye Pattern |
| `cross-block-2x3` | 32557 | Technic Cross Block 2 x 3 (Pin/Pin/Twin Pin) |

Connector fixes in `src/robotbench/data/overrides.yaml`:

- `brick-curved-2x2` (15068): four antistuds on the flat underside and no stud. The LDCad data put two antistuds 8 LDU up inside the slope.
- `brick-curved-8x2` (42918): the data's pin and stud under the high end are dropped.
- `panel-curved-3x11` (11954): five pin holes in the bottom face, `bottom[1]` to `bottom[5]` from the -Z end. The part draws them with `peghole.dat`, which has no LDCad data.
- `chicken` (95342): one antistud under the feet.

Files converted from `place` or posed `use` to connections. Positions were checked against the previous version; parts only move where the pose was wrong.

- Goal book 1: the kicker plate hangs from the magenta brick on the 3 axle.
- Game Module: the stack, two tower slopes and the chicken.
- Automate It: the motor in book 1 (angle hints on the base pins close the loop), the second link in book 2.
- Broken book 2: the base unit is placed through its 3L pin.
- Design for Someone: both curved panels sit on the bottom holes, and the four 3 x 3 blocks hang on their pins.
- Going the Distance: the eye tiles sit on the round bricks. They were 16 LDU too high.
- Help: the eye jumper plates sit on the round bricks. They were 16 LDU too high.
- Keep It Really Safe book 2: the back beam hangs on two 3L pins in the panel's bottom holes.
- Out of Order: the bridge stacks on studs. Only its first brick is placed, as a loose object.
- Place Your Order: the curved slopes sit on the bricks; the loose brick pairs stack on antistuds.
- Rain or Shine: the feet and eyes are joined on studs, with no one-part subassemblies.
- Repeat 5 Times: the end cap slopes and the eyes are joined on studs.
- What Is This: the curved slopes sit on the bricks. They were 16 LDU too high.
- Wind Speed: the dish sits on the round brick, and the full model places the motor part through its joints.
- Stacked bricks and slopes in the Driving Base cube, Coach, Help, Ideas the LEGO Way, Keep It Safe book 2 and Track Your Packages book 1 now join the antistuds. They joined a brick's bottom tube, `hole[i]`, which sits 8 LDU above the antistud and sank each upper part 8 LDU. No other part moved, and no file gained a diagnostic.

Tests: `tests/test_catalog_sets.py` checks that no SPIKE example names an `ldraw:` part, that `place` and posed `use` appear only for the parts in its allow list, the new connectors, and that five converted files load with no errors, W504 or W506. The W504 case in `tests/test_checks.py` now uses `ldraw:3002`, since 3001 is in the catalog.

`docs/parts.md` is regenerated with `robotbench catalog docs -o docs/parts.md --sheets ../out/sheets`, and `examples/spike/README.md` lists the remaining gaps.

## Open problems

These keep M19 from meeting its exit criterion in full.

- Super Clean-Up books 1 and 2: the base unit keeps its pose. When the unit is placed through the two connector pins in the hub instead, six loops in the grabber fail with E401, and no angle or side hint fixed them, so the unit placement in `src/robotbench/tdl/assemble.py` needs work.
- Track Your Packages book 2: the slider unit keeps its pose, because the book's joint onto the black block's pins doesn't close in the solver.
- The 45678 and 45681 inventories: parts in the sets that no example uses are not checked yet. Most catalog entries lack `in_set` data for color variants.
- Solver state carries over between loads in one process, even when each file gets its own `Catalog`. Loading the Driving Base cube before Coach gives Coach two E401 errors and moves two of its pins one stud; loading Coach alone gives none. The Dozer on the Advanced Driving Base shows the same thing with ten E401 errors. Compare results with each file loaded in a fresh process.

## Places that stay

An anchor's own `place` stays. So does a `place` or posed `use` for a part that touches nothing it can join:

- Loose objects: the four crates, the two marker wheels, the Automate It book 3 loads, the Brain Game trays, the Goal book 2 pieces, the Keep It Safe valuables, the Out of Order bridge, the Place Your Order marker and brick pairs.
- Parts that rest without a joint: the Game Module rack and arm beams, the Help color sensor and yellow stack, the Hopper and Going the Distance cable clips, the Broken book 1 subassemblies and the rack arm in book 2.
- Break Dance link: its two towballs sit 0.4 studs apart along their axes, so the link tilts about 5 degrees. The solver turns a part on a ball joint only about the ball's axis, so a two-socket mount leaves a 0.6 LDU gap. This needs a spherical joint with two free angles in `src/robotbench/tdl/assemble.py`.
- Going the Distance pupils: a 1 x 1 round tile seated in the hole of a 2 x 2 round tile has no connector pair. It needs a new joint kind, or a male connector under the 1 x 1 tile.
- Ideas the LEGO Way eye brick: the transcribed head has no free hole for its axle pins.
- Dozer on the Advanced Driving Base: in the book, two red bush pins in the magenta frame are pushed in one stud into the Dozer's frame. The `examples/spike/advanced-driving-base/` files keep the pins where they are, and this package doesn't edit them, so the Dozer keeps its pose. The adb package can move the pins and then the Dozer can join them.
- Veggie Love carriage and second rack, Track Your Packages book 1 pieces, Driving Base cube and stand: these rest on other parts or on the table.

## Notes for other packages

- Loading many files with one shared `Catalog` gives different E401 results than loading each file with its own. Some solver state carries over between loads. Validate one file per catalog when comparing results.
- `docs/build/` is ignored by `.gitignore` (the `build/` pattern), so this file is added with `git add -f`.
