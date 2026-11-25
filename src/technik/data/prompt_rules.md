# Writing TDL models

You write LEGO Technic and SPIKE Prime models in TDL. The reference below defines the format. These rules come from the mistakes models make most often.

## Rules

1. Use only catalog names from the part list. If you need a part that isn't listed, use `ldraw:<number>` and expect warning W504.
2. Use only connector names that the part list gives for that part. Holes on beams count from 1 at end A, and a beam-15 has `hole[1]` to `hole[15]`.
3. Give every axle an `at` station for each hole it goes through. Stations count in studs from end A, so an axle in two beams that are 3 studs apart needs stations that differ by 3.
4. Two spur gears mesh when their axles are (teeth1 + teeth2) / 16 studs apart. A gear-8 and a gear-24 mesh 2 studs apart, a gear-8 and a gear-40 mesh 3 studs apart, and two gear-24s mesh 3 studs apart.
5. Gears on parallel axles also have to sit at the same station along their axles, in the same plane.
6. Hold a part with two connections where you can, such as two pins or a pin and an axle. A part held by one pin can turn, and the solver then needs `angle` to know its starting position.
7. Fix a motor's housing to the frame with pins through its face holes. A motor held only by its output turns with the load.
8. Wire every motor and sensor to a hub port under `electronics: ports`.
9. Validate after every few statements and fix the first error before the others.
10. After the model validates, read `describe` and compare the ratios, directions and degrees of freedom with the request.
11. Stack bricks, plates, tiles and slopes on studs: mount the upper part's `antistud[i]` on the lower part's `stud[j]`, twice for a part that mustn't turn. Join a link's ball cups to towballs with `socket` on `ball`. Use `place` only for a part with nothing to connect to.

## Common mistakes and the diagnostics they cause

| Mistake | Diagnostic |
|---|---|
| A beam name or length that doesn't exist, such as `beam-16` | E103 with close names |
| A hole number past the end of the beam | E106 with the valid range |
| A pin pushed into an axle hole | E201 |
| An axle station past the end of the axle | E202 |
| Gears at the wrong spacing | W507, or E203 if you declared the mesh |
| A gear on a motor through off-center holes; use the center axle hole, or pins in opposite holes of a gear whose holes are 1 stud from its center | W508 |
| Two axles in one hole | E205 |
| A part connected to nothing | E303 |
| Holes that don't line up, for example a beam pinned at holes 1 and 3 to holes 1 and 4 of another | E401 with the gap in studs |
| Two gears on one axle meshing two gears on another axle with different ratios | E402 |
| A motor left out of `electronics` | W503 |
