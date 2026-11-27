# FLL 2026-27 BIOGLOW attachments

These TDL files model the robot attachments from the 6006 Tech Warriors BIOGLOW mission solutions on YouTube (playlist "FLL 2026-27 BIOGLOW", https://www.youtube.com/playlist?list=PLacUFbb-E-LQ). Every attachment fits the SPIKE Prime Advanced Driving Base in `examples/spike/advanced-driving-base/`. The videos show each attachment as one 3D render and a field run, and the narration describes what it does. The hole choices come from those renders, so read each file's header for what differs from the video.

Each file uses the coordinates of `robot.tdl.yaml`: +X is the robot's front, -Y is up and +Z is the robot's left. A file shows its attachment where it sits on the robot.

## Lift arm

`lift-arm.tdl.yaml` is the Lift Arm from LEGO's Competition Ready building instructions (`lift-arm-bi-pdf-book1of1.pdf`, steps 1 to 21). Most motorized attachments start from it.

- Its 5x7 frame drops into the open center of the magenta front frame.
- The two red pins of the front frame are then pushed in through the magenta frame into the arm frame, as in step 22. `robot.tdl.yaml` shows the pins before that step, sticking out of the front. An arm attachment mounts on the pins' back ends (`front_frame_pin_1.b` and `front_frame_pin_2.b`), and when the app puts it on the robot it pushes the pins in first. That happens in Program tab runs, the mission runner, matches, tests and the robot drawn behind the attachment in Build, so the arm loads with 0 errors. The M09 ramps hang on the front ends (`.a`), so the pins stay out for them.
- The 36-tooth gear under the arm meshes with the 28-tooth gear on the front motor (port D). The 12-tooth and 20-tooth bevels then turn the pivot at 0.47 of the motor's speed.
- The file shows the arm lowered, with the rack pointing forward about 2 to 4 studs above the mat.
- `lift-arm-short.tdl.yaml` keeps steps 1 to 17 and ends in a 7-beam 8.8 studs ahead of the pivot.
- `describe` reports 3 degrees of freedom for the arm. Two of them are the yellow joiners turning on their own pins.

## Files

| Mission | File | Mounts on | Notes |
|---|---|---|---|
| M01 Drone Survey | m01-drone-survey | Right side brace, two pins | Passive. Hangs on the robot's right side, away from the front motor gear |
| M02 Exploding Seeds | m02-exploding-seeds | Lift arm | Axle basket at the rack. The M11 page uses it to lift the M11 seed for Mission 14 |
| M03 Flip the Rock | m03-flip-the-rock | Nothing | Free push frame left at the model. Adds a cross beam the video doesn't show, so the frame can't shear |
| M04 Lucky Leaves | m04-lucky-leaves | Lift arm | Two-prong fork. The header gives the other prong positions |
| M05 Reaching Roots | m05-reaching-roots | Lift arm | Side axle with two round pin joiners that turn on it |
| M06 Leafcutter Frenzy | m06-leafcutter-frenzy | Rear 13-beam, two pins | Passive rear bumper, 1 stud above the mat |
| M07 Humongous Fungus | m07-humongous-fungus | Lift arm | 2x4 L-beam hook. The axle that holds it is a guess |
| M08 Tangled | m08-tangled | Lift arm | The arm with no tool |
| M09 Research Platform | m09-research-platform | Red pins, sticking out | Passive ramps and seed basket. Ramp slope is 53 degrees, steeper than the video's |
| M11 Window to the Past | m11-window-to-the-past | Front frame holes 28 and 30 | Passive. Axles and angle connectors replace the video's flexible hose. Run 2 on the M11 page uses m02 to collect the seed |
| M12 Forest Elder | m12-forest-elder | Lift arm | L-shaped axle hook. The video's combined differential version isn't modeled |
| M13 Keystone Species | m13-keystone-species | Short lift arm | Two upside-down L-beams. The team's brick figure isn't included |
| M14 Seeds of Renewal (20 points) | m14-seeds-of-renewal-a | Short lift arm | Loose seed axle in a cross block |
| M14 Seeds of Renewal (40 points) | m14-seeds-of-renewal-b | Red pins, pushed in | Four-bar delivery linkage and loose spreader frame. Thin triangles and a wheel replace the plate wedge |
| M15 Biocentric Architecture | m15-biocentric-architecture | Red pins, pushed in | Long arm on the lift arm base, hanging axle and passive slope |

M10 Fragile Microhabitats has no attachment and no mission page. It scores 20 points when the spider and snail habitats are still in their starting positions at the end of the match, so the robot only has to pass them without touching them. To see how close each route on the mission pages comes to them, run:

```
uv run python examples/fll/bioglow/handouts/check_routes.py --near m10-spider,m10-snail
```

## Checks

All 17 files validate with 0 errors and 0 warnings. Each attachment was also checked on the full robot with no overlaps. The motorized ones were checked with the red pins pushed in. For the arm-based files, `describe` on the combined model shows the front motor's 28-tooth gear driving the attachment's 36-tooth gear. The checks cover only the pose each file shows. They don't cover an arm's whole range of motion.

```
uv run robotbench validate examples/fll/bioglow/m07-humongous-fungus.tdl.yaml
uv run robotbench render examples/fll/bioglow/m07-humongous-fungus.tdl.yaml --view sheet -o m07.png
```

## Printable mission pages

`handouts/` has one page per mission (`m01.html` to `m15.html`) for printing on letter paper. Each page shows:

- the attachment on the robot
- its build steps
- the route on the BIOGLOW mat
- the start position
- a SPIKE App word-block program, drawn on the page and saved as an `.llsp3` file in `handouts/programs/` that opens in the SPIKE App
- what to calibrate and what to watch for

The routes, distances and turn angles are estimates read from the videos. Measure them on your own table before relying on them.

`handouts/missions.yaml` holds the route and text for each mission, and `make_handouts.py` builds the pages from it. The mat picture comes from FIRST's Field Set-Up Reference Guide, which has to be in `refs/fll-bioglow/`. Rebuild the pages, and run each block program on a virtual hub, with:

```
uv run --with pypdfium2 python examples/fll/bioglow/handouts/make_handouts.py --check
```

## Field

The BIOGLOW robot game field is `examples/environments/bioglow-2026/`: table and wall sizes, the mat, the launch and home areas, the 16 mission models placed on the mat from FIRST's wireframe sheet, the docks, the rules and the scoring. `field/` holds the scripts that fitted the model poses and draw the field, and `field/README.md` describes the coordinates and how the poses were found.
