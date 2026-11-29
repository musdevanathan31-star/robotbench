# FLL 2026-27 BIOGLOW robot parts

This folder has the lift arm for the SPIKE Prime Advanced Driving Base in `examples/spike/advanced-driving-base/`, and the scripts that draw the BIOGLOW field.

Each file uses the coordinates of `robot.tdl.yaml`: +X is the robot's front, -Y is up and +Z is the robot's left. A file shows its part where it sits on the robot.

## Lift arm

`lift-arm.tdl.yaml` is the Lift Arm from LEGO's Competition Ready building instructions (`lift-arm-bi-pdf-book1of1.pdf`, steps 1 to 21). Most motorized attachments start from it.

- Its 5x7 frame drops into the open center of the magenta front frame.
- The two red pins of the front frame are then pushed in through the magenta frame into the arm frame, as in step 22. `robot.tdl.yaml` shows the pins before that step, sticking out of the front. An arm attachment mounts on the pins' back ends (`front_frame_pin_1.b` and `front_frame_pin_2.b`), and when the app puts it on the robot it pushes the pins in first. That happens in Program tab runs, the mission runner, matches, tests and the robot drawn behind the attachment in Build, so the arm loads with 0 errors. The M09 ramps hang on the front ends (`.a`), so the pins stay out for them.
- The 36-tooth gear under the arm meshes with the 28-tooth gear on the front motor (port D). The 12-tooth and 20-tooth bevels then turn the pivot at 0.47 of the motor's speed.
- The file shows the arm lowered, with the rack pointing forward about 2 to 4 studs above the mat.
- `lift-arm-short.tdl.yaml` keeps steps 1 to 17 and ends in a 7-beam 8.8 studs ahead of the pivot.
- `describe` reports 3 degrees of freedom for the arm. Two of them are the yellow joiners turning on their own pins.

## Mission attachments

The mission attachments (`m01-*.tdl.yaml` to `m15-*.tdl.yaml`), the printable mission pages in `handouts/` and the mat picture aren't in the repository. Git ignores those paths, so you can keep your own files there. The app's mission runs and the "Add from library" list use them when they're present.

## Field

The BIOGLOW robot game field is `examples/environments/bioglow-2026/`: table and wall sizes, the mat, the launch and home areas, the 16 mission models placed on the mat from FIRST's wireframe sheet, the docks, the rules and the scoring. `field/` holds the scripts that fitted the model poses and draw the field, and `field/README.md` describes the coordinates and how the poses were found.
