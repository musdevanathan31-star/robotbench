# FLL 2026-27 BIOGLOW robot parts

This folder holds the lift arm that goes on the SPIKE Prime Advanced Driving Base, which is the robot in `examples/spike/advanced-driving-base/`. It also holds the scripts that draw the BIOGLOW field, the robot game table for the 2026-27 FIRST LEGO League season.

Every file here uses the same directions as `robot.tdl.yaml`, where +X points to the robot's front, -Y points up and +Z points to the robot's left. Because of that, each file shows its part in the spot where it sits on the robot.

## Lift arm

`lift-arm.tdl.yaml` is the Lift Arm from LEGO's Competition Ready building instructions, built from steps 1 to 21 of `lift-arm-bi-pdf-book1of1.pdf`. Most of the attachments that use a motor are built on top of it.

The arm's 5x7 frame drops into the open middle of the magenta frame on the front of the robot. In step 22 you push the front frame's two red pins in through the magenta frame and into the arm frame. `robot.tdl.yaml` shows the robot before that step, with the pins sticking out of the front.

An attachment that goes on the arm connects to the back ends of those two pins, which the files call `front_frame_pin_1.b` and `front_frame_pin_2.b`. When the app puts that kind of attachment on the robot, it pushes the pins in first, so the arm loads with 0 errors. The app does this in Program tab runs, in the mission runner, in matches, in tests and for the robot it draws behind the attachment in the Build tab. The M09 ramps hang on the front ends of the pins (`.a`), so the pins stay out for them.

The 36-tooth gear under the arm meshes with the 28-tooth gear on the front motor, which plugs into port D. A bevel gear has slanted teeth so it can turn a shaft that sits at an angle to it, and a 12-tooth and a 20-tooth bevel gear come next. They turn the arm's pivot at 0.47 times the motor's speed.

The file shows the arm lowered, with its rack (the straight bar with gear teeth) pointing forward about 2 to 4 studs above the mat.

`lift-arm-short.tdl.yaml` is a shorter version that stops after step 17. It ends in a 7-beam that sits 8.8 studs in front of the pivot.

When you run `describe` on the arm, it reports 3 degrees of freedom, which means three separate ways its parts can move. Two of those are the yellow joiners turning on their own pins.

## Mission attachments

The mission attachments (`m01-*.tdl.yaml` to `m15-*.tdl.yaml`), the printable mission pages in `handouts/` and the mat picture aren't in the repository. Git is set to ignore those paths, so you can keep your own files there without adding them to the repository. When those files are there, the app uses them for its mission runs and for the "Add from library" list.

## Field

The BIOGLOW robot game field is in `examples/environments/bioglow-2026/`. It has the table and wall sizes, the mat, the launch and home areas, the 16 mission models, the docks, the rules and the scoring. The mission models were placed on the mat using FIRST's wireframe sheet, which is a printed page that shows the outline of each model's base.

The `field/` folder holds the scripts that worked out where each model goes and the scripts that draw the field. `field/README.md` explains the directions used for positions and how each model's position was found.
