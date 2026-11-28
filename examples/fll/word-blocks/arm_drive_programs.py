"""Build arm_drive_programs.pdf: arm and drive at the same time, gyro straight, gyro turn.

Run: python arm_drive_programs.py [output folder, default ./out]
Ports follow the Advanced Driving Base: A left wheel, E right wheel, D arm, 8.8 cm wheels.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from draw_blocks import CORR, REL, YAW, esc, program  # noqa: E402

DOWN, CW = "↓", "↻"

SETUP = [
    ("events", ["when program starts"]),
    ("movement", ["set movement motors to", ("drop", "A+E")]),
    ("movement", ["set movement acceleration to", ("drop", "medium")], "ramps speed up and down, less tire slip"),
    ("movement", ["set movement stop to", ("drop", "brake")], "drive stops without rolling on"),
    ("motors", [("port", "D"), "set stop to", ("drop", "hold")], "arm stays at its angle after it stops"),
    ("motors", [("port", "D"), "set relative position to", ("num", "0")]),
]

DRIVE_LONGER = SETUP + [
    ("motors", [("port", "D"), "start motor", ("drop", CW)], "arm starts lifting"),
    ("sensors", ["set yaw angle to", ("num", "0")]),
    ("motors", [("port", "A"), "set relative position to", ("num", "0")]),
    ("C", "control", ["repeat until", ("cmp", ("fn", "abs", REL("A")), ">", ("num", "360"))], [
        ("movement", ["start moving at", ("op", ("num", "-30"), "-", CORR), "%",
                      ("op", ("num", "-30"), "+", CORR), "% speed"]),
        ("C", "control", ["if", ("cmp", REL("D"), ">", ("num", "90")), "then"], [
            ("motors", [("port", "D"), "stop motor"], "arm stops at 90° while the robot keeps going"),
        ]),
    ], "360° on wheel A is 27.6 cm"),
    ("movement", ["stop moving"]),
]

ARM_LONGER = SETUP + [
    ("motors", [("port", "D"), "start motor", ("drop", CW)], "arm starts lifting and keeps going"),
    ("myblocks", ["gyro straight", ("num", "20"), "cm at", ("num", "-30"), "%"], "robot backs up 20 cm while the arm lifts"),
    ("control", ["wait until", ("cmp", REL("D"), ">", ("num", "90"))], "arm has turned 90°"),
    ("motors", [("port", "D"), "stop motor"]),
    ("myblocks", ["gyro turn", ("num", "90")], "then turns 90° to the right"),
]

GYRO_STRAIGHT = [
    ("define", ["define gyro straight", ("param", "distance"), "cm at", ("param", "speed"), "%"]),
    ("sensors", ["set yaw angle to", ("num", "0")]),
    ("motors", [("port", "A"), "set relative position to", ("num", "0")]),
    ("C", "control", ["repeat until", ("cmp", ("fn", "abs", REL("A")), ">", ("op", ("param", "distance"), "*", ("num", "13")))], [
        ("movement", ["start moving at", ("op", ("param", "speed"), "-", CORR), "%",
                      ("op", ("param", "speed"), "+", CORR), "% speed"]),
    ], "13° of wheel turn per cm"),
    ("movement", ["stop moving"]),
]

GYRO_TURN = [
    ("define", ["define gyro turn", ("param", "degrees")]),
    ("sensors", ["set yaw angle to", ("num", "0")]),
    ("CE", "control", ["if", ("cmp", ("param", "degrees"), ">", ("num", "0")), "then"], [
        ("movement", ["start moving at", ("num", "20"), "%", ("num", "-20"), "% speed"], "spin right"),
    ], [
        ("movement", ["start moving at", ("num", "-20"), "%", ("num", "20"), "% speed"], "spin left"),
    ], None),
    ("control", ["wait until", ("cmp", ("fn", "abs", YAW), ">", ("fn", "abs", ("param", "degrees")))]),
    ("movement", ["stop moving"]),
]

PAGES = [
    ("Back up and lift the arm, drive takes longer", DRIVE_LONGER, [
        "The arm motor starts first and keeps running. The loop then backs the robot up and "
        "corrects its heading with the gyro on every pass. Inside the loop, the if block stops "
        "the arm once motor D reaches 90 degrees, and the robot keeps backing up until wheel A "
        "has turned 360 degrees, which is 27.6 cm.",
        "The loop does its own gyro correction because a gyro straight My Block would hold the "
        "program until the drive ends, and the arm has to stop partway through the drive.",
    ]),
    ("Back up and lift the arm, arm takes longer", ARM_LONGER, [
        "The arm motor starts and keeps running while gyro straight backs the robot up 20 cm. "
        "After the drive ends, the program waits for the arm to reach 90 degrees and stops it. "
        "Gyro turn then turns the robot 90 degrees to the right.",
        "This program uses the two My Blocks on the next pages, so they have to be in the same project.",
    ]),
    ("My Block: gyro straight", GYRO_STRAIGHT, [
        "Gyro straight drives a set distance and keeps the robot pointed the same way. It resets "
        "the yaw angle to 0, then sets the two wheel speeds on every pass of the loop. When the "
        "robot turns off line, the yaw angle moves away from 0 and the loop slows one wheel and "
        "speeds up the other by twice the yaw angle, which turns the robot back.",
        "Use a positive speed to drive forward and a negative speed to back up. The distance is "
        "always positive. The 13 comes from the 8.8 cm wheels: one wheel turn is 360 degrees "
        "and moves the robot 27.6 cm, so 1 cm is about 13 degrees.",
        "Test it once on the mat. If the robot swings off line harder instead of straightening, "
        "the yaw angle counts the other way on your hub, so swap the minus and the plus in the "
        "start moving block. If it wobbles from side to side, lower the 2 to 1. If it drifts "
        "slowly off line, raise it to 3.",
    ]),
    ("My Block: gyro turn", GYRO_TURN, [
        "Gyro turn spins the robot in place until the yaw angle reaches the number you give it. "
        "A positive number turns right and a negative number turns left. The turn uses abs of "
        "the yaw angle, so it works whichever way your hub counts.",
        "The robot keeps moving for a moment after stop moving, even with brake on. If a 90 "
        "degree turn ends at 92 or 93 degrees, call gyro turn with 88 instead. A slower spin "
        "speed than 20 % overshoots less but takes longer.",
    ]),
]

LOW_BATTERY = ("Low battery and the pull to the right", [
    "The speed blocks in these programs ask each motor for a speed, and the hub raises the power "
    "to the motor until it turns at that speed. A low battery has less power to give. A motor "
    "asked for 80 or 90 % can't reach that speed on a low battery, and the motor with more "
    "friction falls behind first, which makes the robot curve toward that side.",
    "A robot that pulls to the right has a right wheel, motor E, that turns slower than the left "
    "one. Check that side for an axle rubbing on a beam, a bushing pushed tight against the motor, "
    "or a tire sitting off its rim. Spin each wheel by hand with the hub off. Both should turn "
    "with the same effort and coast about the same amount.",
    "Keep drive speeds at 50 % or less. At that speed both motors have spare power even on a low "
    "battery, and the hub can keep them at the same speed. The programs here use 30 % for driving "
    "and 20 % for turns.",
    "Use gyro straight for every straight move longer than about 10 cm. When motor E runs slow, "
    "the robot turns right by a degree or less, the yaw angle changes, and the loop speeds up "
    "motor E and slows motor A until the wheels match again. A 1 degree error over 30 cm moves "
    "the robot about half a centimeter sideways.",
    "Don't use the blocks that set motor power instead of speed, such as start motor at power. "
    "Power blocks give less speed as the battery drops, and every distance and turn changes with it.",
    "The stop checks in these programs count wheel degrees and gyro degrees, so a low battery "
    "makes a move slower without changing where it ends. Practice each mission once on a full "
    "battery and once with the battery at about half, as shown in the SPIKE app. A mission that "
    "only works on a full battery needs lower speeds.",
])

NOTE = ("Block names for the expansion blocks (acceleration, stop mode, start moving at two speeds) are "
        "written from memory and can read a little differently in the SPIKE app. They are in More "
        "Movement and More Motors. Ports: A left wheel, E right wheel, D arm.")

CSS = """
@page { size: letter; margin: 0.5in; }
body { font-family: Arial, Helvetica, sans-serif; color: #111; background: #fff; margin: 0; font-size: 11pt; line-height: 1.4; }
section { break-after: page; }
section:last-child { break-after: auto; }
h1 { font-size: 17pt; margin: 0 0 10px; }
.prog svg { max-width: 100%; height: auto; display: block; margin: 0 0 12px; }
p { margin: 0 0 8px; }
.small { font-size: 9pt; color: #555; margin-top: 14px; }
"""


def main() -> None:
    outdir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "out"
    outdir.mkdir(parents=True, exist_ok=True)
    parts = [f"<!doctype html><html><head><meta charset='utf-8'><title>Arm and drive programs</title><style>{CSS}</style></head><body>"]
    for title, blocks, paras in PAGES:
        parts.append(f"<section><h1>{esc(title)}</h1><div class='prog'>{program(blocks)}</div>")
        parts += [f"<p>{esc(t)}</p>" for t in paras]
        parts.append(f"<p class='small'>{esc(NOTE)}</p></section>")
    parts.append(f"<section><h1>{esc(LOW_BATTERY[0])}</h1>" + "".join(f"<p>{esc(t)}</p>" for t in LOW_BATTERY[1]) + "</section>")
    parts.append("</body></html>")
    page = outdir / "arm_drive_programs.html"
    page.write_text("".join(parts), encoding="utf-8")
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        b = p.chromium.launch()
        pg = b.new_page()
        pg.goto(page.resolve().as_uri())
        pg.pdf(path=str(outdir / "arm_drive_programs.pdf"), format="Letter",
               margin={"top": "0.5in", "bottom": "0.5in", "left": "0.5in", "right": "0.5in"},
               print_background=True)
        b.close()
    print(outdir / "arm_drive_programs.pdf")


if __name__ == "__main__":
    main()
