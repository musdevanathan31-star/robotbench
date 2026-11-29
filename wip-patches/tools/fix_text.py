import sys

p = sys.argv[1]
s = open(p, encoding="utf-8").read()
R = [
    ("# explains the move and becomes the program comment.",
     "# explains the move and goes in the route table."),
    ('Too large pushes the marker past the survey area. Try 80 to 100 degrees."',
     'Too large pushes the marker past the survey area. The turn block uses 147 wheel degrees for 90 degrees; try 130 to 165."'),
    ('    - "Arm lowering in move 2. The basket must sit just below the seed. Change -65 in steps of 5."',
     '    - "Arm lowering in move 2. The basket must sit just below the seed. Change the motor D degrees in steps of 10."'),
    ('check that both wheels turn the same number of degrees, and adjust TRACK_CM and the start position."',
     'check that both wheels have the same tires and that the robot starts square to the wall."'),
    ('    - "Arm lowering in move 1. The prong tips must enter the loops, not hit the leaves. Change -70 in steps of 5."',
     '    - "Arm lowering in move 1. The prong tips must enter the loops, not hit the leaves. Change the motor D degrees in steps of 10."'),
    ('    - "Lift speed in move 6. The narration says the speed of the lift is what extends the root. Try 800 to 1000."',
     '    - "Lift speed in move 6. The narration says the speed of the lift is what extends the root. Try motor D speed 70 to 100 %."'),
    ('    - "Reverse speed in move 7. Start at 120 and go slower if leaf fragments fall out."',
     '    - "Reverse speed in move 7. Start at 11 % and go slower if leaf fragments fall out."'),
    ("    - \"Pull speed in move 6. The narration says this speed needs testing on your own robot. Too fast jerks the model; too slow may stop halfway. Try 150 to 350.\"",
     "    - \"Pull speed in move 6. The narration says this speed needs testing on your own robot. Too fast jerks the model, and too slow may stop halfway. Try movement speed 15 to 35 %.\""),
    ('        - {arm: -25, speed: 150, note: "Drop the hook behind the pull bar. The motor holds it there."}',
     '        - {arm: -25, speed: 150, note: "Drop the hook behind the pull bar."}'),
    ('    - "The arm holds its angle only because the program ends each arm move with HOLD. If you change the program, keep stop=motor.HOLD in arm()."',
     '    - "The video holds the arm motor in place during the pull. If the hook rides up over the bar during the pull, lower the arm 10 motor degrees more in move 5."'),
    ('The motor holds the arm still while the robot pulls the lever, and the mycelium flips out."',
     'The arm stays down while the robot pulls the lever, and the mycelium flips out."'),
    ('    - "Run 2: the turn in move 6 decides whether the side axle catches the cover. Try 15 to 25 degrees."',
     '    - "Run 2: the turn in move 6 decides whether the side axle catches the cover. Try 25 to 40 wheel degrees in the turn block."'),
    ('    - "Run 1: the turn in move 3 decides whether the side axle reaches under the cane. Try 10 to 20 degrees."',
     '    - "Run 1: the turn in move 3 decides whether the side axle reaches under the cane. Try 16 to 33 wheel degrees in the turn block."'),
    ("    - \"If the hook rides up over the bar, lower the arm 5 degrees more in move 5.\"\n", ""),
    ('If it lands on top of the post, turn 2 degrees more in run 2, move 5."',
     'If it lands on top of the post, add 3 wheel degrees to the turn block in run 2, move 5."'),
]
for old, new in R:
    if old not in s:
        print("MISSING:", old[:80])
        continue
    s = s.replace(old, new)
open(p, "w", encoding="utf-8").write(s)
print("done")
