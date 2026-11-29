import sys

p = sys.argv[1]
s = open(p, encoding="utf-8").read()


def rep(old, new):
    global s
    assert old in s, old[:90]
    s = s.replace(old, new)


# M01: start facing east, off the wall far enough to turn
rep('''      start: {area: red, x: 220, y: 120, heading: 90}
      start_text:
        - "Red launch area. The robot faces north, toward the far wall, with the push bar on its right."
        - "Put the back of the robot 2 cm from the south wall. Put the left side of the robot 13 cm from the west edge line, which is the red line at the left end of the mat."
        - "The push bar must stay inside the launch area arc. If it pokes past the arc, slide the robot toward the corner."
      targets: [{x: 600, y: 60, r: 50}, {x: 1065, y: 215, r: 70}]
      route:
        - {turn: -90, note: "Face east. The bar is now on the wall side, at mat height."}
        - {drive: 68, speed: 300, note: "Push the scan marker east. The axles fold up and the drone lifts."}''',
    '''      start: {area: red, x: 190, y: 140, heading: 0}
      start_text:
        - "Red launch area. The robot faces east, along the south wall, with the push bar on its right, on the wall side."
        - "Put the right side of the robot 5 cm from the south wall. Put the back of the robot 10 cm from the west edge line, which is the red line at the left end of the mat."
        - "The push bar must stay inside the launch area arc. If it pokes past the arc, slide the robot back toward the corner."
      targets: [{x: 600, y: 60, r: 50}, {x: 1065, y: 215, r: 70}]
      route:
        - {drive: 68, speed: 300, note: "Push the scan marker east. The axles fold up and the drone lifts."}''')
rep('''    - "Drive length in move 2. Stop when the marker sits just south of the LiDAR map box. Change 68 in steps of 2 cm."
    - "Turn in move 3.''', '''    - "Drive length in move 1. Stop when the marker sits just south of the LiDAR map box. Change 68 in steps of 2 cm."
    - "Turn in move 2.''')
rep('''Drive more slowly in move 2."''', '''Drive more slowly in move 1."''')

# M04: inside the arc, slight west heading
rep('''      start: {area: red, x: 310, y: 140, heading: 0}
      start_text:
        - "Red launch area. The robot faces east, along the south wall, with the arm pointing straight up."
        - "Put the back of the robot 5 cm from the south wall. Put the point between the wheels 31 cm from the west edge line."''',
    '''      start: {area: red, x: 300, y: 150, heading: 0}
      start_text:
        - "Red launch area. The robot faces east, along the south wall, with the arm pointing straight up."
        - "Put the right side of the robot 6 cm from the south wall. Put the point between the wheels 30 cm from the west edge line."''')
rep('''        - {turn: 90, note: "Face north, toward the nest."}''', '''        - {turn: 92, note: "Face the nest, just west of north."}''')

# M05
rep('''        - {turn: -20, note: "Face the root on the tree's east side."}
        - {arm: -60, note: "Lower the arm so the axle clears the mat."}
        - {drive: 73, note: "Drive to the tree, passing east of the Mission 3 model."}''',
    '''        - {drive: 6, note: "Move off the wall so the robot can turn."}
        - {turn: -24, note: "Face the root on the tree's east side."}
        - {arm: -60, note: "Lower the arm so the axle clears the mat."}
        - {drive: 70, note: "Drive to the tree, passing east of the Mission 3 model."}''')
rep('''        - {arm: 60, speed: 1000, note: "Lift fast. The root flips and extends."}
        - {drive: -73, note: "Return to the red launch area."}''',
    '''        - {arm: 60, speed: 1000, note: "Lift fast. The root flips and extends."}
        - {drive: -70, note: "Back away from the tree."}
        - {turn: 24, note: "Face north again."}
        - {drive: -6, note: "Return to the corner."}''')
rep('''    - "Turn in move 1 and drive in move 3 together''', '''    - "Turn in move 2 and drive in move 4 together''')
rep('''    - "Arm lowering in move 4. The axle must go''', '''    - "Arm lowering in move 5. The axle must go''')
rep('''    - "Lift speed in move 5. The narration''', '''    - "Lift speed in move 6. The narration''')

# M07
rep('''        - {arm: -55, note: "Lower the arm so the hook is above the pull bar."}
        - {turn: 23, note: "Face the pull bar."}
        - {drive: 62, note: "Drive until the hook is just past the pull bar."}''',
    '''        - {arm: -55, note: "Lower the arm so the hook is above the pull bar."}
        - {drive: 6, note: "Move off the wall so the robot can turn."}
        - {turn: 23, note: "Face the pull bar."}
        - {drive: 56, note: "Drive until the hook is just past the pull bar."}''')
rep('''        - {arm: 40, note: "Lift the hook off the bar."}
        - {drive: -37, note: "Return to the blue launch area."}''',
    '''        - {arm: 40, note: "Lift the hook off the bar."}
        - {drive: -31, note: "Back away from the model."}
        - {turn: -23, note: "Face north again."}
        - {drive: -6, note: "Return to the blue launch area."}''')
rep('''    - "Pull speed in move 5.''', '''    - "Pull speed in move 6.''')
rep('''    - "Drive in move 3. The hook has to land behind the bar, not on top of it. Change 62''', '''    - "Drive in move 4. The hook has to land behind the bar, not on top of it. Change 56''')
rep('''    - "Arm lowering in move 4. The hook must reach''', '''    - "Arm lowering in move 5. The hook must reach''')
rep('''lower the arm 5 degrees more in move 4."''', '''lower the arm 5 degrees more in move 5."''')

# M08
rep('''      start: {area: red, x: 380, y: 140, heading: 60}
      start_text:
        - "Red launch area. The robot faces north-east, toward the farm, with the arm pointing straight up."
        - "Put the point between the wheels 14 cm from the south wall and 38 cm from the west edge line. Turn the robot so it points at the farm's west corner."''',
    '''      start: {area: red, x: 270, y: 170, heading: 60}
      start_text:
        - "Red launch area. The robot faces north-east, toward the farm, with the arm pointing straight up."
        - "Put the point between the wheels 17 cm from the south wall and 27 cm from the west edge line. Turn the robot 60 degrees from the south wall, so it points at the farm's west corner."''')
rep('''        - {drive: 32, note: "Drive north-east, west of the Mission 2 stalk."}
        - {turn: 30, note: "Face north."}
        - {drive: 25, speed: 250, note: "Put the arm tip under the vine's lowest section."}''',
    '''        - {drive: 30, note: "Drive north-east, west of the Mission 2 stalk."}
        - {turn: 30, note: "Face north."}
        - {drive: 22, speed: 250, note: "Put the arm tip under the vine's lowest section."}''')
rep('''        - {drive: -25, note: "Back away. The vine falls to the mat."}
        - {turn: -30, note: "Face south-west."}
        - {drive: -32, note: "Return to the red launch area."}''',
    '''        - {drive: -22, note: "Back away. The vine falls to the mat."}
        - {turn: -30, note: "Turn back to the start heading."}
        - {drive: -30, note: "Return to the red launch area."}''')
rep('''lowest horizontal part of the vine. Change 25''', '''lowest horizontal part of the vine. Change 22''')

# M11 run 1
rep('''        - {turn: 22, note: "Face north-west, along the model's east side."}
        - {drive: 66, note: "Drive past the model. The hanging axle drags over the red activator."}
        - {drive: -15, speed: 200, note: "Back up. The axle catches the activator and knocks the cover down."}
        - {drive: -51, note: "Return to the blue launch area."}''',
    '''        - {drive: 6, note: "Move off the wall so the robot can turn."}
        - {turn: 22, note: "Face north-west, along the model's east side."}
        - {drive: 60, note: "Drive past the model. The hanging axle drags over the red activator."}
        - {drive: -15, speed: 200, note: "Back up. The axle catches the activator and knocks the cover down."}
        - {drive: -45, note: "Back away from the model."}
        - {turn: -22, note: "Face north again."}
        - {drive: -6, note: "Return to the blue launch area."}''')
rep('''must take the hanging axle just past the activator. Change 66''', '''must take the hanging axle just past the activator. Change 60''')
rep('''    - "Run 1: the drive in move 2 must''', '''    - "Run 1: the drive in move 3 must''')

# M11 run 2
rep('''      targets: [{x: 1470, y: 560, r: 60}]
      route:
        - {turn: 60, note: "Face west-north-west, toward the model's east side."}
        - {arm: -70, note: "Lower the basket to seed height."}
        - {drive: 30, speed: 250, note: "Stop with the basket under the hanging seed."}
        - {arm: 20, speed: 150, note: "Lift the seed off its branch."}
        - {turn: -20, note: "Turn right so the side axle touches the root cover."}
        - {drive: -12, speed: 200, note: "Back up. The side axle pulls the cover down."}
        - {arm: 40, note: "Raise the arm for the trip home."}
        - {drive: -20, note: "Return to the blue launch area."}''',
    '''      targets: [{x: 1440, y: 560, r: 60}]
      route:
        - {drive: 44, note: "Drive north, level with the model's south side."}
        - {turn: 90, note: "Face west, toward the model."}
        - {arm: -70, note: "Lower the basket to seed height."}
        - {drive: 10, speed: 250, note: "Stop with the basket under the hanging seed."}
        - {arm: 20, speed: 150, note: "Lift the seed off its branch."}
        - {turn: -20, note: "Turn right so the side axle touches the root cover."}
        - {drive: -12, speed: 200, note: "Back up. The side axle pulls the cover down."}
        - {arm: 40, note: "Raise the arm for the trip home."}
        - {turn: 110, note: "Face south."}
        - {drive: 38, note: "Return to the blue launch area."}''')
rep('''        - "Put the back of the robot 3 cm from the south wall. Put the point between the wheels 17 cm from the blue east edge line."''',
    '''        - "Put the back of the robot 2 cm from the south wall. Put the point between the wheels 17 cm from the blue east edge line."''')
rep('''      start: {area: blue, x: 1850, y: 120, heading: 90}''', '''      start: {area: blue, x: 1850, y: 110, heading: 90}''')
rep('''    - "Run 2: the turn in move 5 decides''', '''    - "Run 2: the turn in move 6 decides''')

# M13
rep('''      start: {area: blue, x: 1780, y: 110, heading: 90}''', '''      start: {area: blue, x: 1700, y: 110, heading: 90}''')
rep('''Put the point between the wheels 24 cm from the blue east edge line."
      targets: [{x: 1914, y: 1027, r: 80}]''', '''Put the point between the wheels 32 cm from the blue east edge line."
      targets: [{x: 1900, y: 1030, r: 80}]''')
rep('''        - {drive: 10, speed: 200, note: "Stop with the arm tip over the platform."}''', '''        - {drive: 12, speed: 200, note: "Stop with the arm tip over the platform."}''')
rep('''        - {drive: -10, note: "Back away from the platform."}''', '''        - {drive: -12, note: "Back away from the platform."}''')
rep('''not past it. Change 10 in steps''', '''not past it. Change 12 in steps''')

# M14 run 1
rep('''        - {turn: 57, note: "Face the replantation station."}
        - {drive: 72, note: "Drive to the station, south of the Mission 11 model."}
        - {arm: -45, speed: 150, note: "Lower the arm. The axle and seeds drop into the station."}
        - {arm: 45, note: "Raise the arm."}
        - {drive: -72, note: "Return to the blue launch area."}''',
    '''        - {drive: 6, note: "Move off the wall so the robot can turn."}
        - {turn: 57, note: "Face the replantation station."}
        - {drive: 70, note: "Drive to the station, south of the Mission 11 model."}
        - {arm: -45, speed: 150, note: "Lower the arm. The axle and seeds drop into the station."}
        - {arm: 45, note: "Raise the arm."}
        - {drive: -70, note: "Back away from the station."}
        - {turn: -57, note: "Face north again."}
        - {drive: -6, note: "Return to the blue launch area."}''')
rep('''Change the drive in move 2 by 1 cm''', '''Change the drive in move 3 by 1 cm''')
open(p, "w", encoding="utf-8").write(s)
print("ok")
