import sys

p = sys.argv[1]
s = open(p, encoding="utf-8").read()


def rep(old, new):
    global s
    assert old in s, old[:90]
    s = s.replace(old, new)


# M04: start facing north, east of the Mission 3 model
rep('''      start: {area: red, x: 300, y: 150, heading: 0}
      start_text:
        - "Red launch area. The robot faces east, along the south wall, with the arm pointing straight up."
        - "Put the right side of the robot 6 cm from the south wall. Put the point between the wheels 30 cm from the west edge line."''',
    '''      start: {area: red, x: 320, y: 110, heading: 90}
      start_text:
        - "Red launch area. The robot faces north, toward the nest, with the arm pointing straight up."
        - "Put the back of the robot 2 cm from the south wall. Put the point between the wheels 32 cm from the west edge line."''')
rep('''        - {turn: 92, note: "Face the nest, just west of north."}
''', '')
rep('''        - {drive: 50, speed: 250, note: "Slide the prongs through the two leaf loops."}
        - {arm: 30, speed: 150, note: "Lift the two leaves off the nest."}
        - {drive: -50, note: "Carry the leaves home."}''',
    '''        - {drive: 54, speed: 250, note: "Slide the prongs through the two leaf loops."}
        - {arm: 30, speed: 150, note: "Lift the two leaves off the nest."}
        - {drive: -54, note: "Carry the leaves home."}''')
rep('''    - "Arm lowering in move 2. The prong tips must enter''', '''    - "Arm lowering in move 1. The prong tips must enter''')
rep('''    - "Drive in move 3. Change 50 in steps of 1 cm until the prongs go fully through the loops."
    - "Lift speed in move 4.''', '''    - "Drive in move 2. Change 54 in steps of 1 cm until the prongs go fully through the loops."
    - "Lift speed in move 3.''')

# M05: start 4 cm off the west edge so the turn clears the wall
rep('''      start: {area: red, x: 100, y: 100, heading: 90}
      start_text:
        - "Red launch area, in the corner. The robot faces north with the arm pointing straight up."
        - "Put the back of the robot against the south wall and its left side along the red west edge line."
      targets: [{x: 480, y: 1035, r: 55}]''',
    '''      start: {area: red, x: 130, y: 100, heading: 90}
      start_text:
        - "Red launch area, near the corner. The robot faces north with the arm pointing straight up."
        - "Put the back of the robot against the south wall. Put its left side 4 cm from the red west edge line, so it has room to turn."
      targets: [{x: 480, y: 1035, r: 55}]''')

# M06: steeper diagonal, through the gap west of the Mission 11 model
rep('''      start: {area: blue, x: 1650, y: 110, heading: 90}
      start_text:
        - "Blue launch area. The robot faces north with the bumper at the back."
        - "Put the bumper against the south wall. Put the point between the wheels 37 cm from the blue east edge line."''',
    '''      start: {area: blue, x: 1690, y: 110, heading: 90}
      start_text:
        - "Blue launch area. The robot faces north with the bumper at the back."
        - "Put the bumper against the south wall. Put the point between the wheels 33 cm from the blue east edge line."''')
rep('''        - {turn: 45, note: "Face north-west."}
        - {drive: 55, note: "Drive past the west side of the Mission 11 model."}
        - {turn: -45, note: "Face north."}
        - {drive: 39, note: "Stop west of the ant, level with it."}''',
    '''        - {turn: 55, note: "Face north-west."}
        - {drive: 54, note: "Drive to the gap west of the Mission 11 model."}
        - {turn: -55, note: "Face north."}
        - {drive: 47, note: "Drive through the gap and stop west of the ant, level with it."}''')
rep('''        - {turn: 90, note: "Face south."}
        - {drive: 39, note: "Drive back down past the Mission 11 model."}
        - {turn: 45, note: "Face south-east."}
        - {drive: 55, note: "Return to the blue launch area."}''',
    '''        - {turn: 90, note: "Face south."}
        - {drive: 47, note: "Drive back down through the gap."}
        - {turn: 55, note: "Face south-east."}
        - {drive: 54, note: "Return to the blue launch area."}''')

# M12 run 2: post next to the tree
rep('''      targets: [{x: 1860, y: 640, r: 45}, {x: 1760, y: 600, r: 35}]''', '''      targets: [{x: 1900, y: 790, r: 90}]''')

# M13: stop short of the Mission 7 model
rep('''        - {drive: 70, note: "Drive north, west of the Mission 12 tree."}''', '''        - {drive: 66, note: "Drive north, west of the Mission 12 tree."}''')
rep('''        - {drive: -70, note: "Return to the blue launch area."}''', '''        - {drive: -66, note: "Return to the blue launch area."}''')

# M14 run 2: steeper approach south of the Mission 11 model
rep('''        - {turn: 60, note: "Face west-north-west."}
        - {drive: 72, note: "Drive toward the gap between the station and the Mission 11 model."}
        - {turn: -60, note: "Face north."}''',
    '''        - {drive: 5, note: "Move off the wall so the robot can turn."}
        - {turn: 60, note: "Face west-north-west."}
        - {drive: 72, note: "Drive toward the gap between the station and the Mission 11 model."}
        - {turn: -60, note: "Face north."}''')
rep('''        - {turn: 60, note: "Face west-north-west."}
        - {drive: -72, note: "Return to the blue launch area."}''',
    '''        - {turn: 60, note: "Face west-north-west."}
        - {drive: -72, note: "Back away toward the blue launch area."}
        - {turn: -60, note: "Face north again."}
        - {drive: -5, note: "Return to the start position."}''')
rep('''    - "Run 2: the stop point in move 4 must leave room''', '''    - "Run 2: the stop point in move 5 must leave room''')
rep('''    - "Run 2: back up slowly in move 7''', '''    - "Run 2: back up slowly in move 8''')
rep('''    - "Run 2's turn in move 5 happens''', '''    - "Run 2's turn in move 6 happens''')
open(p, "w", encoding="utf-8").write(s)
print("ok")
