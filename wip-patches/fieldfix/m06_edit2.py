from pathlib import Path
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m06-07.tdl.yaml")
t = F.read_text(encoding="utf-8")
parts = """  # The sled's rails slide in the grooved bricks on the front of the base, which TDL has
  # no connector for. These hidden parts stand in for the rail and the groove: an axle
  # fixed under the sled slides in a hole fixed under the base, so the sled has one slide
  # joint along the rails. They aren't drawn and don't collide.
  slide_plate: {part: ldraw:3623, color: white, hidden: true}
  slide_brick: {part: ldraw:32064, color: white, hidden: true}
  slide_axle: {part: axle-8, color: white, hidden: true}
  slide_bearing: {part: ldraw:3700, color: white, hidden: true}
"""
t = t.replace("\nanchor: p3028_1\n", "\n" + parts + "\nanchor: p3028_1\n", 1)
key = "  # The sled is one rigid piece: every plate sits on two or more studs.\n"
conn = """  - {insert: slide_plate.stud[4], into: p91988_1.antistud[16], at: 0.1}
  - {insert: slide_plate.stud[5], into: p91988_1.antistud[23], at: 0.1}
  - {insert: slide_brick.stud[1], into: slide_plate.antistud[3], at: 0.1}
  - {insert: slide_brick.stud[2], into: slide_plate.antistud[4], at: 0.1}
  - {insert: slide_axle.axle, into: slide_brick.hole[1], at: 4}
  - {insert: slide_bearing.stud[1], into: p33909_3.antistud[1], at: 0.1}
  - {insert: slide_bearing.stud[2], into: p33909_3.antistud[3], at: 0.1}
  - {insert: slide_axle.axle, into: slide_bearing.hole[1], at: 7, slide: true}
"""
assert key in t
t = t.replace(key, conn + key, 1)
F.write_text(t, encoding="utf-8")
