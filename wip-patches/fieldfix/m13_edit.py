from pathlib import Path
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\models\m13.tdl.yaml")
t = F.read_text(encoding="utf-8")
parts = """  # The insert's thin liftarms slide up and down between pairs of 7L liftarms on the
  # rectangle (book 11, step 34), which TDL has no connector for. These hidden parts
  # stand in for the guide: an axle fixed to the front 9L liftarm slides in a hole of
  # the insert's frame, so the insert has one slide joint. They aren't drawn and don't
  # collide.
  slide_pin_a: {part: pin-3, color: white, hidden: true}
  slide_pin_b: {part: pin-3, color: white, hidden: true}
  slide_block: {part: cross-block-1x3-pins, color: white, hidden: true}
  slide_axle: {part: axle-6, color: white, hidden: true}
"""
t = t.replace("\nanchor: frame_7x11_1\n", "\n" + parts + "\nanchor: frame_7x11_1\n", 1)
conn = """  - {insert: slide_pin_a.a, into: beam_9_1.hole[3], at: 0.5}
  - {insert: slide_pin_b.a, into: beam_9_1.hole[4], at: 0.5}
  - {mount: slide_block.hole[2], on: slide_pin_a.c, at: 0.5}
  - {mount: slide_block.hole[3], on: slide_pin_b.c, at: 0.5}
  - {insert: slide_axle.axle, into: slide_block.hole[1], at: 1}
  - {insert: slide_axle.axle, into: frame_7x11_3.hole[11], at: 4, slide: true}
"""
t = t.replace("\nconnect:\n", "\nconnect:\n" + conn, 1)
F.write_text(t, encoding="utf-8")
