from pathlib import Path
F = Path(r"D:\noscm\claude\lego-technik-render\examples\environments\bioglow-2026\environment.yaml")
t = F.read_text(encoding="utf-8")
old = """               ant: [p91988_1, p32028_1, p4510_1, p32028_2, p3039_1, p3623_1, p14719_1,
                     p3039_2, p3023b_6, p3743_1, p3743_2, p3743_3,
                     p35480_1, p2654a_1, p2654a_2, p2540_1, p88072_1,
                     p2540_2, p32828_1, p32828_2, plate_2x2_round_axle_1,
                     p85861_1, p15395_1, plate_2x2_round_axle_2, p3262_1,
                     p85861_2, p85861_3, p3484_1, p3484_2, p3484_3,
                     p3484_4, p3484_5, p3484_6, p3565_1],
               fragment-1: [beam_7_1, p65826_1, p65826_2, p3565_2],
               fragment-2: [beam_7_2, p65826_3, p65826_4, p3565_3],
               fragment-3: [beam_7_3, p65826_5, p65826_6, p3565_4],
               fragment-4: [beam_7_4, p65826_7, p65826_8, p3565_5]},
     notes: The number of leaf fragments is to be checked against bags 8 to 10.}"""
new = """               ant: [p91988_1, p32028_1, p4510_1, p32028_2, p3039_1, p3623_1, p14719_1,
                     p3039_2, p3023b_6, p3743_1, p3743_2, p3743_3,
                     p35480_1, p2654a_1, p2654a_2, p2540_1, p88072_1,
                     p2540_2, plate_2x2_round_axle_1],
               ant-figure: [p32828_1, p32828_2, p85861_1, p15395_1, plate_2x2_round_axle_2,
                            p3262_1, p85861_2, p85861_3, p3484_1, p3484_2, p3484_3,
                            p3484_4, p3484_5, p3484_6, p3565_1],
               fragment-1: [beam_7_1, p65826_1, p65826_2, p3565_2],
               fragment-2: [beam_7_2, p65826_3, p65826_4, p3565_3],
               fragment-3: [beam_7_3, p65826_5, p65826_6, p3565_4],
               fragment-4: [beam_7_4, p65826_7, p65826_8, p3565_5]},
     joints: {ant: p91988_1},
     notes: "The ant rides a sled whose rails slide in a groove on the base, and the sled's
       rack turns the cams that bounce the four leaf fragments (book 06, steps 13 to 48 and
       68 to 69). ant is the sled with the ant's body plates. ant-figure is the head,
       abdomen, eyes, legs and leaf, whose clips and hollow studs TDL doesn't join, so it
       rides the sled as a gripped loose body."}"""
assert old in t
t = t.replace(old, new, 1)
old2 = "      - {id: ant, text: The ant touching the nest, touching: m06.ant, other: m06.nest}\n"
new2 = """      # The sled stops 1.6 mm short of the base's gears and green slope, where the real ant
      # touches the nest. A body on a slide joint doesn't touch the model it slides on in
      # MuJoCo, so the slide's travel stands in for the contact.
      - {id: ant, text: The ant touching the nest, joint: m06.ant, above: 46}
"""
assert old2 in t
t = t.replace(old2, new2, 1)
F.write_text(t, encoding="utf-8")
