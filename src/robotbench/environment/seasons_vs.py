"""The three past SPIKE Prime season fields made from VirtualSpike's field files.

``robotbench.environment.virtualspike`` writes them. Each season's README.md in
examples/environments/<key>/ gives the sources and licenses.
"""

from __future__ import annotations

from robotbench.environment.geometry import arc_polygon
from robotbench.environment.virtualspike import Piece, Season

TABLE = (2362, 1143)
HOME_R = 483  # radius of the red and blue arcs, measured on VirtualSpike's mat images


def _pts(points) -> str:
    return "[" + ", ".join(f"[{x:g}, {y:g}]" for x, y in points) + "]"


def areas(mat_w: float) -> str:
    """Home and launch areas: a quarter circle in each bottom corner of the mat, and home
    adds the strip of table beside the mat on that side."""
    side = round((TABLE[0] - mat_w) / 2, 1)
    h = TABLE[1]
    arc_l = [(round(x, 1), round(y, 1)) for x, y in arc_polygon(0, 0, HOME_R, 0, 90, 24)]
    arc_r = [
        (round(x, 1), round(y, 1)) for x, y in arc_polygon(mat_w, 0, HOME_R, 90, 180, 24)
    ]
    # arc_polygon starts at the center; keep the arc only
    arc_l = [p for p in arc_l if (p[0], p[1]) != (0, 0)]
    arc_r = [p for p in arc_r if (p[0], p[1]) != (mat_w, 0)]
    left = [(-side, 0)] + arc_l + [(0, h), (-side, h)]
    right = [(mat_w + side, 0), (mat_w + side, h), (mat_w, h)] + arc_r
    return f"""areas:
  # Home is a quarter circle of {HOME_R} mm in each bottom corner of the mat, plus the strip
  # of table beside the mat on that side, wall to wall. The radius was measured on the red
  # and blue arcs of VirtualSpike's mat image (482 to 489 mm).
  home-left: {{kind: home, points: {_pts(left)}}}
  home-right: {{kind: home, points: {_pts(right)}}}
  launch-left: {{kind: launch, home: home-left,
                arc: {{center: [0, 0], radius: {HOME_R}, from_deg: 0, to_deg: 90}}}}
  launch-right: {{kind: launch, home: home-right,
                 arc: {{center: [{mat_w:g}, 0], radius: {HOME_R}, from_deg: 90, to_deg: 180}}}}
"""


COORDS = """#
# Mat coordinates are mm from the mat's bottom left corner (the corner in the left launch
# area), x along the bottom wall and y away from it. A model's at: [x, y, heading] puts the
# origin of its model file at (x, y) and turns it heading degrees counterclockwise, seen from
# above. The model's lowest point rests on the mat.
#
# The positions come from VirtualSpike's models/{year}/field.json, turned into mat mm by
# robotbench.environment.virtualspike.pose. The model files in models/ are copies of this
# repository's imports of VirtualSpike's LDraw files
# (examples/library/github-tools-for-fll--VirtualSpike/), which keep each file's origin.
#
# Every model is one piece (bodies: {{base: []}}) and has no joints yet, so no mission is
# scored yet. Each mission's notes list its scoring from the rulebook, where there is one.
"""


def header(title: str, season: str, year: str, mat_w: float, mat_note: str,
           sources: str) -> str:
    return (
        f"# FLL Challenge {title} robot game.\n#\n{sources}"
        + COORDS.format(year=year)
        + f"""#
# There's no mat image. The mat art belongs to FIRST and LEGO, and VirtualSpike's license
# covers its own code, not the art, so add a scan or a photo of your own mat in the editor.
# See README.md.

environment: "0.1"
season: {season}
version: 1

# Inside size 93 x 45 in (2362 x 1143 mm), as VirtualSpike builds the table.
# {mat_note}
table: {{inside_mm: [{TABLE[0]}, {TABLE[1]}], wall_height_mm: 64, wall_thickness_mm: 38,
        mat_align: bottom-center}}
mat: {{image: null, size_mm: [{mat_w:g}, {TABLE[1]}]}}

"""
        + areas(mat_w)
    )


def _rules(rule_pages: str, update: str = "") -> str:
    return f"""rules:
  # From the robot game rulebook, {rule_pages}.
  match_seconds: 150
  inspection:
    height_limit_mm: 305
    all_in_launch_areas: true
    one_launch_area_points: 20
    controllers: 1
    motors: 4
    sensor_types: [force, color, distance, gyro]
  launch: {{robot_in_launch_area: true, moved_objects_in_launch_area: true}}
  home:
    sections: [home-left, home-right]
    no_handing_between_sections: true
    interruption_costs_token: true
    stop_in_place_free: true
    referee_takes_pieces: true
  precision_tokens:
    start: 6
    points: {{0: 0, 1: 10, 2: 15, 3: 25, 4: 35, 5: 50, 6: 50}}
  notes:
    - Equipment can be stored in the areas left and right of the mat, about 171 by 1143 mm.
    - Teams may not separate the Dual Lock, take models apart or break a model.{update}
"""


def _mission(mid: str, name: str, models: list[str], lines: list[str] | None) -> str:
    out = f"  - id: {mid}\n    name: \"{name}\"\n    models: [{', '.join(models)}]\n"
    if lines:
        out += "    notes: >-\n      Not scored yet. Rulebook scoring: " + " ".join(lines) + "\n"
    else:
        out += "    notes: Not scored yet. No rulebook for this season is in refs/.\n"
    out += "    score: []\n"
    return out


# --- MASTERPIECE 2023-24 ----------------------------------------------------------------

MASTERPIECE_PIECES = [
    Piece("Dragon.ldr", "m01", "M01 3D Cinema", "M01"),
    Piece("SceneChange.ldr", "m02", "M02 Theater Scene Change", "M02"),
    Piece("ImmersiveExperience.ldr", "m03", "M03 Immersive Experience", "M03"),
    Piece("Pedestal.ldr", "m04", "M04 MASTERPIECE", "M04"),
    Piece("Statue.ldr", "m05", "M05 Augmented Reality Statue", "M05"),
    Piece("Stage.ldr", "m06-07", "M06 and M07 stage", "M06"),
    Piece("CameraTrack.ldr", "m08-track", "M08 camera track", "M08"),
    Piece("CameraShooter.ldr", "m08-cart", "M08 camera cart", "M08"),
    Piece("Camera.ldr", "m08-camera", "M08 camera", "M08",
          note="VirtualSpike sets the camera 23 mm up on the cart and tips it 10 degrees. "
               "This field rests every model on the mat, so the camera sits inside the cart."),
    Piece("MovieSet.ldr", "m09", "M09 Movie Set", "M09"),
    Piece("Mixer.ldr", "m10", "M10 Sound Mixer", "M10"),
    Piece("LightShow.ldr", "m11", "M11 Light Show", "M11"),
    Piece("Artist.ldr", "m12", "M12 Virtual Reality Artist", "M12"),
    Piece("CraftCreator.ldr", "m13", "M13 Craft Creator", "M13"),
    *[Piece("Audience.ldr", f"m14-audience-{i + 1}", f"M14 audience member {i + 1}", "M14", i)
      for i in range(7)],
    Piece("Sam.ldr", "m15-sam", "M15 expert Sam", "M15"),
    Piece("Anna.ldr", "m15-anna", "M15 expert Anna", "M15"),
    Piece("Noah.ldr", "m15-noah", "M15 expert Noah", "M15"),
    Piece("Izzy.ldr", "m15-izzy", "M15 expert Izzy", "M15"),
    Piece("Emily.ldr", "m15-emily", "M15 expert Emily", "M15"),
]

MASTERPIECE_MISSIONS = [
    ("M01", "3D Cinema", ["m01"]),
    ("M02", "Theater Scene Change", ["m02"]),
    ("M03", "Immersive Experience", ["m03"]),
    ("M04", "MASTERPIECE", ["m04"]),
    ("M05", "Augmented Reality Statue", ["m05"]),
    ("M06", "Music Concert Lights and Sounds", ["m06-07"]),
    ("M07", "Hologram Performer", ["m06-07"]),
    ("M08", "Rolling Camera", ["m08-track", "m08-cart", "m08-camera"]),
    ("M09", "Movie Set", ["m09"]),
    ("M10", "Sound Mixer", ["m10"]),
    ("M11", "Light Show", ["m11"]),
    ("M12", "Virtual Reality Artist", ["m12"]),
    ("M13", "Craft Creator", ["m13"]),
    ("M14", "Audience Delivery", [f"m14-audience-{i + 1}" for i in range(7)]),
    ("M15", "Expert Delivery", ["m15-sam", "m15-anna", "m15-noah", "m15-izzy", "m15-emily"]),
]

MASTERPIECE = Season(
    key="masterpiece-2023",
    year="2024",
    season="MASTERPIECE 2023-24",
    pieces=MASTERPIECE_PIECES,
    header=header(
        "MASTERPIECE 2023-24", "MASTERPIECE 2023-24", "2024", 2011,
        "VirtualSpike gives the mat as 79.19 x 45.18 in (2011 x 1148 mm), and it's cut to the "
        "table's 1143 mm here.",
        "# No MASTERPIECE rulebook is in refs/, so this file has no scoring and keeps the app's\n"
        "# default rules (2.5 minute match, 305 mm height limit) without precision tokens. The\n"
        "# mission names are the list in examples/library/sources/survey-related-sets.yaml,\n"
        "# which matches VirtualSpike's mission numbers and model file names.\n",
    ),
    tail="rules:\n  notes:\n    - No MASTERPIECE rulebook is in refs/. These are the app's default rules.\n\n"
    "missions:\n" + "\n".join(_mission(m, n, ms, None) for m, n, ms in MASTERPIECE_MISSIONS),
)

# --- SUBMERGED 2024-25 ------------------------------------------------------------------

SUBMERGED_PIECES = [
    Piece("CoralNursery.ldr", "m01", "M01 Coral Nursery", "M01"),
    Piece("Shark.ldr", "m02", "M02 Shark", "M02"),
    Piece("CoralReef.ldr", "m03", "M03 Coral Reef", "M03"),
    Piece("Coral1.ldr", "m03-segment-1", "M03 reef segment 1", "M03"),
    Piece("Coral2.ldr", "m03-segment-2", "M03 reef segment 2", "M03"),
    Piece("Coral3.ldr", "m03-segment-3", "M03 reef segment 3", "M03"),
    Piece("WreckFront.ldr", "m05", "M05 shipwreck front", "M05"),
    Piece("WreckBack.ldr", "m06-07", "M06 and M07 shipwreck back", "M06"),
    Piece("ArtificialHabitat.ldr", "m08", "M08 Artificial Habitat", "M08"),
    Piece("UnknownCreature.ldr", "m09", "M09 Unexpected Encounter", "M09"),
    Piece("Submarine.ldr", "m10", "M10 submersible", "M10",
          note="VirtualSpike puts it 38 mm past the top wall, where the two tables meet."),
    Piece("Sonar.ldr", "m11", "M11 Sonar Discovery", "M11"),
    Piece("Whale.ldr", "m12", "M12 whale", "M12"),
    *[Piece("Krill.ldr", f"m12-krill-{i + 1}", f"M12 krill {i + 1}", "M12", i) for i in range(5)],
    Piece("ChangeShippingLanes.ldr", "m13", "M13 Change Shipping Lanes", "M13"),
    Piece("WaterSample.ldr", "m14-water", "M14 water sample", "M14"),
    Piece("SeaBedSample.ldr", "m14-seabed", "M14 seabed sample", "M14"),
    Piece("PlanktonSample.ldr", "m14-plankton", "M14 plankton sample", "M14"),
    Piece("WestDock.ldr", "m15-west-dock", "M15 west dock", "M15"),
    Piece("Ship.ldr", "m15-vessel", "M15 research vessel", "M15"),
    Piece("EastDock.ldr", "m15-east-dock", "M15 east dock", "M15"),
]

SUBMERGED_MISSIONS = [
    ("M01", "Coral Nursery", ["m01"], [
        "Coral tree hanging on the coral tree support 20, bonus 10 if the bottom of the coral",
        "tree is in its holder. Coral buds flipped up 20."]),
    ("M02", "Shark", ["m02"], [
        "Shark no longer touching the cave 20. Shark touching the mat and at least partly in",
        "the shark habitat 10."]),
    ("M03", "Coral Reef", ["m03", "m03-segment-1", "m03-segment-2", "m03-segment-3"], [
        "Coral reef flipped up, not touching the mat 20. Each reef segment standing upright,",
        "outside home and touching the mat 5."]),
    ("M04", "Scuba Diver", ["m01", "m03"], [
        "Scuba diver no longer touching the coral nursery 20. Scuba diver hanging on the coral",
        "reef support 20."]),
    ("M05", "Angler Fish", ["m05"], ["Angler fish latched within the shipwreck 30."]),
    ("M06", "Raise the Mast", ["m06-07"], ["Shipwreck's mast completely raised 30."]),
    ("M07", "Kraken's Treasure", ["m06-07"], [
        "Treasure chest completely outside the kraken's nest 20."]),
    ("M08", "Artificial Habitat", ["m08"], [
        "Each artificial habitat stack segment completely flat and upright 10."]),
    ("M09", "Unexpected Encounter", ["m09"], [
        "Unknown creature released 20. Unknown creature at least partly in the cold seep 10."]),
    ("M10", "Send Over the Submersible", ["m10"], [
        "Your team's yellow flag down 30. Submersible clearly closer to the opposing field 10."]),
    ("M11", "Sonar Discovery", ["m11"], [
        "One whale revealed 20, bonus 10 if both whales are revealed."]),
    ("M12", "Feed the Whale", ["m12"] + [f"m12-krill-{i + 1}" for i in range(5)], [
        "Each krill at least partly in the whale's mouth 10."]),
    ("M13", "Change Shipping Lanes", ["m13"], [
        "Ship in the new shipping lane, touching the mat 20."]),
    ("M14", "Sample Collection", ["m14-water", "m14-seabed", "m14-plankton", "m06-07"], [
        "Water sample completely outside the water sample area 5. Seabed sample no longer",
        "touching the seabed 10. Plankton sample no longer touching the kelp forest 10. A piece",
        "of the trident no longer touching the shipwreck 20, bonus 10 if both pieces are no",
        "longer touching it."]),
    ("M15", "Research Vessel", ["m15-west-dock", "m15-vessel", "m15-east-dock"], [
        "Each sample at least partly in the research vessel's cargo area 5, each trident part",
        "5, the treasure chest 5. The port's latch at least partly in the research vessel's",
        "loop 20."]),
]

SUBMERGED = Season(
    key="submerged-2024",
    year="2025",
    season="SUBMERGED 2024-25",
    pieces=SUBMERGED_PIECES,
    header=header(
        "SUBMERGED 2024-25", "SUBMERGED 2024-25", "2025", 2011,
        "VirtualSpike gives the mat as 79.19 x 45.18 in (2011 x 1148 mm), and it's cut to the "
        "table's 1143 mm here.",
        "# Mission names, scoring and rules come from the SUBMERGED Robot Game Rulebook\n"
        "# (FLL_Challenge RGR_SUBMERGED Digital.pdf in refs/library-pdf/related-sets/\n"
        "# fll-mission-model/submerged-element-and-prepack-overview/submerged-challenge-\n"
        "# guidebooks.zip), missions on pages 9 to 13 and rules on pages 14 to 19. The\n"
        "# season's Challenge Updates aren't in refs/.\n",
    ),
    tail=_rules("pages 9, 13 and 15 to 18")
    + "\nmissions:\n"
    + "\n".join(_mission(m, n, ms, ls) for m, n, ms, ls in SUBMERGED_MISSIONS),
)

# --- UNEARTHED 2025-26 ------------------------------------------------------------------

UNEARTHED_PIECES = [
    Piece("SurfaceBrushing.ldr", "m01", "M01 Surface Brushing", "M01"),
    Piece("MapReveal.ldr", "m02", "M02 Map Reveal", "M02"),
    Piece("MineshaftExplorer.ldr", "m03-04", "M03 and M04 mine", "M03",
          note="The mineshaft reaches 200 mm through the top wall into the opposing table. "
               "VirtualSpike also places the opposing team's mine there, and this field "
               "leaves it out."),
    Piece("WhoLivedHere.ldr", "m05", "M05 Who Lived Here?", "M05"),
    Piece("Forge.ldr", "m06", "M06 Forge", "M06"),
    Piece("HeavyLifting.ldr", "m07", "M07 Heavy Lifting", "M07"),
    Piece("Silo.ldr", "m08", "M08 Silo", "M08"),
    Piece("WhatsForSale.ldr", "m09", "M09 What's on Sale?", "M09"),
    Piece("TipTheScales.ldr", "m10", "M10 Tip the Scales", "M10"),
    Piece("AnglerArtifacts.ldr", "m11", "M11 Angler Artifacts", "M11"),
    Piece("SalvageOperation.ldr", "m12", "M12 Salvage Operation", "M12"),
    Piece("StatueRebuild.ldr", "m13", "M13 Statue Rebuild", "M13"),
    Piece("Forum1.ldr", "m14-forum-1", "M14 forum, part 1", "M14"),
    Piece("Forum2.ldr", "m14-forum-2", "M14 forum, part 2", "M14"),
    *[Piece("SiteMarker.ldr", f"m15-flag-{i + 1}", f"M15 flag {i + 1}", "M15", i)
      for i in range(3)],
]

UNEARTHED_MISSIONS = [
    ("M01", "Surface Brushing", ["m01"], [
        "Each soil deposit completely cleared, touching the mat 10. Archaeologist's brush not",
        "touching the dig site 10."]),
    ("M02", "Map Reveal", ["m02"], ["Each topsoil section completely cleared 10."]),
    ("M03", "Mineshaft Explorer", ["m03-04"], [
        "Your team's minecart on the opposing team's field 30, bonus 10 if the opposing team's",
        "minecart is on your team's field. The minecart must pass completely through the",
        "mineshaft entry."]),
    ("M04", "Careful Recovery", ["m03-04"], [
        "Precious artifact not touching the mine 30. Both support structures standing 10."]),
    ("M05", "Who Lived Here?", ["m05"], ["Structure floor completely upright 30."]),
    ("M06", "Forge", ["m06"], ["Each ore block not touching the forge 10."]),
    ("M07", "Heavy Lifting", ["m07"], ["Millstone no longer touching its base 30."]),
    ("M08", "Silo", ["m08"], ["Each preserved piece outside the silo 10."]),
    ("M09", "What's on Sale?", ["m09"], [
        "Roof completely raised 20. Market wares raised 10."]),
    ("M10", "Tip the Scales", ["m10"], [
        "Scale tipped and touching the mat 20. Scale pan completely removed 10."]),
    ("M11", "Angler Artifacts", ["m11"], [
        "Artifacts raised above the ground layer 20, bonus 10 if the crane flag is at least",
        "partly lowered."]),
    ("M12", "Salvage Operation", ["m12"], [
        "Sand completely cleared (the pull activator past the line on the mat) 20. Ship",
        "completely raised 10."]),
    ("M13", "Statue Rebuild", ["m13"], ["Statue completely raised 30."]),
    ("M14", "Forum", ["m14-forum-1", "m14-forum-2"], [
        "Each artifact touching the mat and at least partly in the forum 5: brush, topsoil,",
        "precious artifact, opposing team's minecart, ore with fossilized artifact, millstone,",
        "scale pan."]),
    ("M15", "Site Marking", ["m15-flag-1", "m15-flag-2", "m15-flag-3"], [
        "Each site with a flag at least partly inside and touching the mat 10. The sites are",
        "outlined on the mat wireframe."]),
]

UNEARTHED = Season(
    key="unearthed-2025",
    year="2026",
    season="UNEARTHED 2025-26",
    pieces=UNEARTHED_PIECES,
    header=header(
        "UNEARTHED 2025-26", "UNEARTHED 2025-26", "2026", 2000,
        "VirtualSpike gives the mat as 78.74 x 44.92 in (2000 x 1141 mm), and it's taken as "
        "the table's 1143 mm here.",
        "# Mission names, scoring and rules come from the UNEARTHED Robot Game Rulebook\n"
        "# (fll-challenge-unearthed-rgr.pdf in refs/library-pdf/related-sets/\n"
        "# fll-mission-model/unearthed-element-and-prepack-overview/fll-challenge-unearthed-\n"
        "# guidebooks.zip), missions on pages 8 to 12 and rules on pages 13 to 18. The\n"
        "# season's Challenge Updates aren't in refs/.\n",
    ),
    tail=_rules("pages 8, 12, 14 and 15")
    + "\nmissions:\n"
    + "\n".join(_mission(m, n, ms, ls) for m, n, ms, ls in UNEARTHED_MISSIONS),
)

SEASONS = [MASTERPIECE, SUBMERGED, UNEARTHED]
