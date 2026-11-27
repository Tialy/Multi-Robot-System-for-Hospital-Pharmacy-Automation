"""
print_config.py -- numbers that only the PHYSICAL R2 needs.
============================================================

Geometry shared with the simulation (rotor, funnel, plate, hole, shutter,
chute, legs...) is NOT here: it comes from
controllers/r2_carousel/carousel_config.py, the one source both the Webots
model and these printed parts are generated from.

What lives here: the printer, fits and clearances, and the bought parts the
prints have to fit around (bolts, nuts, bearing, motor, servo, wood).

All lengths in millimetres.
"""

# ── the printer: Bambu Lab A1 mini ─────────────────────────────────────
BED = (180.0, 180.0, 180.0)
BED_MARGIN = 4.0          # keep this far from every edge of the bed

# ── fits ───────────────────────────────────────────────────────────────
FIT = 0.30                # sliding / slot clearance per side
HOLE_EXTRA = 0.20         # printed holes come out small

# ── fasteners ──────────────────────────────────────────────────────────
M3_CLEAR = 3.4
M3_PILOT = 2.6            # for M3 self-tapping into plastic
M3_NUT_AF = 5.5 + 0.4     # across flats, with clearance
M3_NUT_H = 2.4 + 0.3
M3_CSK_D = 6.4            # countersunk head
M4_CLEAR = 4.5
M4_NUT_AF = 7.0 + 0.4
M4_NUT_H = 3.2 + 0.3
M4_CSK_D = 8.4
WOOD_SCREW_CLEAR = 4.0    # #6 / 3.5 mm wood screw
WOOD_SCREW_CSK = 7.5
M2_PILOT = 1.8            # servo-horn screws

# ── bought parts ───────────────────────────────────────────────────────
BEARING_608 = dict(od=22.0, id=8.0, w=7.0)
BEARING_POCKET = 22.15    # press fit for the 608
SHAFT_D = 8.0             # rotor shaft: 8 mm steel rod (or M8 threaded rod)
SHAFT_BORE = 8.25

NEMA17 = dict(side=42.3, boss_d=22.0, boss_h=2.0, bolt_pitch=31.0,
              shaft_d=5.0, shaft_len=24.0, body_len=40.0)
COUPLER = dict(od=19.0, length=25.0)          # 5 mm -> 8 mm rigid coupler

# MG996R (approximate -- check yours; the bracket has washers' worth of play)
SERVO = dict(body_l=40.7, body_w=19.7, case_h=37.0, tab_span=54.5,
             tab_t=2.5, tab_top=29.0, hole_l=49.5, hole_w=10.0, hole_d=4.2,
             shaft_from_end=10.2, horn_top=44.0, horn_d=25.0, horn_t=2.5)

HALL_SENSOR = dict(w=4.1, h=3.1, t=1.6)       # A3144 "UA" body: face 4.1 x 3.1
HALL_HOLE_D = 6.5                             # drilled through the plate for it
TYPICAL_STRIP = (100.0, 50.0, 10.0)           # a common 10-tablet strip
MAGNET = dict(d=6.0, h=3.0)                   # 6 x 3 mm neodymium disc

# ── wood ───────────────────────────────────────────────────────────────
LEG = 25.0                # square battens
LEG_SOCKET = LEG + 2 * FIT
# (the floor board's size and place are in carousel_config: FLOOR_BOARD_*)
PLATE_T = 6.0             # MDF / acrylic disc -- from carousel_config
CHUTE_BOARD_T = 3.0       # hardboard / MDF / acrylic
CHUTE_BOARD_W = 184.0     # under both rails

# ── printed-part wall thicknesses ──────────────────────────────────────
WALL = 4.0
RAIL_W = 8.0              # chute side rails

# Filament colours for the six compartments (rim arcs C1..C6)
RIM_COLOURS = ["red", "amber/orange", "green", "blue", "violet", "teal"]
