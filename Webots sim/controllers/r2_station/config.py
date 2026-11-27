"""
config.py -- every tunable constant for the R2 sorting station.
================================================================

Same rule as the pharmabot package: logic lives in .py modules, numbers live
here. R2 will eventually exist twice -- once in Webots, once as a real gantry
driven from a Pi -- and those two need different numbers for identical logic.

COORDINATE FRAME
----------------
All station geometry is in R2's OWN local frame, NUE (Y up), matching the world:

    +X  ...  toward the R3 docking bay  ("front" of the station)
    +Y  ...  up
    +Z  ...  station's right, looking along +X

The station origin sits on the floor at the centre of the cabinet footprint.
R1 stands behind R2 (at -X) and drops medicines into the funnel.

    -X                                                        +X
     |<-- funnel/R1 -->|<-- R2 container grid -->|<-- R3 dock -->|

WHY THE UNITS LOOK SMALL
------------------------
SkidBot is a 0.25 m x 0.18 m robot. Everything R2 hands it has to fit on its
back, so a "container" here is a 6 cm box, not a pharmacy tote. The hospital
world is at 1:1 scale but the robots are not; that mismatch is pre-existing and
inherited, not introduced here. Every dimension below is parameterised so the
whole station scales with CONTAINER_SIZE if you ever rebuild at true scale.
"""

import math

# ═══════════════════════════════════════════════════════════════════════
#  CONTAINERS
# ═══════════════════════════════════════════════════════════════════════

CONTAINER_SIZE = (0.060, 0.050, 0.060)   # X, Y(height), Z  in metres
CONTAINER_MASS = 0.020                   # kg, empty

# Height of a container's top face above the deck it stands on. The gantry
# connector must descend to exactly this to latch.
CONTAINER_TOP = CONTAINER_SIZE[1]

# ═══════════════════════════════════════════════════════════════════════
#  R2 STORAGE GRID  (3 x 3)
# ═══════════════════════════════════════════════════════════════════════

R2_GRID_ROWS = 3        # along X
R2_GRID_COLS = 3        # along Z
R2_SLOT_PITCH = 0.090   # m, centre-to-centre, both axes

# Centre of the R2 grid in station-local coordinates.
R2_GRID_CX = -0.100     # X
R2_GRID_CZ = 0.000      # Z
R2_DECK_Y = 0.300       # Y of the deck surface the containers stand on

# ═══════════════════════════════════════════════════════════════════════
#  R3 ONBOARD GRID  (2 x 2)  -- geometry of the dock, not of the robot
# ═══════════════════════════════════════════════════════════════════════

R3_GRID_ROWS = 2
R3_GRID_COLS = 2
R3_SLOT_PITCH = 0.075

# Where R3's grid centre lands, in station-local coordinates, when R3 is
# correctly docked. The docking tolerance below is what makes this survivable:
# R3 will not park perfectly, so the station reads R3's actual pose and offsets
# these before commanding the gantry.
R3_DOCK_CX = 0.345      # X -- out in front of the cabinet.
                        # Was 0.360. Measured 04 Sep: with R3 parked at the
                        # far corner of its docking tolerance (3 cm, 8 deg),
                        # the outer container sat 6 mm inside the rail limit
                        # once AXIS_TOL was taken off. That is not margin.
                        # Pulling the dock in 15 mm and lengthening the rail
                        # 30 mm together buy 51 mm. R3's deck edge still
                        # clears the cabinet by ~0.15 m.
R3_DOCK_CZ = 0.000
R3_DECK_Y = 0.075       # Y of R3's container deck above the floor

# WHICH WAY R3 FACES WHEN PARKED, in the station frame.
#
# pi = nose-in: R3 drives at the cabinet and stops, so its own +X points back
# along the station's -X. That is what a delivery robot naturally does when it
# approaches a station, and it is what the world file does today.
#
# This constant is not cosmetic, for two reasons.
#
#  1. Without it the station measured R3's heading against zero and saw a 180
#     degree error on every arrival, so it would have refused to dock forever.
#  2. A 2x2 grid rotated by 180 degrees maps slot (0,0) onto (1,1) and (0,1)
#     onto (1,0). Ignore the convention and the gantry reaches confidently for
#     the diagonally opposite container -- no error, no warning, wrong box. That
#     is the kind of bug that ships.
#
# Set this to 0.0 if you would rather R3 backed into the bay.
R3_DOCK_YAW = math.pi

# How far off the nominal dock pose R3 is allowed to be before the station
# refuses to run the gantry. Sized from the gantry's own placement accuracy.
DOCK_POS_TOL = 0.030    # m
DOCK_YAW_TOL = math.radians(8)

# ═══════════════════════════════════════════════════════════════════════
#  GANTRY
# ═══════════════════════════════════════════════════════════════════════
#
# Three prismatic axes in series: X (long rail), Z (cross carriage), lift (Y).
# The head carries a Connector that latches container lids.
#
# The X rail has to span BOTH grids -- R2 storage at X ~= -0.19..-0.01 and the
# R3 dock at X ~= +0.32..+0.40 -- which is what makes a gantry the right answer
# here rather than an arm.

GANTRY_X_MIN = -0.220
GANTRY_X_MAX = 0.470     # rail beams run to +0.515; see R3_DOCK_CX
GANTRY_Z_MIN = -0.130
GANTRY_Z_MAX = 0.130

GANTRY_RAIL_Y = 0.620        # Y of the rail; lift extends downward from here
GANTRY_LIFT_MAX = 0.530      # m of downward travel from the rail
#
# 0.530 not 0.480: reaching R3's deck needs 0.620 - (0.075 + 0.050) = 0.495 m of
# extension. The first draft was 0.480 and geometry.reachability_report() caught
# it -- all four R3 slots OUT OF RANGE by 15 mm. That error is invisible in a
# world file and would have shown up as "the gantry stops just above the robot".

# Speeds. Deliberately slow: this is a machine handling medication next to a
# robot, and fast gantries look impressive right up until they shear a
# container off its slot.
GANTRY_XZ_SPEED = 0.25       # m/s on the horizontal axes
GANTRY_LIFT_SPEED = 0.15     # m/s vertical -- slower, it is the risky axis

# "Arrived" tolerance for a commanded axis position.
AXIS_TOL = 0.002             # m

# Safe cruising height for the lift: fully retracted plus a margin. Horizontal
# moves are only legal at or above this.
LIFT_TRAVEL_SAFE = 0.020     # m of extension -- essentially stowed

# Time the connector needs to make or break a latch, in seconds. Webots
# Connector locking is instantaneous, but a real electromagnet or vacuum cup is
# not, and the state machine should not learn a habit the hardware cannot keep.
LATCH_SETTLE_TIME = 0.25

# ═══════════════════════════════════════════════════════════════════════
#  FUNNEL + CONVEYOR
# ═══════════════════════════════════════════════════════════════════════
#
# The funnel is passive geometry; R1 drops into it and gravity does the rest.
# Underneath sits a mini conveyor on two prismatic axes, so it can address any
# cell of the 3x3 grid and release an item into it:
#
#   conveyor_extend  -- along X, chooses the grid ROW
#   conveyor_shift   -- along Z, chooses the grid COLUMN
#   belt             -- velocity-controlled surface that carries the item to
#                       the lip and lets it fall

FUNNEL_X = -0.345            # station-local X of the funnel mouth; deliberately
                             # equal to CONVEYOR_X_MIN so the hopper discharges
                             # onto the belt at its home position.
                             #
                             # Was -0.230, and that was a collision. A 70 mm
                             # mouth there reached x = -0.160, while the gantry
                             # head (44 mm wide) has to get to x = -0.212 to
                             # serve the back row of containers -- the row R2
                             # fills FIRST. The gantry could not reach row 0 at
                             # all. Nothing caught it because R2's gantry had
                             # never run in Webots; the headless rig models the
                             # axes, not the geometry they move through.
FUNNEL_Y = 0.595             # Y of the funnel rim. Under the gantry bridge,
                             # whose lowest part sweeps at 0.605.
FUNNEL_MOUTH_R = 0.110       # m -- 220 mm across, so R1 does not have to be
                             # accurate to drop into it. R1's drop chute is
                             # gone; this catches the strip instead.

# Throat plane. The PROTO puts a single-ray through-beam here, and a rising
# edge on it is the sensor a real station would use.
#
# It is not enough on its own in simulation. A 10 mm tablet released at the rim
# is doing ~1.6 m/s by the time it reaches this plane, so it advances ~13 mm per
# 8 ms tick — comparable to its own diameter. Sampling a zero-width beam at that
# rate misses the object more often than it catches it, and the station then
# waits forever for an item that already went past. So Webots also watches the
# capture volume below with the supervisor; the two triggers are independent and
# deduplicated by node.
FUNNEL_THROAT_Y = 0.482      # Y of the through-beam
# The cone runs from the rim down to the neck; the neck is a straight tube.
# tools/gen_r2_funnel.py builds both the visual and the collision geometry
# from these four numbers, so the picture and the physics cannot disagree.
FUNNEL_NECK_TOP_Y = 0.495
FUNNEL_NECK_BOTTOM_Y = 0.440
FUNNEL_NECK_R = 0.060        # 120 mm bore. Was 45 mm — and R1's longest strip
                             # is 90 mm, so it would have bridged the neck and
                             # sat there rather than passing through. A neck
                             # narrower than the longest thing you put in it is
                             # a jam waiting to happen.
FUNNEL_CAPTURE_R = 0.110     # = FUNNEL_MOUTH_R. Capture on ENTRY, not at the
                             # throat.
                             #
                             # R1 fans its releases across 140 mm (four slot
                             # indices, so four arms do not stack strips on one
                             # spot) — measured, not assumed. A capture radius
                             # sized for the 45 mm neck missed a strip released
                             # 70 mm off axis, which is where the very first
                             # pick lands. And a 90 mm strip may simply bridge
                             # a 90 mm neck and never reach the throat at all.
                             #
                             # So the rule is "it went into the funnel", which
                             # is decided at the mouth. The cone below is real
                             # collision geometry now, so this is belt and
                             # braces rather than the only mechanism.
FUNNEL_CAPTURE_Y_LO = 0.405  # 5 mm above the belt surface, which
                             # moved to 0.400 with the turntable
FUNNEL_CAPTURE_Y_HI = 0.650  # ABOVE the highest release (0.635), on purpose.
                             #
                             # The strip is claimed the tick it appears in the
                             # mouth, before the physics engine touches it. The
                             # band used to stop below the rim so you could
                             # watch it fall in -- and what actually happened
                             # was that ODE ejected it at 9 m/s. A strip
                             # spawned even slightly interpenetrating the cone
                             # gets a separation impulse, and it left the world
                             # on a ballistic arc while the console reported it
                             # fed correctly.
                             #
                             # This is the same modelling choice the belt
                             # already makes: accept_item() is a no-op in
                             # Webots and ConveyorJob is a state machine, not
                             # simulated friction. The funnel's collision shell
                             # stays -- it matters for anything arriving with
                             # real velocity -- but the handover itself is
                             # decided geometrically, which cannot be ejected,
                             # tunnelled through, or jammed.

# ── What R1 actually does at the handover ─────────────────────────────
#
# MEASURED from R1's controller through the generated frame adapter, not
# guessed and not idealised. R1 carries the strip to CHUTE_X and releases it
# at CHUTE_Y + offset, where offset fans across the chute so four arms do not
# stack strips on one spot:
#
#     offset = -span/2 + (pick_index % 4) * (span/3),  span = 0.140
#
# In R2's frame that is dead on the funnel axis in X, fanned +/-70 mm in Z, a
# few centimetres above the rim. The FIRST pick of any run lands at the far
# edge of that fan — which a tidy centred test drop would never exercise, and
# which is exactly the strip that went missing.
R1_RELEASE_FAN_Z = (+0.070, +0.023, -0.023, -0.070)
R1_RELEASE_ABOVE_RIM = (0.032, 0.036, 0.040, 0.032)

# A medicine strip, for the bench feeder. Matches R1's catalogue: the largest
# is 90 x 32 mm, which is the one that has to fit through the funnel.
STRIP_SIZE = (0.090, 0.002, 0.032)

# ═══════════════════════════════════════════════════════════════════════
#  ROTATING PLATFORM + RADIAL CONVEYOR
# ═══════════════════════════════════════════════════════════════════════
#
# This replaces the two-axis (X, Z) cartesian conveyor with the mechanism the
# prototype actually uses: a turntable directly under the funnel carrying a
# belt that extends radially. Rotating aims it at a grid column, extending
# picks the row, and the belt tips the item off its far end.
#
#     funnel neck (r = 0)  ->  belt receives at the axis
#     rotate  theta        ->  choose the column
#     extend  reach        ->  choose the row
#     run the belt         ->  discharge off the tip
#
# The 3x3 grid in polar coordinates about the funnel axis, measured:
#
#     row 0   reach 0.155   theta   0 / +-30.1 deg
#     row 1   reach 0.245   theta   0 / +-20.2 deg
#     row 2   reach 0.335   theta   0 / +-15.0 deg
#
# A turntable at a FIXED radius could only ever serve a ring, which is why the
# radial axis is not optional -- it is what turns a rotating platform into
# something that can address a grid.

TURNTABLE_X = FUNNEL_X       # the axis sits exactly under the funnel, so the
                             # belt receives at r = 0 whatever the angle
TURNTABLE_Z = 0.0
CONVEYOR_Y = 0.400           # Y of the belt surface. 40 mm below the funnel
                             # neck it catches from, 50 mm above the container
                             # rims it discharges into.

TURNTABLE_MIN = math.radians(-38.0)   # needs +-30.1 for the corner slots;
TURNTABLE_MAX = math.radians(+38.0)   # the rest is margin, not decoration
TURNTABLE_SPEED = 1.2        # rad/s

# The belt, enlarged. R1's longest strip is 90 x 32 mm and the old deck was
# 110 x 55 mm -- 10 mm of clearance at the sides for something arriving with
# a tumble on it. 180 x 120 mm gives 44 mm each way.
BELT_LEN = 0.180
BELT_WIDTH = 0.120
BELT_THICK = 0.010

# `reach` is the DISCHARGE POINT's distance from the turntable axis, not the
# slider position -- the slider sits half a belt behind it. Naming the useful
# quantity keeps the half-belt offset in one place.
REACH_MIN = 0.110            # NOT 0.150. This is the park/receive position,
                             # and it has to keep the belt out of the gantry's
                             # way, not just reach the nearest slot.
                             #
                             # Measured: the gantry head descends to x = -0.212
                             # to serve row 0, passing straight through the
                             # belt's 0.390..0.400 band. At reach 0.150 the
                             # belt tip sits at x = -0.195 and clashes by
                             # 17 mm. Swinging the turntable aside makes it
                             # WORSE -- the belt is 120 mm wide now, so its
                             # downstream corner swings forward faster than
                             # the tip retreats. At 0.110 the tip is at
                             # -0.235, clear by 23 mm, and the belt still
                             # spans r = -0.070..0.110 so it covers the funnel
                             # axis and can receive.
REACH_MAX = 0.360            # covers row 2 corners at 0.347
# Where the platform must be parked before the gantry may descend over the
# deck. Centred, fully retracted: 23 mm of clearance. Swung aside it is 9 mm,
# which is not clearance, it is luck.
TURNTABLE_PARK = 0.0
REACH_PARK = REACH_MIN

CONVEYOR_SPEED = 0.20        # m/s on the radial axis
BELT_SPEED = 0.15            # m/s surface speed

# How long the belt runs to discharge one item once positioned.
BELT_DISCHARGE_TIME = 0.8    # s

# ═══════════════════════════════════════════════════════════════════════
#  STATION BEHAVIOUR
# ═══════════════════════════════════════════════════════════════════════

CONTROL_PERIOD = 0.032       # s -- matches the world's basicTimeStep

# A container is "full" once it holds at least this many items. The prototype
# uses 1; the design allows several doses per container.
ITEMS_PER_CONTAINER = 1

# Guard rails. Every one of these exists because the alternative is a machine
# that hangs silently instead of reporting a fault.
MAX_TRANSFER_TIME = 45.0     # s for a single container transfer
MAX_ORDER_TIME = 300.0       # s from order start to staged
FAULT_REQUIRES_RESET = True  # a fault latches; it does not self-clear

# ═══════════════════════════════════════════════════════════════════════
#  DEVICE NAMES  (must match R2SortingStation.proto)
# ═══════════════════════════════════════════════════════════════════════

MOTOR_GANTRY_X = "gantry_x_motor"
MOTOR_GANTRY_Z = "gantry_z_motor"
MOTOR_GANTRY_LIFT = "gantry_lift_motor"
MOTOR_TURNTABLE = "turntable_motor"
MOTOR_CONVEYOR_REACH = "conveyor_reach_motor"
MOTOR_BELT = "belt_motor"

SENSOR_GANTRY_X = "gantry_x_sensor"
SENSOR_GANTRY_Z = "gantry_z_sensor"
SENSOR_GANTRY_LIFT = "gantry_lift_sensor"
SENSOR_TURNTABLE = "turntable_sensor"
SENSOR_CONVEYOR_REACH = "conveyor_reach_sensor"

CONNECTOR_HEAD = "gantry_connector"
FUNNEL_DETECTOR = "funnel_detector"     # DistanceSensor across the funnel throat

# ═══════════════════════════════════════════════════════════════════════
#  FEATURE FLAGS
# ═══════════════════════════════════════════════════════════════════════
#
# Same convention as pharmabot/config.py: a flag exists so a behaviour change
# can be turned on alone, with the test suite watching.

# Refuse any horizontal gantry move while the lift is extended below the safe
# height. Without this the head can drag a held container through the grid.
FIX_GANTRY_TRAVEL_INTERLOCK = True

# Command every actuator on every tick, even when idle. Directly inherited from
# pharmabot's FIX_ALWAYS_COMMAND_MOTORS: an actuator that is never commanded
# holds its last value, which is how a stopped machine keeps moving.
FIX_ALWAYS_COMMAND_ACTUATORS = True

# Verify a slot is actually empty before placing and actually occupied before
# picking, instead of trusting the station's own bookkeeping.
FIX_VERIFY_SLOT_STATE = True
