"""
carousel_config.py -- every number for the carousel R2, in one place.
=====================================================================

R2 is now a CAROUSEL: two actuators, no rails.

    stepper  turns a 6-compartment rotor over a fixed base plate
    servo    swings a shutter plate away from the one hole in that base plate

    R1's chute -> FUNNEL -> compartment under the funnel   (fill station, back)
                                   |  stepper indexes 60 deg per compartment
                                   v
                 compartment over the HOLE -> shutter opens -> discharge
                 chute -> R3's container                  (discharge station, front)

The fill station and the discharge station are two angles on the same rotor,
180 degrees apart, so R2 can hold up to six orders while R3 is away.

Everything else -- the PROTO, the level worlds, the controller, the headless
tests AND the 3D-printed parts -- reads its numbers from here. Change a
number here and re-run

    python3 tools/gen_r2_carousel.py      (simulation model)
    python3 tools/gen_levels.py           (level worlds)
    python3 tools/r2_print/build.py       (printable STL/STEP + checks)

so the machine in Webots and the machine on the bench stay the same machine.

1 Oct 2026: re-dimensioned for printing (180 mm bed) and for real medicine
strips up to STRIP_MAX: funnel mouth 170 mm, slot outlet, pitch 130 mm,
gear-driven shutter, 608 bearing under the rotor, 25 mm wooden legs.

FRAME (unchanged from the gantry R2, so R1's chute still lines up)
    station-local, NUE, Y up, origin on the floor at the station reference
    +X  toward R3's dock ("front")        -X  toward R1 ("back")
    +Y  up                                +Z  station's right looking along +X
    world = station_to_world(local): the station stands at (9.945, 0, 10.7),
    yawed -90 deg, so local +X is world +Z and local +Z is world -X.

ANGLES on the rotor are measured about +Y (right-handed), from +X:
    a point at (radius r, angle a) sits at   x = AXIS_X + r cos a
                                             z = AXIS_Z - r sin a
    which is exactly where a HingeJoint about +Y carries (r, 0, 0) when its
    position is a. No sign conventions to remember anywhere else.
"""

import math

# ═══════════════════════════════════════════════════════════════════════
#  WHERE R2 STANDS IN THE WORLD  (hand-placed; do not move without R1)
# ═══════════════════════════════════════════════════════════════════════

STATION_TRANSLATION = (9.945, 0.0, 10.7)
STATION_ROTATION = (0.0, 1.0, 0.0, -1.570796)
STATION_YAW = -1.570796

# ═══════════════════════════════════════════════════════════════════════
#  FUNNEL  -- the fixed interface with R1. R1's chute releases at
#  station-local (-0.370, 0.608, 0.000); the funnel has to be under that.
# ═══════════════════════════════════════════════════════════════════════

FUNNEL_X = -0.345
FUNNEL_Z = 0.000
FUNNEL_RIM_Y = 0.595
FUNNEL_MOUTH_R = 0.082          # 164 mm inside, 169 mm outside: the funnel
                                # prints in ONE piece on a 180 mm bed with
                                # margin. Was 220 mm; R1 still lands 25 mm
                                # off axis.
FUNNEL_WALL_T = 0.0024

# The funnel narrows from the round mouth to a SLOT whose long side is radial.
# A round outlet big enough for a real strip (120 x 60 mm needs 135 mm) would
# overhang the compartment's dividers; a 124 x 70 mm slot lands every strip
# lengthwise, inside one compartment.
STRIP_MAX = (0.120, 0.060, 0.012)   # largest strip the machine takes (L, W, T)
FUNNEL_SLOT_L = 0.124           # radial length of the outlet: the whole slot
                                # outline stays 1.5 mm inside the compartment
                                # (rim and dividers), so whatever falls
                                # through it lands clear of both
FUNNEL_SLOT_W = 0.070           # tangential width of the outlet (the
                                # compartment has 71.6 mm at the slot's
                                # inner end)
FUNNEL_SLOT_CORNER_R = 0.004    # small: a big radius clips a long strip's
                                # corners (the 120 x 60 strip then passes
                                # only dead straight -- measured)
FUNNEL_SLOT_TOP_Y = 0.512       # round -> slot transition ends here
FUNNEL_NECK_BOTTOM_Y = 0.502    # 10 mm straight slot below it

# Where R1 lets go, station-local. Mirrored from R1's generated frame so the
# level-3 feeder drops exactly where R1 does; test_carousel.py re-derives it
# from r1_frame.py and fails if the two ever drift.
R1_RELEASE = (-0.370, 0.608, 0.000)

# ── Capture: the moment R2 takes ownership of a strip ─────────────────
#
# R2 is a supervisor and moves strips itself from here on (no collision
# shells inside R2 -- the belt and the chute taught that twice). The only
# question is WHEN it may take one.
#
# R1 carries each strip down the chute and holds it at y = 0.608 on the
# last tick before letting go. If R2 grabbed it while R1 still held it, two
# controllers would be writing the same node -- and R2 used to delete it at
# that point while R1 was still writing to it.
#
# So the band stops 8 mm BELOW R1's release height. A strip only gets there
# by falling, and it only falls after R1 has let go. About 5 ticks.
CAPTURE_R = FUNNEL_MOUTH_R
CAPTURE_Y_HI = 0.600
CAPTURE_Y_LO = 0.440            # generous: anything in the funnel column

# ═══════════════════════════════════════════════════════════════════════
#  ROTOR  (stepper)
# ═══════════════════════════════════════════════════════════════════════

N_COMPARTMENTS = 6
PITCH_R = 0.130                 # compartment centre radius: a 120 mm strip
                                # centred here spans r 70..190, inside the
                                # hub (28) and the rim (196)
AXIS_X = FUNNEL_X + PITCH_R     # -0.215: compartment under the funnel at 180 deg
AXIS_Z = 0.000

FILL_ANGLE = math.pi            # toward R1 (-X): under the funnel
DISCHARGE_ANGLE = 0.0           # toward R3 (+X): over the hole

HUB_R = 0.028
RIM_R = 0.200                   # outer face of the rotor rim
RIM_T = 0.004
DIVIDER_T = 0.004
ROTOR_BOTTOM_Y = 0.456          # 1 mm over the base plate: the dividers sweep
ROTOR_TOP_Y = 0.496             # strips along the plate, they do not lift them

# Compartment 0 is under the funnel when the stepper reads 0.
#   angle of compartment k's centre = FILL_ANGLE + k * PITCH_ANGLE + rotor
PITCH_ANGLE = 2.0 * math.pi / N_COMPARTMENTS

ROTOR_SPEED = 1.6               # rad/s -> 0.65 s per compartment
ROTOR_TOL = math.radians(0.5)   # "arrived"
ROTOR_SETTLE = 0.15             # s held still before a drop or a discharge

# Each compartment has a colour on its rim so you can follow it by eye.
COMPARTMENT_COLOURS = [
    (0.90, 0.25, 0.20),         # C1 red
    (0.95, 0.65, 0.10),         # C2 amber
    (0.25, 0.70, 0.30),         # C3 green
    (0.20, 0.55, 0.90),         # C4 blue
    (0.60, 0.35, 0.80),         # C5 violet
    (0.15, 0.75, 0.75),         # C6 teal
]

# ═══════════════════════════════════════════════════════════════════════
#  BASE PLATE (fixed) + the one hole
# ═══════════════════════════════════════════════════════════════════════

PLATE_R = 0.210
PLATE_TOP_Y = 0.455             # strips rest on this
PLATE_T = 0.006
PLATE_INNER_R = 0.012           # axle bore

HOLE_R_IN = 0.050
HOLE_R_OUT = 0.190
HOLE_HALF_ANGLE = math.radians(26.0)   # inside the +-30 deg compartment

# ═══════════════════════════════════════════════════════════════════════
#  SHUTTER  (servo)  -- a sector plate under the hole, on the same axle.
#  The servo swings it 62 deg round so it sits under solid plate instead.
# ═══════════════════════════════════════════════════════════════════════

SHUTTER_R_IN = 0.0275           # bolts to the gear ring underneath it
SHUTTER_R_OUT = 0.195
SHUTTER_HALF_ANGLE = math.radians(30.0)
SHUTTER_TOP_Y = PLATE_TOP_Y - PLATE_T - 0.001     # 0.448
SHUTTER_T = 0.004
SHUTTER_CLOSED = 0.0
SHUTTER_OPEN = math.radians(62.0)
SHUTTER_SPEED = 4.0             # rad/s (an MG996R does ~5)
SHUTTER_TOL = math.radians(1.0)

# The servo turns the shutter through a gear pair: a 50-tooth ring on the
# shutter's collar (riding on the motor mount's boss) and a 20-tooth pinion
# on the servo horn. 2.5:1, so 62 deg of shutter is 155 deg of servo.
GEAR_MODULE = 0.0015
RING_TEETH = 50
PINION_TEETH = 20
RING_BORE_R = 0.0263
RING_BOTTOM_Y = 0.437
RING_TOP_Y = SHUTTER_TOP_Y - SHUTTER_T                # 0.444, blade sits on it
SERVO_R = GEAR_MODULE * (RING_TEETH + PINION_TEETH) / 2.0     # 52.5 mm
SERVO_ANGLE = math.radians(-100.0)  # outside the shutter's sweep (-30..+92)
GEAR_RATIO = RING_TEETH / float(PINION_TEETH)  # servo turns 2.5x the shutter,
                                               # the other way round

# ═══════════════════════════════════════════════════════════════════════
#  MOTOR MOUNT  -- under the plate, on the rotor axis
#
#    plate  0.449-0.455
#    boss   0.436-0.449  r 26, holds a 608 bearing for the 8 mm rotor shaft;
#                        the gear ring rides on it
#    flange 0.432-0.436  r 35, keeps the ring from dropping
#    cage   0.391-0.432  walls + motor plate; the 5->8 mm coupler sits inside
#    motor  below 0.391  NEMA 17, shaft up
# ═══════════════════════════════════════════════════════════════════════

BOSS_R = 0.026
BOSS_BOTTOM_Y = 0.436
FLANGE_R = 0.035
FLANGE_BOTTOM_Y = 0.432
MOTOR_FACE_Y = 0.391            # low enough that the motor's 24 mm shaft ends
                                # in the coupler's lower half

# ═══════════════════════════════════════════════════════════════════════
#  DISCHARGE CHUTE  -- from under the hole, down toward R3
# ═══════════════════════════════════════════════════════════════════════

CHUTE_SLOPE_DEG = 30.0
CHUTE_HALF_W = 0.084            # inside; covers the hole's +-83 mm
CHUTE_WALL_H = 0.035
CHUTE_WALL_T = 0.006            # printed side rails
CHUTE_FLOOR_T = 0.003           # a 3 mm board: one smooth piece, no joints
CHUTE_START_X = -0.174          # behind the hole's inner edge (-0.170), and
                                # 3 mm clear of the motor mount's flange
CHUTE_START_Y = 0.400           # floor top where it starts: wall tops then sit
                                # at 0.435, under the gear ring (0.437)
CHUTE_EXIT_ABOVE_RIM = 0.020    # the lip clears R3's container rim by this

# ═══════════════════════════════════════════════════════════════════════
#  R3 -- the college's mini tank AMR, carrying ONE container
#
#  ASSUMED dimensions: measure the real robot and change these. Everything
#  that depends on them (chute exit height, dock point, the R3 PROTO) is
#  derived, so one edit here moves all of it.
# ═══════════════════════════════════════════════════════════════════════

R3_LENGTH = 0.300               # along its heading
R3_WIDTH = 0.220
R3_DECK_Y = 0.115               # top of the chassis above the floor
R3_BODY_BOTTOM_Y = 0.035
R3_TRACK_W = 0.050
R3_TRACK_H = 0.070
R3_WHEEL_R = 0.035
R3_MASS = 2.5

R3_CONT_OUT = (0.120, 0.065, 0.120)   # container outer X(len), Y(h), Z(w)
R3_CONT_WALL = 0.004
R3_CONT_AHEAD = 0.070           # container centre ahead of the robot centre
R3_CONT_RIM_Y = R3_DECK_Y + R3_CONT_OUT[1]            # 0.180
R3_CONT_FLOOR_Y = R3_DECK_Y + R3_CONT_WALL            # inner floor top

R3_LIDAR_BEHIND = 0.095         # LiDAR centre behind the robot centre
R3_LIDAR_R = 0.035
R3_LIDAR_H = 0.040

# Derived: the chute ends just above the rim, the container sits just past
# the lip, and R3's centre is where that puts it.
CHUTE_EXIT_Y = R3_CONT_RIM_Y + CHUTE_EXIT_ABOVE_RIM
CHUTE_EXIT_X = CHUTE_START_X + (CHUTE_START_Y - CHUTE_EXIT_Y) / math.tan(
    math.radians(CHUTE_SLOPE_DEG))
DOCK_CONT_X = CHUTE_EXIT_X + 0.030
DOCK_CONT_Z = 0.000
DOCK_R3_X = DOCK_CONT_X + R3_CONT_AHEAD     # R3's centre when docked
DOCK_R3_Z = 0.000
DOCK_R3_YAW = math.pi           # nose-in: R3 faces R2 (station -X)

# How far off the dock pose R3 may be before R2 refuses to discharge.
# The container is 112 mm inside; strips are laid 16 mm either side of its
# centre line, so 25 mm of error still lands every strip inside.
DOCK_POS_TOL = 0.025
DOCK_YAW_TOL = math.radians(6.0)

# ═══════════════════════════════════════════════════════════════════════
#  FRAME (legs, funnel posts, motor boxes) -- visual and R3's no-go zone
# ═══════════════════════════════════════════════════════════════════════

LEG_R = 0.235                   # from the rotor axis, outside plate and shutter
LEG_ANGLES = [math.radians(a) for a in (45.0, -45.0, 135.0, -135.0)]
LEG_SIZE = 0.025                # 25 x 25 mm wooden battens
FLOOR_BOARD_T = 0.012           # plywood base the feet are screwed to
FLOOR_BOARD_X = (-0.430, -0.010)   # its back and front edges: 13 mm in
                                # front of the front feet, 35 mm short of
                                # R1's rack
FLOOR_BOARD_HALF_W = 0.200
FRONT_LEG_TOP_Y = PLATE_TOP_Y - PLATE_T          # 0.449, under the plate
REAR_LEG_TOP_Y = 0.566          # rear legs go on up to carry the funnel
FUNNEL_ARM_Y = 0.551            # funnel arms' centre height
STEPPER_BOX = (0.042, 0.040, 0.042)
SERVO_BOX = (0.0407, 0.037, 0.0197)   # MG996R body L x H x W

# ═══════════════════════════════════════════════════════════════════════
#  STRIP HANDLING (supervisor-owned from capture to hand-over)
# ═══════════════════════════════════════════════════════════════════════

NECK_HOLD_Y = 0.516             # where a strip waits if the rotor is busy
FUNNEL_SPEED = 0.60             # m/s, capture -> neck   (a free fall is ~1)
DROP_SPEED = 0.45               # m/s, neck -> compartment floor
CHUTE_SPEED = 0.50              # m/s, down the discharge chute
FALL_SPEED = 0.60               # m/s, off the lip into the container
STACK_GAP = 0.001               # between stacked strips
MAX_STACK_H = ROTOR_TOP_Y - PLATE_TOP_Y - 0.004   # what a compartment holds
DISCHARGE_STAGGER = 0.20        # s between strips leaving one compartment
NECK_WAIT_WARN = 5.0            # s at the neck before R2 complains

# ═══════════════════════════════════════════════════════════════════════
#  DEVICE NAMES (must match the generated PROTO)
# ═══════════════════════════════════════════════════════════════════════

MOTOR_ROTOR = "carousel_motor"
SENSOR_ROTOR = "carousel_sensor"
MOTOR_SHUTTER = "shutter_servo"
SENSOR_SHUTTER = "shutter_sensor"
MOTOR_PINION = "shutter_pinion"     # turns the drawn pinion with the shutter
                                    # (a picture only: the shutter joint is
                                    # what the controller reads)

# DEF names the controller looks for in the scene
STRIP_PREFIX = "STRIP_"
R3_DEF = "R3_DELIVERY"
LEVEL3_CONTAINER_DEF = "DOCK_TEST_CONTAINER"
CONTROL_PERIOD_MS = 8           # the world's basicTimeStep


# ═══════════════════════════════════════════════════════════════════════
#  GEOMETRY STAMP -- ties the printed parts' meshes to these numbers
# ═══════════════════════════════════════════════════════════════════════

def geometry_stamp():
    """Short hash of every number that shapes the machine (not speeds,
    tolerances or device names). tools/r2_print/build.py stamps the meshes
    it exports with it, and tools/gen_r2_carousel.py only draws R2 with
    meshes whose stamp matches the config it is building from -- so the
    simulation can never show a machine these numbers no longer describe."""
    import hashlib
    skip = ("SPEED", "_TOL", "SETTLE", "WARN", "STAGGER", "PERIOD", "MASS",
            "CAPTURE", "NECK_HOLD", "DOCK_POS", "DOCK_YAW")
    items = []
    for k, v in sorted(globals().items()):
        if not k.isupper() or any(s in k for s in skip):
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float, tuple, list)):
            continue
        vals = v if isinstance(v, (tuple, list)) else (v,)
        if not all(isinstance(x, (int, float)) for x in vals):
            continue
        items.append("%s=%s" % (k, ",".join("%.6g" % x for x in vals)))
    return hashlib.sha1(";".join(items).encode()).hexdigest()[:12]
