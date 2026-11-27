"""
R1 configuration - the single source of truth.

Everything downstream reads from here:
  tools/generate_world.py  -> builds worlds/r1_pharmacy.wbt from these numbers
  r1_controller.py         -> uses the same numbers for kinematics + hand-eye
  inventory.py             -> seeds the bin map from BINS
  tests/                   -> checks world and controller agree

Change a dimension HERE and re-run tools/generate_world.py.
Lengths in metres, angles in radians. Webots ENU coordinates: Z is up.


Layout
------
A four-tier vertical rack, modelled on the reference photos of the hospital
pharmacy: open-fronted plastic bins in rows, one row per shelf.

Each tier carries its OWN rail-mounted picking arm, so four arms work in
parallel on different prescriptions.  An arm can only reach the bins on its own
shelf, which is what makes task allocation a real problem rather than a queue.

The bins are open at the top and the front, with a low lip across the front so
strips cannot slide out.  Because the top is open, the arm lowers its gripper
straight down into the bin, and the camera looks straight down at a single known
plane - the bin floor.  That keeps the pixel-to-world mapping exact, with no
depth ambiguity, exactly as in a flat shelf.


Two coordinate frames
---------------------
World frame
    +X along the rack (the rail axis).  The drop chute is at the +X end.
    +Y into the rack (front of a bin is -Y, back is +Y).
    +Z up.

Arm-local frame
    Each arm's Robot node sits at world (0, 0, TIER_Z[k]), so the shelf board
    it works over is at local z = 0 for every tier.  All the height constants
    below are LOCAL, which means one arm's kinematics is every arm's
    kinematics - the tier index only picks which bins it can reach.
"""

import math

# ---------------------------------------------------------------------------
# Rack
# ---------------------------------------------------------------------------
N_TIERS = 4
TIER_PITCH = 0.42
TIER_Z = [0.28 + TIER_PITCH * k for k in range(N_TIERS)]   # world Z of each shelf top

SHELF_T = 0.018                   # shelf board thickness
SHELF_SIZE = (1.24, 0.46)         # X, Y of a shelf board
SHELF_CENTER = (0.05, 0.02)
UPRIGHT = 0.030                   # square section of the rack uprights
RACK_TOP = TIER_Z[-1] + TIER_PITCH

# ---------------------------------------------------------------------------
# Bins: 6 per tier, 24 in total.  Open top, open front, low front lip.
# ---------------------------------------------------------------------------
BIN_COLS_X = [-0.3625 + 0.145 * c for c in range(6)]
BIN_Y = 0.02                      # bin centre line, in depth
BIN_OUTER = (0.130, 0.200)        # X width, Y depth
BIN_WALL = 0.004
BIN_BACK_H = 0.075                # tall back wall
BIN_SIDE_H = 0.075                # side walls
BIN_LIP_H = 0.018                 # low front lip - stops strips sliding out
BIN_FLOOR_T = 0.004
BIN_INNER = (BIN_OUTER[0] - 2 * BIN_WALL, BIN_OUTER[1] - 2 * BIN_WALL)
BIN_FLOOR_Z = BIN_FLOOR_T         # local Z of the surface strips rest on

# The bin body is the saturated blue of the real pharmacy bins, but the floor
# gets a pale neutral liner.  That is not decoration: a strongly coloured floor
# is indistinguishable from a strongly coloured strip under colour segmentation,
# and a bin whose whole floor segments as one blob is exactly what broke the
# first run of this rack.  Real bins get anti-static liners for the same
# practical reason - contrast against what is in them.
BIN_BLUE = (0.09, 0.24, 0.72)
BIN_BLUE_DARK = (0.06, 0.17, 0.55)
BIN_LINER = (0.82, 0.83, 0.80)

# ---------------------------------------------------------------------------
# Drop chute and staging tray (the R1 -> R2 handover)
# ---------------------------------------------------------------------------
# Every arm carries its strip to the +X end of its own rail and releases it into
# a shared vertical chute, which delivers to one tray at the bottom.  This is
# the "guided funnel mechanism into R2" from the project's own pipeline.
CHUTE_X = 0.545
CHUTE_Y = 0.02
CHUTE_INNER = (0.170, 0.210)
CHUTE_WALL = 0.012

TRAY_FLOOR_Z = 0.620               # world Z - the tray sits at the foot of the chute
TRAY_INNER = (0.165, 0.205)
TRAY_WALL = 0.006
TRAY_WALL_H = 0.070

CHUTE_SPEED = 1.1                 # m/s of the guided descent down the chute

# ---------------------------------------------------------------------------
# Articulated arm - LOCAL to each tier's shelf board (local z = 0)
# ---------------------------------------------------------------------------
# rail -> shoulder pitch -> upper arm -> elbow pitch -> forearm
#      -> wrist pitch -> tool roll -> two-finger gripper
#
# All three pitch axes are parallel (+X), so the arm works in one vertical Y-Z
# plane and the rail slides that plane along the rack.  Four actuated degrees of
# freedom for a four-degree-of-freedom task, which is what makes the inverse
# kinematics closed-form and singularity-free inside the shelf.
RAIL_Z = 0.360                    # rail height above its own shelf board
SHOULDER_Y = -0.150               # shoulder sits at the front lip of the shelf
SHOULDER_Z = 0.320
LINK1 = 0.210                     # upper arm
LINK2 = 0.210                     # forearm
TOOL_LEN = 0.100                  # wrist frame to the fingertip plane

RAIL_RANGE = (-0.500, 0.620)
Q1_RANGE = (-2.80, 2.80)          # shoulder pitch
Q2_RANGE = (-2.80, 2.80)          # elbow pitch
Q3_RANGE = (-2.80, 2.80)          # wrist pitch
Q4_RANGE = (-1.60, 1.60)          # tool roll

# Fingertip heights, arm-local.  The controller works in these terms and the
# kinematics turns them into joint angles.
FLOOR_CLEARANCE = 0.0015
Z_GRASP = BIN_FLOOR_Z + FLOOR_CLEARANCE      # fingertips just off the bin floor
Z_SCAN = 0.110                    # camera height for a bin scan - clears the back wall
Z_TRAVEL = 0.130                  # transit height between bins
Z_APPROACH = 0.045                # slow down before the final descent
Z_RELEASE = 0.130                 # height at which a strip enters the chute


def fingertip_z(z):
    """Identity - kept so call sites read the same as they did on the gantry."""
    return z


# Backwards-compatible aliases: X and Y still mean the rail axis and the shelf
# depth, so the controller's move_xy / move_z calls are unchanged.
X_RANGE = RAIL_RANGE
Y_RANGE = (-0.090, 0.140)
Z_RANGE = (Z_GRASP - 0.002, 0.180)

FINGER_LEN = 0.048
FINGER_THICK = 0.006
FINGER_WIDTH = 0.028
FINGER_HOME_X = 0.020
FINGER_RANGE = (-0.010, 0.020)    # joint value p; gap = 0.034 + 2p
WRIST_RANGE = Q4_RANGE

MAX_LIN_VEL = 0.45
MAX_ROT_VEL = 2.2
MAX_FINGER_VEL = 0.10

GRIP_CLEARANCE = 0.020
GRIP_SQUEEZE = 0.001


def finger_position(gap):
    """Joint value for each finger that produces `gap` metres between the tips."""
    p = (gap - (2 * FINGER_HOME_X - FINGER_THICK)) / 2.0
    return max(FINGER_RANGE[0], min(FINGER_RANGE[1], p))


def gap_from_position(p):
    return (2 * FINGER_HOME_X - FINGER_THICK) + 2 * p


GRIP_OPEN_P = FINGER_RANGE[1]

# ---------------------------------------------------------------------------
# Camera - rigidly mounted on the Y carriage, looking straight down
# ---------------------------------------------------------------------------
# Offset along X so the vertical guide rods stay outside the frame: the image's
# half-extent along world X is 0.099 m and the rods are 0.015 m wide, so 0.13 m
# clears them.
CAM_OFFSET = (0.130, 0.0)
CAM_MOUNT = (0.130, -0.055, 0.0)  # in the wrist frame: +X across, -Y is "up"
CAM_Z = Z_SCAN + TOOL_LEN + 0.055 # local camera height while scanning
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FOV = 1.00                    # horizontal field of view, radians

# Image axis -> world axis mapping for a camera whose optical axis is -Z.
# Webots cameras look along their local +X, so `rotation 0 1 0 1.5708` points
# one down; that makes image-up = world +X and image-right = world -Y.  These
# two constants are the ONLY place the convention is encoded - run the
# calibrate_hand_eye controller if a build renders mirrored, and flip the signs.
U_AXIS_WORLD = (0.0, -1.0)
V_AXIS_WORLD = (-1.0, 0.0)


def focal_px():
    return (CAM_WIDTH / 2.0) / math.tan(CAM_FOV / 2.0)


def metres_per_pixel(depth):
    return depth / focal_px()


# ---------------------------------------------------------------------------
# Medicine catalogue.  size = (length, width, thickness) in metres.
# ---------------------------------------------------------------------------
MEDICINES = {
    "MED-101": dict(name="Paracetamol 500mg",  size=(0.080, 0.026, 0.008), colour=(0.10, 0.35, 0.90)),
    "MED-102": dict(name="Amoxicillin 250mg",  size=(0.070, 0.030, 0.008), colour=(0.10, 0.70, 0.25)),
    "MED-103": dict(name="Cetirizine 10mg",    size=(0.055, 0.024, 0.007), colour=(0.95, 0.70, 0.05)),
    "MED-104": dict(name="Metformin 500mg",    size=(0.090, 0.032, 0.009), colour=(0.85, 0.15, 0.20)),
    "MED-105": dict(name="Atorvastatin 20mg",  size=(0.065, 0.028, 0.008), colour=(0.55, 0.20, 0.75)),
    "MED-106": dict(name="Ibuprofen 400mg",    size=(0.075, 0.030, 0.008), colour=(0.05, 0.75, 0.80)),
}
MEDICINE_IDS = list(MEDICINES)


def strip_rest_z(medicine_id):
    """Local Z of a strip's centre when it lies flat on a bin floor."""
    return BIN_FLOOR_Z + MEDICINES[medicine_id]["size"][2] / 2.0


# ---------------------------------------------------------------------------
# Bin map.  Every tier stocks all six medicines, one bin each, so any arm can
# serve any prescription - which is what makes the four arms genuinely parallel
# rather than four queues that block on each other.
# ---------------------------------------------------------------------------
def _build_bins():
    bins = {}
    for tier in range(N_TIERS):
        for col, x in enumerate(BIN_COLS_X):
            bins["T%dB%d" % (tier + 1, col + 1)] = dict(
                x=round(x, 4), y=BIN_Y, tier=tier, col=col,
                medicine_id=MEDICINE_IDS[col % len(MEDICINE_IDS)],
            )
    return bins


BINS = _build_bins()
STRIPS_PER_BIN = 2


def bins_on_tier(tier):
    return {k: v for k, v in BINS.items() if v["tier"] == tier}


# ---------------------------------------------------------------------------
# Webots naming.  One Robot node per tier, all running the same controller;
# each works out which tier it is from its own name.
# ---------------------------------------------------------------------------
def arm_name(tier):
    return "R1_T%d" % (tier + 1)


def tier_from_name(name):
    try:
        return int(str(name).rsplit("T", 1)[1]) - 1
    except (IndexError, ValueError):
        return 0


DEVICES = dict(
    rail_motor="rail_motor", rail_sensor="rail_sensor",
    q1_motor="shoulder_motor", q1_sensor="shoulder_sensor",
    q2_motor="elbow_motor", q2_sensor="elbow_sensor",
    q3_motor="wrist_pitch_motor", q3_sensor="wrist_pitch_sensor",
    q4_motor="tool_roll_motor", q4_sensor="tool_roll_sensor",
    finger_left="finger_left_motor", finger_right="finger_right_motor",
    finger_sensor="finger_left_sensor",
    camera="camera",
)
JOINT_RANGES = [RAIL_RANGE, Q1_RANGE, Q2_RANGE, Q3_RANGE, Q4_RANGE]

CONTROLLER_NAME = "r1_controller"
BASIC_TIME_STEP = 8

# ---------------------------------------------------------------------------
# Vision tuning
# ---------------------------------------------------------------------------
BG_DIST_MIN = 30                  # CIE Lab distance from the bin floor colour
MAX_BLOB_ROI_FRAC = 0.33          # a blob bigger than this is the bin, not a strip
SAT_MIN = 70                      # fallback absolute gate
VAL_MIN = 55
MIN_BLOB_PX = 400
ROI_MARGIN = 0.004
DETECT_RETRIES = 3


# ── Appended by tools/build_merged.py for the integrated pipeline ──────
ACTIVE_TIERS = (2, 3)
COORDINATOR_TIER = min(ACTIVE_TIERS)


def tier_is_active(tier):
    return tier in ACTIVE_TIERS


# A tier can only use the chute if it releases ABOVE the chute floor.
for _t in ACTIVE_TIERS:
    _release = TIER_Z[_t] + Z_RELEASE
    if _release <= TRAY_FLOOR_Z:
        raise RuntimeError(
            "tier %d releases at %.3f m but the chute floor is %.3f m — it "
            "cannot deliver. Lower TRAY_FLOOR_Z or drop this tier from "
            "ACTIVE_TIERS." % (_t, _release, TRAY_FLOOR_Z))
