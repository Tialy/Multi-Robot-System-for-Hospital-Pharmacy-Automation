"""
config.py — every tunable constant for the PharmaBot navigation stack.
=======================================================================

WHY THIS FILE EXISTS
--------------------
In `fused_controller.py` the constants were mixed in with the code. That is fine
for one robot on one platform. It stops being fine the moment you have a
simulated SkidBot and a real Raspberry Pi robot, because they need *different
numbers* for the *same* logic (different wheel radius, different LiDAR, different
safe speeds).

Rule from here on:  logic lives in .py modules, numbers live in config.py.

FEATURE FLAGS
-------------
The `FIX_*` flags at the bottom are all False right now. That is deliberate.

Phase 1 is a *pure refactor*: the code is reorganised but must behave EXACTLY
like the original. If we reorganise and fix bugs at the same time and the robot
misbehaves, we cannot tell which change caused it. That is the single most
common way student refactors go wrong.

Phase 2 flips these flags one at a time, and you observe the effect of each.
"""

import math

# ═══════════════════════════════════════════════════════════════════════
#  OCCUPANCY GRID
# ═══════════════════════════════════════════════════════════════════════

GRID_RES = 0.05          # m per cell
GRID_W_M = 60.0
GRID_H_M = 50.0
COLS = int(GRID_W_M / GRID_RES)   # 1200
ROWS = int(GRID_H_M / GRID_RES)   # 1000
ORI_COL = COLS // 2
ORI_ROW = ROWS // 2

# Log-odds occupancy update
L_OCC = 0.85
L_FREE = -0.40
L_MIN = -2.0
L_MAX = 3.5
L_THRESH = 0.5

# How far to trace rays when building the map.
# The original traced to the LiDAR max range (12 m). Profiling showed this loop
# is 87% of the entire control loop.
MAP_MAX_RAY = 12.0

# Phase 3: cap for the vectorised mapper. Shorter is not just cheaper, it is
# BETTER: a 12 m ray projects your accumulated odometry error 12 m away from the
# robot, which is precisely where you least want it. Nearby cells get seen again
# and again as you drive; distant ones are written once, wrongly, and stay.
MAP_MAX_RAY_FAST = 6.0

# Free-space evidence: once per RAY (False, matches the original) or once per
# CELL per SCAN (True, more principled -- removes the range bias where nearby
# cells gain confidence ~30x faster purely because more beams cross them).
# Leave False until you retune L_OCC/L_FREE for it; see nav_core.
MAP_FREE_PER_SCAN = False

# ═══════════════════════════════════════════════════════════════════════
#  PLANNER
# ═══════════════════════════════════════════════════════════════════════

INFLATE_R = 4            # cells (~20 cm) — obstacle inflation radius
PATH_TOL = 0.15          # m — "goal reached"
FINAL_APPROACH_DIST = 1.0  # m — switch from RL to direct drive
WP_SPACING = 40          # cells ahead for next_wp      (40 * 0.05 = 2.0 m)
LOOKAHEAD_IDX = 60       # cells ahead for lookahead_wp (60 * 0.05 = 3.0 m)
GOAL_SEARCH_RADIUS = 30  # cells — how far to look for a passable cell near goal
START_SEARCH_RADIUS = 12 # cells (0.60 m) — same rescue, for the ROBOT'S cell.
                         # Smaller than the goal radius on purpose: if the robot
                         # is more than 60 cm inside inflated space it is not
                         # "slightly off", it is somewhere it should never have
                         # got to, and a fault is the honest answer.

# Bounds so a hopeless search cannot freeze the robot (Phase 3 uses these).
ASTAR_MAX_EXPANSIONS = 0   # 0 = unlimited (original behaviour)
ASTAR_TIME_LIMIT = 0.0     # s, 0 = unlimited (original behaviour)

# ═══════════════════════════════════════════════════════════════════════
#  REACTIVE AVOIDANCE
# ═══════════════════════════════════════════════════════════════════════

AVOID_DIST = 0.25        # m -- ENTER avoidance at this range
AVOID_RELEASE_DIST = 0.33  # m -- LEAVE avoidance only beyond this range
#
# A Schmitt trigger, and it is not optional. SkidBot's LiDAR has `noise 0.01`,
# so an obstacle parked near 0.25 m crosses a bare threshold on sensor noise
# alone. Measured with the robot held perfectly still at 25 cm: 208 hit/no-hit
# flips in 400 ticks, longest clear run 6 ticks.
#
# Leaving AVOIDING needs AVOID_CLEAR_TIME of CONTINUOUS no-hit = 18 ticks. Six
# is not eighteen, so the mode never released and the robot sat there printing
# "[Nav] obstacle clearing" forever while a perfectly good A* path went unused.
AVOID_CONE = math.radians(50)
AVOID_CLEAR_TIME = 0.6   # s
AVOID_MAX_TIME = 6.0     # s -- hard bound on how long AVOIDING may last
ESCAPE_TIME = 0.8        # s -- legacy single-phase escape

# The legacy escape reverses at AVOID_LIN_SPD*0.5 = 0.05 m/s for 0.8 s. That is
# FOUR CENTIMETRES, while simultaneously turning. The robot is 25 cm long, so
# the manoeuvre cannot free it from anywhere -- and turning while reversing
# inside a narrow slot wedges it diagonally instead of backing it out.
#
# The replacement is two phases: reverse STRAIGHT far enough to clear the
# robot's own footprint, and only then turn.
ESCAPE_LIN_SPD = 0.12      # m/s
ESCAPE_BACK_TIME = 2.5     # s  -> 0.30 m, longer than the 0.25 m chassis
ESCAPE_TURN_TIME = 0.8     # s
STUCK_TIME = 2.5         # s
STUCK_DIST = 0.03        # m

AVOID_LIN_SPD = 0.10     # m/s
AVOID_ANG_SPD = 1.0      # rad/s

# ═══════════════════════════════════════════════════════════════════════
#  SAFETY LAYER
# ═══════════════════════════════════════════════════════════════════════
#
# LEGACY VALUES (FIX_SAFETY_DISTANCES = False). Both are BELOW the LiDAR's
# minimum range of 0.12 m, and Webots returns infinity for anything closer.
# The hard stop was unreachable: it has never fired, anywhere, ever.

SAFETY_STOP_DIST = 0.06      # m  -- dead code, kept for A/B comparison
SAFETY_SLOW_DIST = 0.15      # m
SAFETY_FRONT_CONE = math.radians(30)
SAFETY_MIN_FACTOR = 0.3

# ── FIXED VALUES (FIX_SAFETY_DISTANCES = True) ────────────────────────
#
# Sizing argument, from SkidBot.proto:
#   chassis      0.25 m long x 0.18 m wide
#   with wheels  ~0.25 m wide  (track 0.22 + wheel thickness 0.03)
#   inscribed radius  0.125 m
#   circumscribed     0.177 m
#   LiDAR minRange    0.12 m   <-- smaller than the robot's own inscribed radius
#
# So the scanner cannot see past the robot's own skin. Two consequences:
#
#  1. The near field is UNOBSERVABLE. No threshold fixes that; it needs a
#     bumper. See PHASE2_GUIDE.md.
#
#  2. An OMNIDIRECTIONAL stop threshold is the wrong shape. The original took
#     min() over all 360 rays. Raise that above the sensor floor and the robot
#     freezes every time it passes a wall within 20 cm -- i.e. in every doorway.
#     A differential robot only moves along its heading, so a wall beside it is
#     not on the collision path.
#
# Therefore the fixed safety layer is DIRECTION-AWARE:
#     driving forward -> check the cone around +heading
#     reversing       -> check the cone around -heading
#     spinning        -> check all round, because spinning sweeps the whole
#                        footprint (circumscribed radius + margin)

SAFETY_TRAVEL_CONE = math.radians(35)   # half-angle around direction of travel
SAFETY_STOP_TRAVEL = 0.30    # m -- hard stop ahead (0.175 m clear of the body)
SAFETY_SLOW_TRAVEL = 0.60    # m -- begin slowing
SAFETY_STOP_SPIN = 0.22      # m -- circumscribed radius 0.177 + 4 cm margin
ROBOT_RADIUS = 0.177         # m -- circumscribed

# ═══════════════════════════════════════════════════════════════════════
#  RL POLICY
# ═══════════════════════════════════════════════════════════════════════

RL_MODEL_PATH = "skidbot_best.pth"
RL_STATE_DIM = 11
RL_ACTION_DIM = 7
RL_NORM_DIST = 2.0       # must match NORM_DIST in the training env.py

# (left_fraction, right_fraction) of max wheel speed, per discrete action.
ACTION_TABLE = [
    ( 1.0,  1.0),   # 0: forward fast
    ( 0.5,  0.5),   # 1: forward slow
    (-0.5, -0.5),   # 2: reverse
    (-1.0,  1.0),   # 3: spin left
    ( 1.0, -1.0),   # 4: spin right
    ( 0.0,  0.5),   # 5: gentle curve left
    ( 0.5,  0.0),   # 6: gentle curve right
]

# (v_norm, omega_norm) fed back into the RL state vector.
#
# DO NOT "FIX" THE SIGNS HERE. Action 3 is a left spin, which is physically a
# POSITIVE (counter-clockwise) omega, yet this table records -1.0. That is
# backwards relative to the rest of the world -- but training/env.py used this
# exact table, so the network learned this convention. Changing it would
# silently invalidate skidbot_best.pth.
ACTION_KINEMATICS = [
    ( 1.0,  0.0),
    ( 0.5,  0.0),
    (-0.5,  0.0),
    ( 0.0, -1.0),
    ( 0.0,  1.0),
    ( 0.25, -0.5),
    ( 0.25,  0.5),
]

VEL_SMOOTHING = 0.7      # vel_norm = 0.7*old + 0.3*new

# ═══════════════════════════════════════════════════════════════════════
#  TELEMETRY (visualiser link)
# ═══════════════════════════════════════════════════════════════════════

VIS_HOST = '127.0.0.1'
MAP_PORT = 54321
CMD_PORT = 54322
SEND_IV = 1.00           # s between map broadcasts
#
# Was 0.20. Measured: one frame is the whole 1 200 000-cell grid = 1.21 MB, so
# 0.20 s meant 6.0 MB/s = 48 Mbit/s sustained over the Pi's Wi-Fi, plus 25.6 ms
# of serialisation per frame (~90 ms on a Pi) INSIDE the control loop.
# You do not need 5 Hz map updates on a laptop screen.
SEND_COMPRESS = True     # zlib the grid; it is 3-valued so it packs very well

# ═══════════════════════════════════════════════════════════════════════
#  TELEOP
# ═══════════════════════════════════════════════════════════════════════

MANUAL_SPEED_FRAC = 0.4  # fraction of max wheel speed in MANUAL mode
MANUAL_TURN_FRAC = 0.5   # extra scaling when spinning

# ═══════════════════════════════════════════════════════════════════════
#  FEATURE FLAGS  --  all False = original behaviour, bugs included
# ═══════════════════════════════════════════════════════════════════════

# §1.4  Guarantee exactly one motor command per control iteration.
#       Without this, MODE == 'AUTO' with an empty path issues NO command and
#       the wheels keep spinning at their last value.
FIX_ALWAYS_COMMAND_MOTORS = True

# §NEW  vel_to_wheels() has its left/right terms swapped. Obstacle on the left
#       makes the robot steer INTO it. (Found while writing robot_io.py.)
FIX_ANGULAR_SIGN = True

# §1.3  Raise safety distances above the sensor's minimum range, and treat
#       unmeasurable rays in the front cone as "possibly very close".
FIX_SAFETY_DISTANCES = True

# §2.1  Replace per-cell np.clip() with a plain Python clamp. 7x faster.
FIX_SCALAR_CLIP = True

# §2.2  Replace the per-ray Bresenham Python loop with a vectorised windowed
#       update. Measured 0.7 ms vs 107 ms on the full hospital grid.
FIX_VECTORISED_MAPPING = True

# §3.2  The RL policy sees d1 and d2 pinned at 1.0, a value it never saw during
#       training. Rescale the waypoint lookahead to match the training range.
#
#       MEASURED, 19 Aug, against the real exported policy in the headless rig
#       (ab_rl_scaling.py). Same world, same goal, only this flag changed:
#
#           OFF  ->  max cross-track 15.6 m, goal NEVER reached
#           ON   ->  max cross-track  2.5 cm, goal reached
#
#       With the flag off the network's argmax is action 4 (spin right) for the
#       constant input d1=d2=1.0, so the robot simply turns and keeps turning.
#       This is no longer a theoretical audit finding; it is the reason AUTO
#       mode does not work. Turned ON.
FIX_RL_STATE_SCALING = True

# §NEW  A* refuses to plan when the ROBOT'S own cell is inside inflated space,
#       because only the goal ever had a rescue spiral. Reachable at 18 cm from
#       a wall -- closer than INFLATE_R (0.20 m) but further than the robot's
#       own radius (0.177 m), so the robot is not even touching anything.
#       Symptom: the robot stops dead and cannot move, forever.
FIX_ASTAR_BLOCKED_START = True

# §NEW  reactive_avoid() used a bare `ranges < AVOID_DIST` threshold against a
#       LiDAR with 1 cm of noise, so `hit` chattered and AVOIDING could never
#       release. Adds hysteresis: enter at AVOID_DIST, leave at
#       AVOID_RELEASE_DIST.
FIX_AVOID_HYSTERESIS = True

# §NEW  Two independent bounds on being stuck in AVOIDING:
#         - stuck detection now runs in AVOIDING, not only in AUTO. It was
#           gated on `self.mode == 'AUTO'`, so the one watchdog that could have
#           noticed the lock was switched off in precisely the mode that locks.
#         - AVOIDING is capped at AVOID_MAX_TIME, then forced into an escape.
FIX_AVOID_TIMEOUT = True

# §NEW  Two-phase escape: straight reverse clear of the robot's own length,
#       then turn. The old one-phase escape moved the robot 4 cm.
FIX_ESCAPE_REVERSE = True

# §NEW  Extract yaw by rotating the robot's own +X axis into the world, rather
#       than by reading the sign of the rotation AXIS. The legacy form,
#           yaw = rot[3] if rot[1] > 0 else -rot[3]
#       assumes the axis is essentially +/-Y. In hospital_fast.wbt the robot
#       sat at axis (0.00056, 1.1e-07, -0.99999): rot[1] was 1e-07, so a
#       whisker of numerical noise inverts the reported heading. Harmless while
#       the robot is perfectly flat; a skid-steer on real wheels is not.
FIX_YAW_FROM_FORWARD = True
