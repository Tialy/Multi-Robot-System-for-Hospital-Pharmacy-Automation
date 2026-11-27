"""
config.py -- the numbers, with the relationships between them enforced.
========================================================================

The previous version of this project kept three independent ideas of "how
close may the robot get to an obstacle" -- planner inflation, the safety stop
distance, and the goal tolerance -- set in three different phases by three
different arguments, and never compared. They drifted apart, and the planner
started routing paths the safety layer was obliged to refuse.

So the clearance numbers here are DERIVED from one measurement (the robot's
circumscribed radius), and `check()` fails loudly if anyone breaks the
relationships. Call it at startup; it costs nothing.
"""

import math

# ═══════════════════════════════════════════════════════════════════════
#  The robot
# ═══════════════════════════════════════════════════════════════════════
#
# From SkidBot.proto: chassis 0.25 x 0.18 m, wheels radius 0.04, track 0.22.
#   inscribed  radius = 0.125 m   (half the width including wheels)
#   circumscribed     = 0.177 m   (half the diagonal)

ROBOT_RADIUS = 0.177          # m, circumscribed
WHEEL_RADIUS = 0.040          # m, nominal -- calibration measures the real one
TRACK_WIDTH = 0.220           # m, nominal
MAX_WHEEL_SPEED = 15.0        # rad/s
MAX_SPEED = MAX_WHEEL_SPEED * WHEEL_RADIUS      # 0.60 m/s

CONTROL_PERIOD = 0.032        # s

# ═══════════════════════════════════════════════════════════════════════
#  Clearances -- all derived from ROBOT_RADIUS
# ═══════════════════════════════════════════════════════════════════════

SAFETY_MARGIN = 0.060         # m of air the robot insists on keeping
SAFETY_STOP = ROBOT_RADIUS + SAFETY_MARGIN          # 0.237
SAFETY_SLOW = SAFETY_STOP + 0.300                   # 0.537
SAFETY_STOP_SPIN = ROBOT_RADIUS + 0.030             # 0.207
SAFETY_CONE = math.radians(35)
SAFETY_MIN_FACTOR = 0.30

# Reactive avoidance sits INSIDE the planner's clearance but OUTSIDE the hard
# stop, so it has room to act before the gate takes the wheels away.
AVOID_DIST = SAFETY_STOP + 0.030                    # 0.267  enter
AVOID_RELEASE = AVOID_DIST + 0.080                  # 0.347  leave (hysteresis)
AVOID_CONE = math.radians(50)
AVOID_OMEGA = 0.9             # rad/s
AVOID_CLEAR_TIME = 0.5        # s of continuous clear before resuming
AVOID_MAX_TIME = 6.0          # s hard cap, then escape

GRID_RES = 0.05

# ── Grid extent, sized from the world rather than guessed ─────────────
#
# The hospital Floor is 67 x 50 m centred at world (-18, -8):
#
#     Floor { translation -18 0 -8   size 67 50 }
#
# The old 60 x 50 m grid centred on the world origin covered x -30..+30, so it
# missed 21.5 m of ward outright. A goal out there does not fail loudly — the
# planner clamps it to the map edge and the robot drives confidently to the
# wrong place.
#
# So the extent is derived from the floor, with margin, and check() asserts the
# floor corners actually fit. Change FLOOR_* if the world changes and the grid
# follows.

FLOOR_CENTRE_WORLD = (-18.0, -8.0)      # Webots world (x, z)
FLOOR_SIZE = (67.0, 50.0)               # metres, (along x, along z)
GRID_MARGIN = 2.5                       # m of slack on every side

GRID_W_M = FLOOR_SIZE[0] + 2 * GRID_MARGIN     # 72.0
GRID_H_M = FLOOR_SIZE[1] + 2 * GRID_MARGIN     # 55.0
COLS = int(GRID_W_M / GRID_RES)                # 1440
ROWS = int(GRID_H_M / GRID_RES)                # 1100

# The planner must keep MORE room than the safety layer demands, or it will
# hand the gate a path the gate refuses to drive.
INFLATE_R = int(math.ceil((SAFETY_STOP + 0.030) / GRID_RES))   # 6 cells, 0.30 m
GOAL_SEARCH_R = 30            # cells
START_SEARCH_R = 12           # cells -- see nav.Planner, blocked-start rescue

PATH_TOL = 0.15               # m, "arrived"
FINAL_APPROACH = 0.80         # m, hand over from the policy to pure pursuit

# ═══════════════════════════════════════════════════════════════════════
#  Mapping
# ═══════════════════════════════════════════════════════════════════════

L_OCC, L_FREE = 0.85, -0.40
L_MIN, L_MAX, L_THRESH = -2.0, 3.5, 0.5
MAP_MAX_RAY = 6.0
#
# 6 m rather than the sensor's 12 m. A long ray projects accumulated odometry
# error far from the robot, which is exactly where it never gets corrected:
# near cells are re-observed constantly, distant ones are written once,
# wrongly, and stay.

# ═══════════════════════════════════════════════════════════════════════
#  Control
# ═══════════════════════════════════════════════════════════════════════

TURN_IN_PLACE = math.radians(35)   # beyond this heading error, stop and turn
TURN_OMEGA = 1.2                   # rad/s
HEADING_GAIN = 1.6                 # rad/s per rad of heading error
CRUISE_SPEED = 0.35                # m/s

STUCK_TIME = 2.5
STUCK_DIST = 0.03
ESCAPE_BACK_TIME = 2.6             # s -- 0.31 m at ESCAPE_SPEED, clear of the
                                   #      0.25 m chassis. The old escape moved
                                   #      4 cm and could not free the robot
                                   #      from anywhere.
ESCAPE_TURN_TIME = 0.9
ESCAPE_SPEED = 0.12

# ═══════════════════════════════════════════════════════════════════════
#  RL policy
# ═══════════════════════════════════════════════════════════════════════

RL_ENABLED = True
RL_MODEL = "skidbot_policy.npz"
RL_STATE_DIM, RL_ACTION_DIM = 11, 7
RL_NORM_DIST = 2.0

# Waypoint geometry, in METRES. Training put the next waypoint at most ~1 m
# away in a 2 x 2 m arena, so d1 lived in roughly [0, 0.53]. Asking for a
# waypoint 2 m ahead and then clipping gave the network a constant 1.0 on two
# of its eleven inputs -- a value it had never seen -- and its argmax became a
# fixed "spin right". Measured: 15.6 m of cross-track error, goal never
# reached. These distances keep the inputs inside the training range.
RL_WP_DIST = 0.50
RL_LOOK_DIST = 1.00
RL_CLIP_DISTANCES = False

ACTION_TABLE = [
    (1.0, 1.0), (0.5, 0.5), (-0.5, -0.5),
    (-1.0, 1.0), (1.0, -1.0), (0.0, 0.5), (0.5, 0.0),
]
# (v_norm, omega_norm) fed back into the state vector. Action 3 is a left spin,
# physically a POSITIVE omega, yet this records -1.0. That is backwards -- and
# it is exactly what env.py used in training, so the network learned it.
# Changing it would silently invalidate the checkpoint. Wrong but consistent is
# survivable; inconsistent is a bug.
ACTION_KINEMATICS = [
    (1.0, 0.0), (0.5, 0.0), (-0.5, 0.0),
    (0.0, -1.0), (0.0, 1.0), (0.25, -0.5), (0.25, 0.5),
]
VEL_SMOOTHING = 0.7

ASTAR_MAX_EXPANSIONS = 200_000
ASTAR_TIME_LIMIT = 1.5

VIS_HOST, MAP_PORT, CMD_PORT = "127.0.0.1", 54321, 54322
SEND_INTERVAL = 1.0


def check(verbose=True):
    """
    Enforce the relationships the numbers are supposed to have.

    Every item here is a real bug this project shipped at some point.
    """
    problems = []
    inflate_m = INFLATE_R * GRID_RES

    if inflate_m <= SAFETY_STOP:
        problems.append(
            f"planner keeps {inflate_m:.3f} m clear but the safety gate stops "
            f"at {SAFETY_STOP:.3f} m: A* will route paths the gate refuses")
    if INFLATE_R * GRID_RES <= ROBOT_RADIUS:
        problems.append(
            f"inflation {inflate_m:.3f} m is not larger than the robot radius "
            f"{ROBOT_RADIUS:.3f} m: the robot's own cell will read as blocked")
    if AVOID_DIST <= SAFETY_STOP:
        problems.append(
            f"reactive avoidance triggers at {AVOID_DIST:.3f} m, inside the "
            f"hard stop at {SAFETY_STOP:.3f} m: it can never act in time")
    if AVOID_RELEASE <= AVOID_DIST:
        problems.append("avoidance has no hysteresis; it will chatter on "
                        "sensor noise and lock the mode on")
    if PATH_TOL >= SAFETY_STOP:
        problems.append(
            f"goal tolerance {PATH_TOL:.3f} m is as large as the stop distance")
    if RL_WP_DIST / RL_NORM_DIST > 0.55:
        problems.append(
            f"RL waypoint at {RL_WP_DIST:.2f} m gives d1="
            f"{RL_WP_DIST/RL_NORM_DIST:.2f}, outside the training range "
            f"[0, 0.53]")
    if ESCAPE_BACK_TIME * ESCAPE_SPEED < 0.25:
        problems.append(
            f"escape reverses only {ESCAPE_BACK_TIME*ESCAPE_SPEED:.2f} m, "
            f"less than the robot's own length")

    if verbose:
        print(f"[config] robot r={ROBOT_RADIUS:.3f}  stop={SAFETY_STOP:.3f}  "
              f"avoid={AVOID_DIST:.3f}/{AVOID_RELEASE:.3f}  "
              f"inflate={inflate_m:.3f}  tol={PATH_TOL:.3f}")
        for p in problems:
            print(f"[config] PROBLEM: {p}")
        if not problems:
            print("[config] clearance relationships consistent")
    # World-anchor assertions. Defined below check() because they depend on
    # GRID_ANCHOR; called here so a grid too small to hold the dock point
    # stops startup instead of silently clamping a goal to the map edge.
    problems.extend(check_world_anchor())

    return problems


# ═══════════════════════════════════════════════════════════════════════
#  WORLD-ANCHORED FRAME  (pipeline day 1)
# ═══════════════════════════════════════════════════════════════════════
#
# THE PROBLEM THIS FIXES
#
# WebotsIO.get_pose() used to subtract the robot's own starting pose, so every
# coordinate above robot_io was "metres from wherever R3 happened to spawn".
# Worse, that origin was latched lazily on the FIRST get_pose() call — which
# happens AFTER the ~8 s calibration drive has already moved the robot. The map
# origin was therefore different on every run.
#
# That is survivable for one robot exploring alone. It is fatal the moment
# anything external has to say "go to the docking bay": R2's dock point is a
# fixed world coordinate, and R3 had no way to express it.
#
# With WORLD_ANCHORED the pose is the true world pose, and the grid is pinned to
# GRID_ANCHOR — a fixed point in the nav frame, not to the robot.
#
# The nav frame is (x, -z) of the Webots NUE world; see frames.nav_xy.

FIX_WORLD_ANCHORED_FRAME = True

# Nav-frame point that sits at the grid's centre cell — the floor centre, so
# the map covers the ward evenly instead of wasting half its cells off-site.
GRID_ANCHOR = (FLOOR_CENTRE_WORLD[0], -FLOOR_CENTRE_WORLD[1])   # (-18.0, +8.0)

# Places the pipeline must be able to address, as Webots world (x, z).
# check() asserts every one of these lands inside the grid with margin, so a
# grid that is too small fails at startup with a clear message instead of
# silently clamping a goal to the map edge.
KNOWN_WORLD_POINTS = {
    "r3_spawn":   (6.57101, 12.28),
    "r2_station": (9.50, 11.10),
    "r1_rack":    (9.96, 9.63),
    # The four floor corners. If these do not fit, the robot can reach places
    # the map cannot represent, which is the failure this check exists for.
    "floor_nw":   (FLOOR_CENTRE_WORLD[0] - FLOOR_SIZE[0] / 2,
                   FLOOR_CENTRE_WORLD[1] - FLOOR_SIZE[1] / 2),
    "floor_ne":   (FLOOR_CENTRE_WORLD[0] + FLOOR_SIZE[0] / 2,
                   FLOOR_CENTRE_WORLD[1] - FLOOR_SIZE[1] / 2),
    "floor_sw":   (FLOOR_CENTRE_WORLD[0] - FLOOR_SIZE[0] / 2,
                   FLOOR_CENTRE_WORLD[1] + FLOOR_SIZE[1] / 2),
    "floor_se":   (FLOOR_CENTRE_WORLD[0] + FLOOR_SIZE[0] / 2,
                   FLOOR_CENTRE_WORLD[1] + FLOOR_SIZE[1] / 2),
}


def world_to_nav(wx, wz):
    """Webots world (x, z) -> nav-frame (x, y). Mirrors frames.nav_xy."""
    return wx, -wz


def nav_to_world(nx, ny):
    """Nav-frame (x, y) -> Webots world (x, z)."""
    return nx, -ny


def check_world_anchor():
    """Extra startup checks for the anchored frame. Returns a list of problems."""
    problems = []
    if not FIX_WORLD_ANCHORED_FRAME:
        return problems
    half_x = (COLS / 2.0) * GRID_RES
    half_y = (ROWS / 2.0) * GRID_RES
    margin = 0.5
    for name, (wx, wz) in KNOWN_WORLD_POINTS.items():
        nx, ny = world_to_nav(wx, wz)
        dx, dy = nx - GRID_ANCHOR[0], ny - GRID_ANCHOR[1]
        if abs(dx) > half_x - margin or abs(dy) > half_y - margin:
            problems.append(
                "%s at world (%.2f, %.2f) is outside the grid "
                "(nav offset %.1f, %.1f; grid holds +/-%.1f, +/-%.1f). "
                "Move GRID_ANCHOR or enlarge the grid."
                % (name, wx, wz, dx, dy, half_x - margin, half_y - margin))
    return problems
