#!/home/ganesh/webots_projects/1st_rl/controllers/generic/rl_env/bin/python
"""
fused_controller.py — SkidBot Fused Navigation Controller
==========================================================
Combines:
  1. Occupancy grid mapping       (from teammate's new.py)
  2. A* path planning             (from teammate's new.py)
  3. Reactive obstacle avoidance  (from teammate's new.py)
  4. RL enhancement layer         (your trained DQN model)
  5. Safety hard-stop layer       (new — final gate before motors)

Architecture
------------
  [LiDAR] → [Occupancy Grid] → [A* Planner] → (next_wp, lookahead_wp, speed)
                                                         ↓
                                              [RL Agent] selects action
                                                         ↓
                                          action → (v_lin, v_ang)
                                                         ↓
                              [Reactive Avoidance] — overrides if obstacle in cone
                                                         ↓
                                          [Safety Layer] — hard clamp
                                                         ↓
                                           [4 SkidBot Motors]

Control modes
-------------
  MANUAL    — WASD keyboard control, builds map
  AUTO      — A* + RL following, left-click goal in visualiser
  AVOIDING  — Reactive avoidance override, RL paused
  ESCAPING  — Backing out of stuck situation, then replan

Key differences from teammate's new.py
---------------------------------------
  - Robot: TurtleBot3 (2 motors) → SkidBot (4 motors, fl/fr/rl/rr)
  - Path following: pure_pursuit() → RL agent selects discrete action
  - Grid: 10×10m → 60×50m for hospital map
  - Motor interface: drive(v_lin, v_ang) → RL action → _set_skidbot_motors()
  - Avoidance override: intercepts AFTER RL, before motors
  - RL model loaded from checkpoint — no training here, inference only

Usage
-----
  1. python visualizer.py          ← start visualiser first
  2. Press Play in Webots
  3. Drive in MANUAL mode to build map (WASD)
  4. Press P to switch to AUTO
  5. Left-click map to set goal
  6. RL + planner take over

Files needed in controller folder
----------------------------------
  fused_controller.py   ← this file
  dqn_agent.py          ← your trained agent class
  skidbot_best.pth      ← trained model checkpoint
"""



from controller import Supervisor, Keyboard
import math, struct, json, socket, threading, time
import numpy as np
from heapq import heappush, heappop

# ── Import RL agent ───────────────────────────────────────────────────────────
from dqn_agent import DQNAgent

# ═══════════════════════════════════════════════════════════════
#  CONFIGURATION
# ═══════════════════════════════════════════════════════════════

# ── Grid (hospital map ~55×45m, padded to 60×50m) ────────────────────────────
GRID_RES  = 0.05
GRID_W_M  = 60.0
GRID_H_M  = 50.0
COLS      = int(GRID_W_M / GRID_RES)   # 1200
ROWS      = int(GRID_H_M / GRID_RES)   # 1000
# Origin offset: robot starts near (0,0) world — place that at col 140, row 300
# (7m from left edge, 15m from top edge — leaves room for the map)
ORI_COL = COLS // 2
ORI_ROW = ROWS // 2

# ── Log-odds ──────────────────────────────────────────────────────────────────
L_OCC, L_FREE, L_MIN, L_MAX, L_THRESH = 0.85, -0.40, -2.0, 3.5, 0.5

# ── Obstacle inflation ────────────────────────────────────────────────────────
INFLATE_R = 4   # 20cm — slightly larger than TurtleBot (SkidBot is wider)

# ── SkidBot drive params ──────────────────────────────────────────────────────
SKIDBOT_MAX_VEL = 15.0      # rad/s  (matches SkidBot PROTO maxVelocity)
SKIDBOT_WHEEL_R = 0.04      # m
SKIDBOT_WHEEL_B = 0.22      # m  (track width — FL to FR)

# Linear/angular speeds used when avoidance overrides RL
AVOID_LIN_SPD = 0.10        # m/s
AVOID_ANG_SPD = 1.0         # rad/s

# ── Pure pursuit (used only as fallback if RL model not loaded) ───────────────
LOOKAHEAD = 0.40            # m — slightly larger for wider robot

# ── Path following ────────────────────────────────────────────────────────────
PATH_TOL            = 0.15  # m — goal reached threshold
FINAL_APPROACH_DIST = 1.0   # m — switch from RL to direct drive within this distance
WP_SPACING     = 40         # 2m ahead at 5cm/cell — matches training range
LOOKAHEAD_IDX  = 60         # 3m lookahead

# ── Reactive avoidance ────────────────────────────────────────────────────────
AVOID_DIST       = 0.25     # m
AVOID_CONE       = math.radians(50)
AVOID_CLEAR_TIME = 0.6      # s
ESCAPE_TIME      = 0.8      # s
STUCK_TIME       = 2.5      # s
STUCK_DIST       = 0.03     # m

# ── Safety layer ──────────────────────────────────────────────────────────────
SAFETY_STOP_DIST = 0.06     # m — hard stop if anything this close (all 360°)
SAFETY_SLOW_DIST = 0.15     # m — slow to 50% speed if anything this close ahead

# ── RL ────────────────────────────────────────────────────────────────────────
RL_MODEL_PATH  = "skidbot_best.pth"
RL_STATE_DIM   = 11
RL_ACTION_DIM  = 7
RL_NORM_DIST   = 2.0        # must match training NORM_DIST

# RL action table (must match dqn_agent training)
ACTION_TABLE = [
    ( 1.0,  1.0),   # 0: forward fast
    ( 0.5,  0.5),   # 1: forward slow
    (-0.5, -0.5),   # 2: reverse
    (-1.0,  1.0),   # 3: spin left
    ( 1.0, -1.0),   # 4: spin right
    ( 0.0,  0.5),   # 5: gentle curve left
    ( 0.5,  0.0),   # 6: gentle curve right
]
ACTION_KINEMATICS = [
    ( 1.0,  0.0), ( 0.5,  0.0), (-0.5,  0.0),
    ( 0.0, -1.0), ( 0.0,  1.0),
    ( 0.25, -0.5), ( 0.25,  0.5),
]

# ── Sockets ───────────────────────────────────────────────────────────────────
VIS_HOST = '127.0.0.1'
MAP_PORT = 54321
CMD_PORT = 54322
SEND_IV  = 0.20

ORI_COL = COLS // 2
ORI_ROW = ROWS // 2
# ═══════════════════════════════════════════════════════════════
#  INFLATION DISK  (precomputed)
# ═══════════════════════════════════════════════════════════════
def _make_disk(radius):
    d    = 2 * radius + 1
    disk = np.zeros((d, d), dtype=bool)
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            if dr*dr + dc*dc <= radius*radius:
                disk[dr + radius, dc + radius] = True
    return disk

_DISK         = _make_disk(INFLATE_R)
_DISK_OFFSETS = [(dr - INFLATE_R, dc - INFLATE_R)
                 for dr in range(_DISK.shape[0])
                 for dc in range(_DISK.shape[1])
                 if _DISK[dr, dc]]


# ═══════════════════════════════════════════════════════════════
#  BRESENHAM
# ═══════════════════════════════════════════════════════════════
def bresenham(r0, c0, r1, c1):
    cells = []
    dr, dc = abs(r1-r0), abs(c1-c0)
    sr, sc = (1 if r1>r0 else -1), (1 if c1>c0 else -1)
    err, r, c = dr-dc, r0, c0
    while (r, c) != (r1, c1):
        cells.append((r, c))
        e2 = 2*err
        if e2 > -dc: err -= dc; r += sr
        if e2 <  dr: err += dr; c += sc
    return cells


# ═══════════════════════════════════════════════════════════════
#  OBSTACLE INFLATION
# ═══════════════════════════════════════════════════════════════
def inflate_obstacles(occ_int8, extra_blocked=None):
    occupied = (occ_int8 == 1)
    if extra_blocked:
        for (r, c) in extra_blocked:
            if 0 <= r < ROWS and 0 <= c < COLS:
                occupied[r, c] = True
    result = occupied.copy()
    occ_rows, occ_cols = np.where(occupied)
    if len(occ_rows) == 0:
        return result
    for dr, dc in _DISK_OFFSETS:
        nr = occ_rows + dr
        nc = occ_cols + dc
        valid = (nr >= 0) & (nr < ROWS) & (nc >= 0) & (nc < COLS)
        result[nr[valid], nc[valid]] = True
    return result


# ═══════════════════════════════════════════════════════════════
#  LIDAR OBSTACLE CELLS
# ═══════════════════════════════════════════════════════════════
def lidar_obstacle_cells(ranges, n_rays, fov, x, y, yaw):
    cells = []
    for i, r in enumerate(ranges):
        if r < 0.05 or math.isinf(r) or math.isnan(r) or r > 3.0:
            continue
        # Same formula as main LiDAR processing loop
        angle_world_obs = yaw + fov/2.0 - i * (fov / n_rays)
        hx = x + r * math.cos(angle_world_obs)
        hy = y + r * math.sin(angle_world_obs)
        hc = int(ORI_COL + hx / GRID_RES)
        hr = int(ORI_ROW - hy / GRID_RES)
        if 0 <= hr < ROWS and 0 <= hc < COLS:
            cells.append((hr, hc))
    return cells


# ═══════════════════════════════════════════════════════════════
#  A* SEARCH
# ═══════════════════════════════════════════════════════════════
def astar(occ_int8, start_rc, goal_rc, extra_blocked=None):
    blocked = inflate_obstacles(occ_int8, extra_blocked)
    sr, sc  = start_rc
    gr, gc  = goal_rc

    def passable(r, c):
        return 0 <= r < ROWS and 0 <= c < COLS and not blocked[r, c]

    if not passable(gr, gc):
        found = False
        for radius in range(1, 30):
            for dr in range(-radius, radius+1):
                for dc in range(-radius, radius+1):
                    if abs(dr) != radius and abs(dc) != radius: continue
                    nr, nc = gr+dr, gc+dc
                    if passable(nr, nc):
                        gr, gc = nr, nc
                        found  = True
                        break
                if found: break
            if found: break
        else:
            print("[A*] Cannot find passable cell near goal.")
            return []

    h     = lambda r, c: math.hypot(r-gr, c-gc)
    DIRS  = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    COSTS = [1.0, 1.0, 1.0, 1.0, 1.414, 1.414, 1.414, 1.414]

    open_h    = [(h(sr,sc), 0.0, sr, sc)]
    g_score   = {(sr, sc): 0.0}
    came_from = {}

    while open_h:
        f, g, r, c = heappop(open_h)
        if (r, c) == (gr, gc):
            path, node = [], (gr, gc)
            while node in came_from:
                path.append(node); node = came_from[node]
            path.append((sr, sc))
            path.reverse()
            print(f"[A*] Path: {len(path)} cells")
            return path
        for (dr, dc), cost in zip(DIRS, COSTS):
            nr, nc = r+dr, c+dc
            if not passable(nr, nc): continue
            ng = g + cost
            if ng < g_score.get((nr,nc), float('inf')):
                g_score[(nr,nc)]  = ng
                came_from[(nr,nc)] = (r, c)
                heappush(open_h, (ng + h(nr,nc), ng, nr, nc))

    print("[A*] No path found.")
    return []


# ═══════════════════════════════════════════════════════════════
#  GRID BROADCASTER  (identical to teammate's)
# ═══════════════════════════════════════════════════════════════
class GridBroadcaster:
    def __init__(self):
        self.conn = None
        self.lock = threading.Lock()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((VIS_HOST, MAP_PORT))
        srv.listen(1)
        print(f"[Ctrl] Waiting for visualiser on port {MAP_PORT}...")
        while True:
            conn, addr = srv.accept()
            print(f"[Ctrl] Visualiser connected: {addr}")
            with self.lock:
                if self.conn:
                    try: self.conn.close()
                    except: pass
                self.conn = conn

    def send(self, grid, rr, rc, yaw, path, goal, mode):
        with self.lock:
            if self.conn is None: return
            try:
                binary = np.where(grid >  L_THRESH, 1,
                         np.where(grid < -0.5,      0, 127)).astype(np.int8)
                meta = json.dumps({
                    'rows': ROWS, 'cols': COLS, 'res': GRID_RES,
                    'robot_row': int(rr), 'robot_col': int(rc),
                    'robot_yaw': float(yaw),
                    'path': path, 'goal': goal, 'mode': mode,
                }).encode()
                data  = binary.tobytes()
                frame = struct.pack('>I', len(meta)) + meta + data
                self.conn.sendall(struct.pack('>I', len(frame)) + frame)
            except Exception as e:
                print(f"[Ctrl] Broadcast error: {e}")
                self.conn = None


# ═══════════════════════════════════════════════════════════════
#  COMMAND RECEIVER  (identical to teammate's)
# ═══════════════════════════════════════════════════════════════
class CmdReceiver:
    def __init__(self):
        self._goal = None
        self.lock  = threading.Lock()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((VIS_HOST, CMD_PORT))
        srv.listen(5)
        while True:
            conn, _ = srv.accept()
            try:
                data = conn.recv(512)
                cmd  = json.loads(data.decode())
                if cmd.get('type') == 'goal':
                    with self.lock:
                        self._goal = (int(cmd['row']), int(cmd['col']))
                    print(f"[Ctrl] New goal: row={cmd['row']} col={cmd['col']}")
            except: pass
            finally: conn.close()

    def pop_goal(self):
        with self.lock:
            g = self._goal; self._goal = None
            return g


# ═══════════════════════════════════════════════════════════════
#  REACTIVE AVOIDANCE  (from teammate's new.py)
# ═══════════════════════════════════════════════════════════════
def reactive_avoid(ranges, n_rays, fov, yaw=None):
    """
    Returns (triggered, v_lin, v_ang, obs_angle).
    Uses robot-frame relative angles — yaw is ignored (kept for compat).
    Ray 0 = forward, angle increases counterclockwise.
    AVOID_CONE filters to front ±50° only.
    """
    angle_per = fov / n_rays
    l_hits = r_hits = 0
    min_d   = float('inf')
    angles  = []

    for i, r in enumerate(ranges):
        if math.isinf(r) or math.isnan(r) or r < 0.05: continue
        # Robot-frame angle: 0 = forward, positive = left, negative = right
        rel_angle = fov/2.0 - i * angle_per
        # Wrap to [-π, π]
        rel_angle = math.atan2(math.sin(rel_angle), math.cos(rel_angle))
        if abs(rel_angle) > AVOID_CONE: continue
        if r < AVOID_DIST:
            min_d = min(min_d, r)
            angles.append(rel_angle)
            if rel_angle > 0: l_hits += 1
            else:             r_hits += 1

    if min_d > AVOID_DIST:
        return False, 0.0, 0.0, 0.0

    v_ang = -AVOID_ANG_SPD * 0.75 if l_hits >= r_hits else AVOID_ANG_SPD * 0.75
    v_lin = -AVOID_LIN_SPD * 0.5  if min_d < 0.13 else 0.0
    mean_obs_angle = float(np.mean(angles)) if angles else 0.0
    return True, v_lin, v_ang, mean_obs_angle


# ═══════════════════════════════════════════════════════════════
#  SAFETY LAYER
# ═══════════════════════════════════════════════════════════════
def safety_check(ranges, n_rays, fov):
    """
    Hard safety gate — called AFTER RL and avoidance.
    Returns (hard_stop, speed_factor).
      hard_stop    : True → set all motors to 0 immediately
      speed_factor : 0.0–1.0 scale to apply to computed velocities
    """
    if not ranges:
        return False, 1.0

    min_all   = float('inf')
    min_front = float('inf')
    angle_per = fov / n_rays

    for i, r in enumerate(ranges):
        if math.isinf(r) or math.isnan(r) or r < 0.01: continue
        min_all = min(min_all, r)
        angle   = fov/2.0 - i * angle_per
        if abs(angle) < math.radians(30):
            min_front = min(min_front, r)

    # Hard stop — anything within 6cm in any direction
    if min_all < SAFETY_STOP_DIST:
        return True, 0.0

    # Slow down — obstacle within 15cm directly ahead
    if min_front < SAFETY_SLOW_DIST:
        factor = (min_front - SAFETY_STOP_DIST) / (SAFETY_SLOW_DIST - SAFETY_STOP_DIST)
        return False, max(0.3, factor)

    return False, 1.0


# ═══════════════════════════════════════════════════════════════
#  SKIDBOT MOTOR INTERFACE
# ═══════════════════════════════════════════════════════════════
def set_skidbot_motors(motors, lv, rv):
    """
    Apply left/right velocities to all 4 wheels.
    FL+RL = left side, FR+RR = right side.
    """
    lv = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, lv))
    rv = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, rv))
    motors[0].setVelocity(lv)   # FL
    motors[1].setVelocity(rv)   # FR
    motors[2].setVelocity(lv)   # RL
    motors[3].setVelocity(rv)   # RR

def vel_to_wheels(v_lin, v_ang, speed_factor=1.0):
    """
    Convert (v_lin m/s, v_ang rad/s) → (left_rad/s, right_rad/s).
    Applies speed_factor from safety layer.
    """
    v_lin *= speed_factor
    vl = (v_lin + v_ang * SKIDBOT_WHEEL_B / 2) / SKIDBOT_WHEEL_R
    vr = (v_lin - v_ang * SKIDBOT_WHEEL_B / 2) / SKIDBOT_WHEEL_R
    return vl, vr

def action_to_wheels(action, speed_factor=1.0):
    """
    Convert RL discrete action → (left_rad/s, right_rad/s).
    Applies speed_factor from safety layer.
    """
    lf, rf = ACTION_TABLE[action]
    return lf * SKIDBOT_MAX_VEL * speed_factor, rf * SKIDBOT_MAX_VEL * speed_factor


# ═══════════════════════════════════════════════════════════════
#  RL STATE BUILDER
# ═══════════════════════════════════════════════════════════════
def build_rl_state(x, y, yaw, next_wp, lookahead_wp, desired_speed,
                   prev_action, vel_norm, omega_norm):
    """
    Build the 11-dim state vector for the RL agent.
    Uses RL_NORM_DIST (30m) instead of training's 2m
    to handle hospital-scale distances.
    """
    def heading_error(tx, ty):
        ang = math.atan2(ty - y, tx - x)
        err = ang - yaw
        return math.atan2(math.sin(err), math.cos(err))

    d1 = math.hypot(next_wp[0]-x,     next_wp[1]-y)     / RL_NORM_DIST
    d2 = math.hypot(lookahead_wp[0]-x, lookahead_wp[1]-y) / RL_NORM_DIST
    h1 = heading_error(next_wp[0],     next_wp[1])
    h2 = heading_error(lookahead_wp[0], lookahead_wp[1])

    pv, po = ACTION_KINEMATICS[prev_action]

    return np.array([
        min(d1, 1.0),
        math.cos(h1), math.sin(h1),
        min(d2, 1.0),
        math.cos(h2), math.sin(h2),
        desired_speed,
        pv, po,
        np.clip(vel_norm,   -1.0, 1.0),
        np.clip(omega_norm, -1.0, 1.0),
    ], dtype=np.float32)


# ═══════════════════════════════════════════════════════════════
#  PATH HELPERS
# ═══════════════════════════════════════════════════════════════
def cells_to_world(cells):
    return [((c - ORI_COL)*GRID_RES, -(r - ORI_ROW)*GRID_RES) for r, c in cells]

def trim_path(pw, x, y):
    if not pw: return pw
    dists = [math.hypot(wx-x, wy-y) for wx, wy in pw]
    idx   = int(np.argmin(dists))
    return pw[max(0, idx-1):]

def get_occ_int8(grid):
    return np.where(grid > L_THRESH, 1,
           np.where(grid < -0.5,     0, 127)).astype(np.int8)

def get_rl_waypoints(path_world, x, y):
    """
    Extract next_wp and lookahead_wp from path for RL state.
    next_wp     = closest point on path (WP_SPACING ahead)
    lookahead_wp = LOOKAHEAD_IDX points further ahead
    desired_speed = 1.0 normally, 0.5 near goal
    """
    if not path_world:
        return (x, y), (x, y), 0.0

    dists = [math.hypot(wx-x, wy-y) for wx, wy in path_world]
    idx   = int(np.argmin(dists))

    nxt_idx  = min(idx + WP_SPACING,    len(path_world) - 1)
    look_idx = min(idx + LOOKAHEAD_IDX, len(path_world) - 1)

    next_wp     = path_world[nxt_idx]
    lookahead_wp = path_world[look_idx]

    # Slow down when near end of path
    dist_to_end = math.hypot(path_world[-1][0]-x, path_world[-1][1]-y)
    desired_speed = 0.5 if dist_to_end < 1.0 else 1.0

    return next_wp, lookahead_wp, desired_speed


def final_approach(x, y, yaw, goal_wx, goal_wy):
    """
    Simple direct drive toward goal — replaces RL when within FINAL_APPROACH_DIST.
    Returns (lv, rv) wheel velocities directly.
    Avoids RL oscillation on micro-corrections near goal.
    """
    dx  = goal_wx - x
    dy  = goal_wy - y
    dist = math.hypot(dx, dy)

    # Heading error to goal
    ang = math.atan2(dy, dx)
    err = math.atan2(math.sin(ang - yaw), math.cos(ang - yaw))

    spd = SKIDBOT_MAX_VEL * 0.35   # slow and steady for final approach

    if abs(err) > math.radians(20):
        # Turn to face goal first — spin in place
        turn = spd * 0.6 * (1 if err > 0 else -1)
        lv = -turn
        rv =  turn
    else:
        # Drive forward with gentle steering correction
        steer = err / math.radians(20)   # -1 to +1
        lv = spd * (1 - steer * 0.4)
        rv = spd * (1 + steer * 0.4)

    lv = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, lv))
    rv = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, rv))
    return lv, rv

def save_map(grid):
    import os
    d = os.path.dirname(os.path.abspath(__file__))
    np.save(os.path.join(d, 'hospital_grid.npy'), grid)
    try:
        from PIL import Image
        b = np.where(grid>0.5, 0, np.where(grid<-0.5, 255, 127)).astype(np.uint8)
        Image.fromarray(b,'L').save(os.path.join(d,'hospital_grid.png'))
        print("[Ctrl] Saved hospital_grid.npy + hospital_grid.png")
    except ImportError:
        print("[Ctrl] Saved hospital_grid.npy  (pip install Pillow for PNG)")


# ═══════════════════════════════════════════════════════════════
#  MAIN
# ═══════════════════════════════════════════════════════════════


def run():
    robot    = Supervisor()
    timestep = int(robot.getBasicTimeStep())

    # ── SkidBot motors ────────────────────────────────────────────────────
    motor_names = ["fl_motor", "fr_motor", "rl_motor", "rr_motor"]
    motors = [robot.getDevice(n) for n in motor_names]
    for m in motors:
        m.setPosition(float('inf'))
        m.setVelocity(0.0)

    # ── Keyboard ──────────────────────────────────────────────────────────
    kb = robot.getKeyboard()
    kb.enable(timestep)

    # ── LiDAR ─────────────────────────────────────────────────────────────
    lidar = robot.getDevice('LIDAR')
    lidar.enable(timestep)
    lidar.enablePointCloud()
    N_RAYS  = lidar.getHorizontalResolution()
    FOV     = lidar.getFov()
    MAX_RNG = lidar.getMaxRange()
    print(f"[Ctrl] LiDAR: {N_RAYS} rays  FOV={math.degrees(FOV):.0f}°  max={MAX_RNG}m")

    # ── Robot node (Supervisor) ───────────────────────────────────────────
    robot_node = robot.getSelf()

    # ── RL Agent (inference only — no training here) ──────────────────────
    agent = DQNAgent(state_dim=RL_STATE_DIM, action_dim=RL_ACTION_DIM)
    ep    = agent.load(RL_MODEL_PATH)
    agent.epsilon = 0.0   # pure exploitation — no exploration in deployment
    print(f"[RL] Model loaded from episode {ep}  — exploitation mode (ε=0)")

    # ── Occupancy grid ────────────────────────────────────────────────────
    grid   = np.zeros((ROWS, COLS), dtype=np.float32)

    # ── Pose (odometry) ───────────────────────────────────────────────────
    x = y = yaw = 0.0
    prev_t = robot.getTime()
    start_x = None
    start_y = None
    start_yaw = None

    # ── Sockets ───────────────────────────────────────────────────────────
    broadcaster = GridBroadcaster()
    cmd_recv    = CmdReceiver()
    last_send   = robot.getTime()

    # ── RL motion state ───────────────────────────────────────────────────
    prev_action = 0
    vel_norm    = 0.0
    omega_norm  = 0.0

    # ── State machine ─────────────────────────────────────────────────────
    MODE          = 'MANUAL'
    path_world    = []
    goal_cell     = None
    clear_since   = None
    escape_until  = None
    escape_vl     = 0.0
    escape_vr     = 0.0

    # ── Stuck detection ───────────────────────────────────────────────────
    last_stuck_check = robot.getTime()
    pos_at_check     = (x, y)

    ranges = []

    print("\n[Ctrl] Keys: WASD=drive  P=toggle-AUTO  R=replan  Q=quit")
    print("[Ctrl] In AUTO: left-click the visualiser map to set a goal.\n")

    # ─────────────────────────────────────────────────────────────────────
    while robot.step(timestep) != -1:

        now    = robot.getTime()
        dt     = now - prev_t
        prev_t = now

        # ── Odometry from Supervisor (more accurate than wheel encoders) ──
        pos = robot_node.getField("translation").getSFVec3f()
        rot = robot_node.getField("rotation").getSFRotation()
        # NEW (NUE — ground plane is X/Z, Y is up)
        x   =  pos[0]
        y   = -pos[2]   # negate Z to get a standard right-hand ground frame
        axis = rot[:3]
        angle = rot[3]
        yaw = angle if axis[1] > 0 else -angle

        if start_x is None:
            start_x = x
            start_y = y
            start_yaw = yaw

        x   -= start_x
        y   -= start_y
        # NOTE: do NOT subtract start_yaw — yaw must stay in world frame
        # for LiDAR ray angles to project correctly into the map.

        rr = max(0, min(ROWS-1, int(ORI_ROW - y/GRID_RES)))
        rc = max(0, min(COLS-1, int(ORI_COL + x/GRID_RES)))

        # ── LiDAR → occupancy grid ────────────────────────────────────────
        new_ranges = lidar.getRangeImage()
        if new_ranges:
            ranges = new_ranges
            for i, r in enumerate(ranges):
                if r < 0.05 or math.isinf(r) or math.isnan(r):
                    continue
                hit = min(r, MAX_RNG)

                # NUE Y-up: ray 0 = forward (+X), scan goes counterclockwise.
                # Formula matches teammate's working new.py convention:
                #   angle = yaw + FOV/2 - i*(FOV/N_RAYS)
                # In ground frame: x=pos[0], y=-pos[2]
                angle_world = yaw + FOV/2.0 - i * (FOV / N_RAYS)

                hx = x + hit * math.cos(angle_world)
                hy = y + hit * math.sin(angle_world)

                hc = int(ORI_COL + hx / GRID_RES)
                hr = int(ORI_ROW - hy / GRID_RES)

                for fr, fc in bresenham(rr, rc, hr, hc):
                    if 0 <= fr < ROWS and 0 <= fc < COLS:
                        grid[fr,fc] = np.clip(grid[fr,fc] + L_FREE, L_MIN, L_MAX)

                if 0 <= hr < ROWS and 0 <= hc < COLS and r < MAX_RNG:
                    grid[hr,hc] = np.clip(grid[hr,hc] + L_OCC, L_MIN, L_MAX)

        # ── Keyboard ──────────────────────────────────────────────────────
        key = kb.getKey()
        if key == ord('Q'):
            save_map(grid); break

        if key == ord('P'):
            MODE = 'AUTO' if MODE == 'MANUAL' else 'MANUAL'
            set_skidbot_motors(motors, 0.0, 0.0)
            path_world  = []
            clear_since = None
            escape_until= None
            print(f"[Ctrl] → {MODE} mode")

        if key == ord('R') and goal_cell and MODE not in ('MANUAL',):
            print("[Ctrl] Manual replan...")
            obs        = lidar_obstacle_cells(ranges, N_RAYS, FOV, x, y, yaw)
            cells      = astar(get_occ_int8(grid), (rr, rc), goal_cell, obs)
            path_world = cells_to_world(cells)

        # ── Broadcast to visualiser ───────────────────────────────────────
        if now - last_send >= SEND_IV:
            path_cells = [[int(ORI_ROW - wy/GRID_RES),
                           int(ORI_COL + wx/GRID_RES)]
                          for wx, wy in path_world]
            broadcaster.send(
                grid, rr, rc, yaw,
                path_cells,
                list(goal_cell) if goal_cell else None,
                MODE
            )
            last_send = now
        
                # ── MANUAL mode ───────────────────────────────────────────────────
        if MODE == 'MANUAL':
            spd = SKIDBOT_MAX_VEL * 0.4   # safe manual speed
            vl = vr = 0.0
            if   key in (ord('W'), Keyboard.UP):    vl = vr =  spd
            elif key in (ord('S'), Keyboard.DOWN):  vl = vr = -spd
            elif key in (ord('A'), Keyboard.LEFT):  vl = -spd * 0.5; vr =  spd * 0.5
            elif key in (ord('D'), Keyboard.RIGHT): vl =  spd * 0.5; vr = -spd * 0.5
            elif key == ord(' '):                   vl = vr = 0.0
            set_skidbot_motors(motors, vl, vr)
            continue   # skip rest of loop in MANUAL

        # ── AUTO / AVOIDING / ESCAPING ────────────────────────────────────

        # New goal from visualiser
        new_goal = cmd_recv.pop_goal()
        if new_goal:
            goal_cell    = new_goal
            MODE         = 'AUTO'
            clear_since  = None
            escape_until = None
            print(f"[Ctrl] Planning: ({rr},{rc}) → {goal_cell}...")
            obs        = lidar_obstacle_cells(ranges, N_RAYS, FOV, x, y, yaw)
            cells      = astar(get_occ_int8(grid), (rr, rc), goal_cell, obs)
            path_world = cells_to_world(cells)
            if path_world:
                print(f"[Ctrl] Path ready: {len(path_world)} waypoints")
            else:
                print("[Ctrl] ✗ No path — explore more first.")

        # ── ESCAPING ──────────────────────────────────────────────────────
        if MODE == 'ESCAPING':
            if now < escape_until:
                set_skidbot_motors(motors, escape_vl, escape_vr)
                continue
            else:
                print("[Ctrl] Escape done — replanning...")
                obs        = lidar_obstacle_cells(ranges, N_RAYS, FOV, x, y, yaw)
                cells      = astar(get_occ_int8(grid), (rr, rc), goal_cell, obs)
                path_world = cells_to_world(cells)
                MODE       = 'AUTO'
                clear_since= None
                if not path_world:
                    print("[Ctrl] ✗ Still no path after escape.")

        # Trim passed waypoints
        path_world = trim_path(path_world, x, y)

        # Goal reached check
        if goal_cell and path_world:
            gx, gy = path_world[-1]
            if math.hypot(gx-x, gy-y) < PATH_TOL:
                print("[Ctrl] ✓ Goal reached!")
                path_world = []; goal_cell = None
                set_skidbot_motors(motors, 0.0, 0.0)
                continue

        # Stuck detection
        if now - last_stuck_check > STUCK_TIME:
            dist_moved = math.hypot(x - pos_at_check[0], y - pos_at_check[1])
            if dist_moved < STUCK_DIST and goal_cell and MODE == 'AUTO':
                print("[Ctrl] ⚠ Stuck — escaping...")
                MODE         = 'ESCAPING'
                escape_until = now + ESCAPE_TIME
                bv = -AVOID_LIN_SPD * 0.5 / SKIDBOT_WHEEL_R
                tv =  AVOID_ANG_SPD * 0.6 * SKIDBOT_WHEEL_B / (2 * SKIDBOT_WHEEL_R)
                escape_vl = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, bv - tv))
                escape_vr = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, bv + tv))
            last_stuck_check = now
            pos_at_check     = (x, y)

        # ── Safety layer check (pre-compute, used below) ──────────────────
        hard_stop, speed_factor = safety_check(ranges, N_RAYS, FOV)

        if hard_stop:
            set_skidbot_motors(motors, 0.0, 0.0)
            print("[SAFETY] Hard stop triggered!")
            continue

        # ── Reactive avoidance check ──────────────────────────────────────
        v_lin_cmd = v_ang_cmd = 0.0
        avoidance_active = False

        if ranges and MODE != 'ESCAPING':
            hit, av_lin, av_ang, obs_angle = reactive_avoid(ranges, N_RAYS, FOV, yaw)

            if hit and MODE != 'AVOIDING':
                print(f"[Ctrl] ⚠ Obstacle — avoiding")
                MODE        = 'AVOIDING'
                clear_since = None

            if MODE == 'AVOIDING':
                avoidance_active = True
                if hit:
                    v_lin_cmd   = av_lin
                    v_ang_cmd   = av_ang
                    clear_since = None
                else:
                    if clear_since is None:
                        clear_since = now
                        print("[Ctrl] Obstacle clearing...")

                    if now - clear_since >= AVOID_CLEAR_TIME:
                        print("[Ctrl] Clear — replanning...")
                        obs        = lidar_obstacle_cells(ranges, N_RAYS, FOV, x, y, yaw)
                        cells      = astar(get_occ_int8(grid), (rr, rc), goal_cell, obs)
                        path_world = cells_to_world(cells)
                        MODE       = 'AUTO'
                        clear_since= None
                        avoidance_active = False
                        if not path_world:
                            print("[Ctrl] No path — escaping...")
                            MODE         = 'ESCAPING'
                            escape_until = now + ESCAPE_TIME
                            bv = -AVOID_LIN_SPD * 0.5 / SKIDBOT_WHEEL_R
                            tv =  AVOID_ANG_SPD * 0.8 * SKIDBOT_WHEEL_B / (2*SKIDBOT_WHEEL_R)
                            escape_vl = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, bv-tv))
                            escape_vr = max(-SKIDBOT_MAX_VEL, min(SKIDBOT_MAX_VEL, bv+tv))
                    else:
                        v_ang_cmd = av_ang * 0.3

        # ── RL Enhancement layer (only in AUTO, avoidance not active) ─────
        if MODE == 'AUTO' and path_world and not avoidance_active:
            goal_wx, goal_wy = path_world[-1]
            dist_to_goal = math.hypot(goal_wx - x, goal_wy - y)

            if dist_to_goal < FINAL_APPROACH_DIST:
                # ── Final approach: bypass RL, drive directly to goal ─────
                # RL oscillates on micro-corrections — use simple heading ctrl
                lv, rv = final_approach(x, y, yaw, goal_wx, goal_wy)
                lv *= speed_factor
                rv *= speed_factor
                set_skidbot_motors(motors, lv, rv)
            else:
                # ── Normal RL path following ──────────────────────────────
                next_wp, lookahead_wp, desired_speed = get_rl_waypoints(path_world, x, y)

                rl_state = build_rl_state(
                    x, y, yaw,
                    next_wp, lookahead_wp, desired_speed,
                    prev_action, vel_norm, omega_norm
                )

                action = agent.select_action(rl_state)

                # Update smoothed velocity estimates
                v_k, o_k   = ACTION_KINEMATICS[action]
                vel_norm   = 0.7 * vel_norm   + 0.3 * v_k
                omega_norm = 0.7 * omega_norm + 0.3 * o_k
                prev_action = action

                # Convert action → wheel velocities with safety speed factor
                lv, rv = action_to_wheels(action, speed_factor)
                set_skidbot_motors(motors, lv, rv)

        elif avoidance_active or MODE == 'AVOIDING':
            # Avoidance overrides RL — convert v_lin/v_ang → wheels
            lv, rv = vel_to_wheels(v_lin_cmd, v_ang_cmd, speed_factor)
            set_skidbot_motors(motors, lv, rv)

    save_map(grid)


if __name__ == '__main__':
    run()
