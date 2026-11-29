"""
TurtleBot3 Full SLAM Controller for Webots
==========================================
Fixed version:
  - Larger grid (600x600 @ 0.05m = ±15m range)
  - More particles (150) with wide initial spread
  - Robust encoder fallback
  - Bounds check warning
  - Atomic JSON writes
"""

import math, json, random, time, os, sys
from controller import Robot

# ─────────────────────────────────────────────
# CONFIGURATION
# ─────────────────────────────────────────────
GRID_RESOLUTION   = 0.05        # metres per cell
GRID_SIZE         = 600         # 600x600 → ±15 m range
ORIGIN            = GRID_SIZE // 2

NUM_PARTICLES     = 150         # more particles = better localisation
FORWARD_SPEED     = 10
TURN_SPEED        = 3.0
OBSTACLE_THRESH   = 0.40
SLOW_THRESH       = 0.65
CLEAR_THRESH      = 0.70
FRONTIER_REPLAN   = 120
WRITE_EVERY       = 6

CONTROLLER_DIR = os.path.dirname(os.path.abspath(__file__))
STATE_FILE     = os.path.join(CONTROLLER_DIR, "slam_state.json")

L_OCC  =  0.85
L_FREE = -0.40
L_MIN  = -5.0
L_MAX  =  5.0

WHEEL_RADIUS   = 0.033
WHEEL_BASELINE = 0.16

print("[SLAM] Controller starting...")
print(f"[SLAM] Grid: {GRID_SIZE}x{GRID_SIZE} @ {GRID_RESOLUTION}m → ±{GRID_SIZE*GRID_RESOLUTION/2:.1f}m range")
print(f"[SLAM] State file: {STATE_FILE}")
sys.stdout.flush()

# ─────────────────────────────────────────────
# OCCUPANCY GRID
# ─────────────────────────────────────────────
class OccupancyGrid:
    def __init__(self, size, resolution):
        self.size = size
        self.res  = resolution
        # Flat array for speed (row-major)
        self.log_odds = [0.0] * (size * size)

    def world_to_cell(self, wx, wy):
        cx = int(ORIGIN + wx / self.res)
        cy = int(ORIGIN - wy / self.res)
        return cx, cy

    def in_bounds(self, cx, cy):
        return 0 <= cx < self.size and 0 <= cy < self.size

    def _idx(self, cx, cy):
        return cy * self.size + cx

    def update_ray(self, rx, ry, angle, dist, max_range=3.5):
        hit   = dist < max_range - 0.05
        end_d = dist if hit else max_range
        ex = rx + end_d * math.cos(angle)
        ey = ry + end_d * math.sin(angle)
        x0, y0 = self.world_to_cell(rx, ry)
        x1, y1 = self.world_to_cell(ex, ey)
        for cx, cy in self._bresenham(x0, y0, x1, y1):
            if not self.in_bounds(cx, cy):
                break
            idx = self._idx(cx, cy)
            self.log_odds[idx] = max(L_MIN, self.log_odds[idx] + L_FREE)
        if hit and self.in_bounds(x1, y1):
            idx = self._idx(x1, y1)
            self.log_odds[idx] = min(L_MAX, self.log_odds[idx] + L_OCC)

    @staticmethod
    def _bresenham(x0, y0, x1, y1):
        dx, dy = abs(x1-x0), abs(y1-y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            yield x0, y0
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy: err -= dy; x0 += sx
            if e2 <  dx: err += dx; y0 += sy

    def is_free(self, cx, cy):
        if not self.in_bounds(cx, cy): return False
        return self.log_odds[self._idx(cx, cy)] < -0.1

    def is_occupied(self, cx, cy):
        if not self.in_bounds(cx, cy): return False
        return self.log_odds[self._idx(cx, cy)] >  0.5

    def is_unknown(self, cx, cy):
        if not self.in_bounds(cx, cy): return False
        return abs(self.log_odds[self._idx(cx, cy)]) <= 0.1

    def to_int8_flat(self):
        out = []
        for v in self.log_odds:
            if   v >  0.5: out.append(100)
            elif v < -0.1: out.append(0)
            else:          out.append(-1)
        return out


# ─────────────────────────────────────────────
# PARTICLE FILTER
# ─────────────────────────────────────────────
class Particle:
    __slots__ = ('x', 'y', 'theta', 'weight')
    def __init__(self, x=0.0, y=0.0, theta=0.0, weight=1.0):
        self.x = x; self.y = y; self.theta = theta; self.weight = weight


class ParticleFilter:
    def __init__(self, n):
        self.n = n
        # Wide initial spread so particles cover the full environment
        self.particles = [
            Particle(
                random.gauss(0, 2.0),               # ±2 m spread in X
                random.gauss(0, 2.0),               # ±2 m spread in Y
                random.uniform(-math.pi, math.pi),  # full 360° heading
                1.0 / n
            )
            for _ in range(n)
        ]

    def predict(self, dv, dtheta):
        for p in self.particles:
            noise_t = random.gauss(0, max(0.01, 0.03 * abs(dtheta) + 0.01 * abs(dv)))
            noise_x = random.gauss(0, max(0.005, 0.02 * abs(dv)))
            noise_y = random.gauss(0, max(0.005, 0.02 * abs(dv)))
            p.theta += dtheta + noise_t
            p.x     += dv * math.cos(p.theta) + noise_x
            p.y     += dv * math.sin(p.theta) + noise_y

    def update(self, grid, ranges, n_rays=16):
        n    = len(ranges)
        step = max(1, n // n_rays)
        total = 0.0
        for p in self.particles:
            log_w = 0.0
            for i in range(0, n, step):
                angle = p.theta + (2 * math.pi * i / n) - math.pi
                r     = ranges[i] if ranges[i] != float('inf') else 3.5
                exp_r = self._raycast(grid, p.x, p.y, angle)
                diff  = r - exp_r
                log_w += -0.5 * (diff / 0.15) ** 2
            p.weight = math.exp(max(log_w, -30))
            total   += p.weight

        if total < 1e-300:
            # Particle collapse — reinitialise around current estimate
            est = self.estimate()
            print(f"[SLAM] Particle collapse! Reinitialising around ({est[0]:.2f}, {est[1]:.2f})")
            sys.stdout.flush()
            for p in self.particles:
                p.x     = est[0] + random.gauss(0, 0.5)
                p.y     = est[1] + random.gauss(0, 0.5)
                p.theta = est[2] + random.gauss(0, 0.3)
                p.weight = 1.0 / self.n
        else:
            for p in self.particles:
                p.weight /= total

    def _raycast(self, grid, wx, wy, angle, max_r=3.5, step=0.06):
        for k in range(1, int(max_r / step)):
            d  = k * step
            cx, cy = grid.world_to_cell(
                wx + d * math.cos(angle),
                wy + d * math.sin(angle)
            )
            if grid.is_occupied(cx, cy):
                return d
        return max_r

    def resample(self):
        weights = [p.weight for p in self.particles]
        cum = []; s = 0.0
        for w in weights:
            s += w; cum.append(s)
        step = 1.0 / self.n
        u = random.uniform(0, step)
        new = []; j = 0
        for _ in range(self.n):
            while j < self.n - 1 and cum[j] < u:
                j += 1
            src = self.particles[j]
            new.append(Particle(src.x, src.y, src.theta, 1.0 / self.n))
            u += step
        self.particles = new

    def estimate(self):
        sx = sy = sc = ss = 0.0
        for p in self.particles:
            w = p.weight
            sx += w * p.x;  sy += w * p.y
            sc += w * math.cos(p.theta);  ss += w * math.sin(p.theta)
        return sx, sy, math.atan2(ss, sc)

    def particle_list(self):
        return [(p.x, p.y, p.theta) for p in self.particles]


# ─────────────────────────────────────────────
# FRONTIER FINDER
# ─────────────────────────────────────────────
def find_frontiers(grid, robot_cx, robot_cy, max_f=8):
    visited = set()
    queue   = [(robot_cx, robot_cy)]
    visited.add((robot_cx, robot_cy))
    frontier_cells = []
    limit = 5000

    while queue and limit > 0:
        limit -= 1
        cx, cy = queue.pop(0)
        for nx, ny in [(cx+1,cy),(cx-1,cy),(cx,cy+1),(cx,cy-1)]:
            if (nx, ny) in visited:
                continue
            visited.add((nx, ny))
            if not grid.in_bounds(nx, ny):
                continue
            if grid.is_free(nx, ny):
                queue.append((nx, ny))
                for mx, my in [(nx+1,ny),(nx-1,ny),(nx,ny+1),(nx,ny-1)]:
                    if grid.is_unknown(mx, my):
                        frontier_cells.append((nx, ny))
                        break

    reps = []; min_d2 = 6 ** 2
    for fc in frontier_cells:
        if not any((fc[0]-r[0])**2 + (fc[1]-r[1])**2 < min_d2 for r in reps):
            reps.append(fc)
        if len(reps) >= max_f:
            break

    # Sort by distance to robot
    reps.sort(key=lambda c: (c[0]-robot_cx)**2 + (c[1]-robot_cy)**2)
    return reps


# ─────────────────────────────────────────────
# MOTION CONTROLLER
# ─────────────────────────────────────────────
class MotionController:
    def __init__(self):
        self.goal_world = None
        self.state      = 'explore'
        self.wf_dir     = 1
        self.wf_steps   = 0

    def set_goal(self, wx, wy):
        self.goal_world = (wx, wy)
        self.state      = 'drive'

    def compute(self, pose, ranges):
        x, y, theta = pose
        n = len(ranges)

        def sec(frac, hw=18):
            mid = int(frac * n)
            sl  = [v for v in ranges[max(0, mid-hw): mid+hw] if v != float('inf')]
            return min(sl) if sl else 3.5

        front = sec(0.5); left = sec(0.75); right = sec(0.25)

        # Obstacle avoidance — highest priority
        if front < OBSTACLE_THRESH:
            return (-TURN_SPEED, TURN_SPEED) if left > right else (TURN_SPEED, -TURN_SPEED)

        if self.goal_world:
            gx, gy  = self.goal_world
            dx, dy  = gx - x, gy - y
            dist    = math.hypot(dx, dy)

            if dist < 0.20:
                self.goal_world = None
                self.state      = 'explore'
                return FORWARD_SPEED * 0.4, FORWARD_SPEED * 0.4

            goal_a = math.atan2(dy, dx)
            err    = goal_a - theta
            while err >  math.pi: err -= 2 * math.pi
            while err < -math.pi: err += 2 * math.pi

            # Switch to wall-follow if blocked
            if front < SLOW_THRESH and abs(err) < math.pi / 3:
                self.state    = 'wall_follow'
                self.wf_dir   = 1 if right > left else -1
                self.wf_steps = 0

            if self.state == 'wall_follow':
                self.wf_steps += 1
                if front > CLEAR_THRESH and self.wf_steps > 25:
                    self.state = 'drive'
                d        = self.wf_dir
                side     = left if d == 1 else right
                wall_err = side - 0.30
                spd      = FORWARD_SPEED * (0.5 if front < SLOW_THRESH else 0.85)
                lv = spd - d * 0.9 * wall_err
                rv = spd + d * 0.9 * wall_err
                return max(-spd, min(spd, lv)), max(-spd, min(spd, rv))

            kp    = 2.8
            omega = max(-TURN_SPEED, min(TURN_SPEED, kp * err))
            spd   = FORWARD_SPEED * max(0.3, 1.0 - abs(err) / math.pi)
            if front < SLOW_THRESH:
                spd *= 0.55
            return spd - omega * 0.5, spd + omega * 0.5

        # No goal — roam
        spd        = FORWARD_SPEED * (0.6 if front < SLOW_THRESH else 1.0)
        side_steer = max(-1.2, min(1.2, 0.3 * (right - left)))
        return spd - side_steer, spd + side_steer


# ─────────────────────────────────────────────
# STATE WRITER
# ─────────────────────────────────────────────
def write_state(grid, pf, pose, goal, step, nav_state):
    # Bounds check warning
    x, y, _ = pose
    cx, cy  = grid.world_to_cell(x, y)
    if not grid.in_bounds(cx, cy):
        print(f"[WARN] Robot OUT OF GRID: world=({x:.2f},{y:.2f}) cell=({cx},{cy}) — increase GRID_SIZE!")
        sys.stdout.flush()

    state = {
        "step":       step,
        "grid_size":  GRID_SIZE,
        "resolution": GRID_RESOLUTION,
        "map":        grid.to_int8_flat(),
        "pose":       list(pose),
        "particles":  pf.particle_list()[:80],
        "goal":       list(goal) if goal else None,
        "nav_state":  nav_state,
        "timestamp":  time.time()
    }
    try:
        tmp = STATE_FILE + ".tmp"
        with open(tmp, 'w') as f:
            json.dump(state, f)
        os.replace(tmp, STATE_FILE)
    except Exception as e:
        print(f"[SLAM] Write error: {e}")
        sys.stdout.flush()


# ─────────────────────────────────────────────
# MAIN
# ─────────────────────────────────────────────
robot = Robot()
ts    = int(robot.getBasicTimeStep())
dt    = ts / 1000.0

# Motors
lm = robot.getDevice('left wheel motor')
rm = robot.getDevice('right wheel motor')
lm.setPosition(float('inf')); rm.setPosition(float('inf'))
lm.setVelocity(0.0);          rm.setVelocity(0.0)

# LiDAR
lidar = robot.getDevice('LDS-01')
lidar.enable(ts)

# Encoders (optional)
lenc = robot.getDevice('left wheel sensor')
renc = robot.getDevice('right wheel sensor')
has_encoders = False
if lenc and renc:
    try:
        lenc.enable(ts); renc.enable(ts)
        has_encoders = True
        print("[SLAM] Encoders found and enabled")
    except Exception as e:
        print(f"[SLAM] Encoder enable failed ({e}) — using velocity dead-reckoning")
else:
    print("[SLAM] No encoders — using velocity dead-reckoning")
sys.stdout.flush()

# Core objects
grid = OccupancyGrid(GRID_SIZE, GRID_RESOLUTION)
pf   = ParticleFilter(NUM_PARTICLES)
mc   = MotionController()

prev_le = prev_re = 0.0
step_count = 0
replan_ctr = 0
last_lv = last_rv = 0.0

print("[SLAM] Main loop starting — dashboard will receive data shortly")
sys.stdout.flush()

while robot.step(ts) != -1:

    # ── Odometry ──────────────────────────────
    if has_encoders:
        le = lenc.getValue(); re = renc.getValue()
        dl = (le - prev_le) * WHEEL_RADIUS
        dr = (re - prev_re) * WHEEL_RADIUS
        prev_le, prev_re = le, re
        dv     = (dl + dr) / 2.0
        dtheta = (dr - dl) / WHEEL_BASELINE
    else:
        lv_ms  = last_lv * WHEEL_RADIUS
        rv_ms  = last_rv * WHEEL_RADIUS
        dv     = ((lv_ms + rv_ms) / 2.0) * dt
        dtheta = ((rv_ms - lv_ms) / WHEEL_BASELINE) * dt

    # ── LiDAR ─────────────────────────────────
    raw    = lidar.getRangeImage()
    ranges = [r if r != float('inf') else 3.5 for r in raw]
    n      = len(ranges)

    # ── Particle filter ───────────────────────
    pf.predict(dv, dtheta)
    if step_count % 5 == 0:
        pf.update(grid, raw, n_rays=16)
        pf.resample()
    pose = pf.estimate()

    # ── Map update ────────────────────────────
    if step_count % 3 == 0:
        step_r = max(1, n // 48)
        for i in range(0, n, step_r):
            a = pose[2] + (2 * math.pi * i / n) - math.pi
            grid.update_ray(pose[0], pose[1], a, raw[i])

    # ── Frontier planning ─────────────────────
    replan_ctr += 1
    if replan_ctr >= FRONTIER_REPLAN or mc.goal_world is None:
        replan_ctr = 0
        rcx, rcy  = grid.world_to_cell(pose[0], pose[1])
        fronts    = find_frontiers(grid, rcx, rcy)
        if fronts:
            fx, fy = fronts[0]
            gx = (fx - ORIGIN) * GRID_RESOLUTION
            gy = (ORIGIN - fy) * GRID_RESOLUTION
            mc.set_goal(gx, gy)
            print(f"[SLAM] Step {step_count} → goal ({gx:.2f},{gy:.2f}) | {len(fronts)} frontiers")
        else:
            print(f"[SLAM] Step {step_count} — map complete / no frontiers")
        sys.stdout.flush()

    # ── Motion ────────────────────────────────
    lv, rv = mc.compute(pose, raw)
    lv = max(-6.0, min(6.0, lv))
    rv = max(-6.0, min(6.0, rv))
    lm.setVelocity(lv); rm.setVelocity(rv)
    last_lv, last_rv = lv, rv

    # ── Write dashboard state ─────────────────
    if step_count % WRITE_EVERY == 0:
        write_state(grid, pf, pose, mc.goal_world, step_count, mc.state)

    # ── Periodic console log ──────────────────
    if step_count % 80 == 0:
        x, y, th = pose
        print(f"[SLAM] Step {step_count} | ({x:.2f},{y:.2f},{math.degrees(th):.0f}°) | {mc.state}")
        sys.stdout.flush()

    step_count += 1