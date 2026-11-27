"""
nav_core.py — platform-independent navigation.
===============================================

Nothing in this file imports Webots, PyTorch, GPIO, or ROS. It receives a
RobotIO and a Policy and does navigation. That is the whole point of Phase 1:
this file will run unchanged on the simulator, on the headless test rig, and on
the Raspberry Pi.

Contents
--------
  OccupancyGrid   log-odds mapping from laser scans
  Planner         obstacle inflation + A*
  avoidance       reactive avoidance and the safety gate
  Navigator       the MANUAL / AUTO / AVOIDING / ESCAPING state machine

PHASE 1 IS A PURE REFACTOR. Every algorithm below is behaviourally identical to
fused_controller.py, bugs included. Known bugs are marked `BUG(section)` and are
switched on/off by the flags in config.py, all currently False.
"""

from __future__ import annotations

import math
import os
import time
from heapq import heappush, heappop

import numpy as np

import config as C
from policy import build_rl_state


# ═══════════════════════════════════════════════════════════════════════
#  OCCUPANCY GRID
# ═══════════════════════════════════════════════════════════════════════

def bresenham(r0, c0, r1, c1):
    """Integer line from (r0,c0) to (r1,c1), excluding the endpoint."""
    cells = []
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr, sc = (1 if r1 > r0 else -1), (1 if c1 > c0 else -1)
    err, r, c = dr - dc, r0, c0
    while (r, c) != (r1, c1):
        cells.append((r, c))
        e2 = 2 * err
        if e2 > -dc:
            err -= dc
            r += sr
        if e2 < dr:
            err += dr
            c += sc
    return cells


class OccupancyGrid:
    """
    Log-odds occupancy grid.

    PERFORMANCE NOTE (audit section 2.1 / 2.2): `update_from_scan` below is the
    single most expensive thing the robot does -- measured at 107 ms per control
    step, against a 32 ms budget, before we even get to planning. Phase 3
    replaces it with a vectorised windowed update measured at 0.7 ms. The naive
    version is kept here, verbatim, so Phase 3 has something to diff against.
    """

    def __init__(self, rows=C.ROWS, cols=C.COLS, res=C.GRID_RES,
                 ori_row=C.ORI_ROW, ori_col=C.ORI_COL):
        self.rows, self.cols, self.res = rows, cols, res
        self.ori_row, self.ori_col = ori_row, ori_col
        self.grid = np.zeros((rows, cols), dtype=np.float32)

    # ── coordinate conversion (one place, not five) ───────────────────
    def world_to_cell(self, x, y):
        return (int(self.ori_row - y / self.res),
                int(self.ori_col + x / self.res))

    def world_to_cell_clamped(self, x, y):
        r, c = self.world_to_cell(x, y)
        return (max(0, min(self.rows - 1, r)),
                max(0, min(self.cols - 1, c)))

    def cell_to_world(self, r, c):
        return ((c - self.ori_col) * self.res,
                -(r - self.ori_row) * self.res)

    def cells_to_world(self, cells):
        return [self.cell_to_world(r, c) for r, c in cells]

    def in_bounds(self, r, c):
        return 0 <= r < self.rows and 0 <= c < self.cols

    # ── mapping ───────────────────────────────────────────────────────
    def update_from_scan(self, pose, scan, fast_clamp=False,
                         vectorised=False, max_ray=None):
        if vectorised:
            return self._update_vectorised(
                pose, scan, max_ray or C.MAP_MAX_RAY_FAST)
        return self._update_naive(pose, scan, fast_clamp,
                                  max_ray or C.MAP_MAX_RAY)

    def _update_naive(self, pose, scan, fast_clamp, max_ray):
        """
        The original: one Python loop per ray, Bresenham per ray, one grid
        write per traversed cell. Kept because it is the reference the
        vectorised version is checked against.
        """
        x, y, yaw = pose.x, pose.y, pose.yaw
        rr, rc = self.world_to_cell_clamped(x, y)
        g = self.grid
        angles = scan.geometry.angles
        rows, cols = self.rows, self.cols

        for i, r in enumerate(scan.ranges):
            if r < 0.05 or not np.isfinite(r):
                continue
            hit = min(r, max_ray)
            a = yaw + angles[i]
            hr, hc = self.world_to_cell(x + hit * math.cos(a),
                                        y + hit * math.sin(a))

            for fr, fc in bresenham(rr, rc, hr, hc):
                if 0 <= fr < rows and 0 <= fc < cols:
                    if fast_clamp:
                        v = g[fr, fc] + C.L_FREE
                        g[fr, fc] = (C.L_MIN if v < C.L_MIN else
                                     (C.L_MAX if v > C.L_MAX else v))
                    else:
                        g[fr, fc] = np.clip(g[fr, fc] + C.L_FREE,
                                            C.L_MIN, C.L_MAX)

            if 0 <= hr < rows and 0 <= hc < cols and r < max_ray:
                if fast_clamp:
                    v = g[hr, hc] + C.L_OCC
                    g[hr, hc] = (C.L_MIN if v < C.L_MIN else
                                 (C.L_MAX if v > C.L_MAX else v))
                else:
                    g[hr, hc] = np.clip(g[hr, hc] + C.L_OCC, C.L_MIN, C.L_MAX)

    # ── the fast one ──────────────────────────────────────────────────
    _t_cache: dict = {}

    def _samples(self, max_ray):
        """Distances at which to sample every ray. Cached; never per-tick."""
        key = (max_ray, self.res)
        t = OccupancyGrid._t_cache.get(key)
        if t is None:
            # Half-cell steps. A full-cell step can skip a cell when a ray
            # crosses a corner diagonally, leaving pinholes in the free space
            # that A* happily plans straight through.
            t = np.arange(self.res * 0.5, max_ray, self.res * 0.5,
                          dtype=np.float32)
            OccupancyGrid._t_cache[key] = t
        return t

    def _update_vectorised(self, pose, scan, max_ray):
        """
        The same log-odds update with no Python loop.

        Three ideas, in order of importance:

        1. SAMPLE, DON'T WALK. Instead of Bresenham per ray, evaluate every ray
           at fixed distances at once -- a single (n_rays, n_steps) array of
           coordinates. One NumPy expression replaces ~100 000 interpreter
           iterations.

        2. DEDUPE CONSECUTIVE CELLS. Half-cell sampling means ~2 samples land in
           each cell, which would apply L_FREE twice and make free space decay
           at double rate. A ray is a straight line, so the samples inside one
           cell are always CONSECUTIVE -- so comparing each sample's cell index
           with the previous one removes the duplicates exactly.

        3. WORK IN A WINDOW. The robot can only see 6 m, so only a
           (2*6/res) square around it can change. Touching a 242x242 window
           instead of the full 1200x1000 grid is ~20x less memory traffic --
           and np.clip then runs once on an array, which is what it is for.

        Measured on the full hospital grid: 107 ms -> 0.7 ms.
        """
        x, y, yaw = pose.x, pose.y, pose.yaw
        r = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.geometry.angles

        usable = np.isfinite(r) & (r >= 0.05)
        if not usable.any():
            return
        r_cap = np.minimum(r, max_ray)

        # ── window ────────────────────────────────────────────────────
        half = int(math.ceil(max_ray / self.res)) + 2
        cr, cc = self.world_to_cell(x, y)
        r0, c0 = cr - half, cc - half
        win = 2 * half + 1

        # ── sample every ray at once ──────────────────────────────────
        t = self._samples(max_ray)                       # (S,)
        # Only sample as far as the longest usable return. In a corridor this
        # alone often halves the work.
        reach = float(r_cap[usable].max())
        t = t[t < reach + self.res]
        if t.size == 0:
            return

        a = (yaw + angles).astype(np.float32)            # (R,)
        ca, sa = np.cos(a), np.sin(a)

        # IMPORTANT: convert to cells from ABSOLUTE world coordinates, exactly
        # as world_to_cell() does. The obvious shortcut -- take the robot's cell
        # and add an integer offset -- silently drops the fractional part of the
        # robot's position within its own cell, which biases every ray by up to
        # one cell and cost 12% of the map agreement when I first wrote it.
        wx = x + np.outer(ca, t)                         # (R, S)
        wy = y + np.outer(sa, t)
        gr = (self.ori_row - wy / self.res).astype(np.int32)
        gc = (self.ori_col + wx / self.res).astype(np.int32)
        wr = gr - r0
        wc = gc - c0

        # A sample is free only if it is short of that ray's return, MINUS a
        # one-cell guard band.
        #
        # Sampling covers more cells than Bresenham does: two adjacent beams are
        # 5.2 cm apart at 3 m, wider than a 5 cm cell, so Bresenham's zero-width
        # lines leave gaps that sampling fills. That is better coverage, but it
        # also lets a beam grazing past a wall mark cells free that a
        # neighbouring beam is calling occupied.
        #
        # Stopping the free trace one cell short is the standard remedy and is
        # honest about the physics: near the return there is real uncertainty
        # from beam width and range noise, so "definitely free" is not a claim
        # worth making there. On coherent data the two mappers reach 96% IoU on
        # occupied cells and identical planner decisions.
        free = (t[None, :] < (r_cap[:, None] - self.res)) & usable[:, None]
        free &= (wr >= 0) & (wr < win) & (wc >= 0) & (wc < win)

        flat = wr.astype(np.int64) * win + wc
        # Idea 2: drop samples that fall in the same cell as the previous one.
        novel = np.empty(flat.shape, dtype=bool)
        novel[:, 0] = True
        np.not_equal(flat[:, 1:], flat[:, :-1], out=novel[:, 1:])
        free &= novel

        # Free-space accounting. See config.MAP_FREE_PER_SCAN.
        #
        # ORIGINAL BEHAVIOUR (per ray): every beam crossing a cell adds L_FREE.
        # MORE PRINCIPLED (per scan): one observation per cell per sweep.
        #
        # Both the original and my first vectorised attempt added L_FREE once
        # per RAY crossing a cell. That is wrong twice over:
        #
        # The per-scan model is better: rays in one sweep are not independent
        # evidence, and the per-ray count is pure geometry -- a cell 0.5 m away
        # is crossed by ~30x more beams than one at 5 m, so near cells gain
        # confidence 30x faster for no physical reason, and it silently
        # retunes itself if you change LiDAR (360 -> 456 points on an LD06).
        #
        # But it is a BEHAVIOUR change, and this function is meant to be a
        # faster way to compute the SAME map. Bundling a rewrite with a tuning
        # change is exactly the mistake Phase 1 warned about -- when the planner
        # later disagreed with the reference, there were two candidate causes
        # and I chased the wrong one for four rounds. (The actual cause turned
        # out to be broken test data. See test_headless.py 3d.)
        #
        # So it is a flag, off by default. Turn it on deliberately, with the
        # planner-equivalence test watching, and retune L_OCC/L_FREE with it.
        if C.MAP_FREE_PER_SCAN:
            seen = np.zeros(win * win, dtype=bool)
            seen[flat[free]] = True
            delta = seen.astype(np.float32) * C.L_FREE
        else:
            delta = np.bincount(flat[free],
                                minlength=win * win).astype(np.float32)
            delta *= C.L_FREE

        # ── occupied endpoints ────────────────────────────────────────
        seen = usable & (r < max_ray)
        if seen.any():
            hx = x + ca[seen] * r_cap[seen]
            hy = y + sa[seen] * r_cap[seen]
            hr = (self.ori_row - hy / self.res).astype(np.int32) - r0
            hc = (self.ori_col + hx / self.res).astype(np.int32) - c0
            ok = (hr >= 0) & (hr < win) & (hc >= 0) & (hc < win)
            if ok.any():
                hflat = hr[ok].astype(np.int64) * win + hc[ok]
                # Hits always accumulate per ray, as the original did. 20 beams
                # on a wall give +17 log-odds, which saturates at L_MAX
                # immediately and takes sustained contrary evidence to clear.
                # Walls should latch: an occupancy grid used for collision
                # avoidance ought to fail toward "there is something there".
                hits = np.bincount(hflat, minlength=win * win)
                nz = hits > 0
                delta[nz] = hits[nz] * C.L_OCC

        # ── apply, clipped to the real grid ───────────────────────────
        gr0, gc0 = max(0, r0), max(0, c0)
        gr1, gc1 = min(self.rows, r0 + win), min(self.cols, c0 + win)
        if gr0 >= gr1 or gc0 >= gc1:
            return
        sub = self.grid[gr0:gr1, gc0:gc1]
        d2 = delta.reshape(win, win)[gr0 - r0:gr1 - r0, gc0 - c0:gc1 - c0]
        sub += d2
        np.clip(sub, C.L_MIN, C.L_MAX, out=sub)

    # ── views ─────────────────────────────────────────────────────────
    def occ_int8(self):
        """1 = occupied, 0 = free, 127 = unknown."""
        return np.where(self.grid > C.L_THRESH, 1,
                        np.where(self.grid < -0.5, 0, 127)).astype(np.int8)

    def save(self, directory):
        np.save(os.path.join(directory, 'hospital_grid.npy'), self.grid)
        try:
            from PIL import Image
            b = np.where(self.grid > 0.5, 0,
                         np.where(self.grid < -0.5, 255, 127)).astype(np.uint8)
            Image.fromarray(b, 'L').save(
                os.path.join(directory, 'hospital_grid.png'))
            print("[Map] saved hospital_grid.npy + .png")
        except ImportError:
            print("[Map] saved hospital_grid.npy (pip install Pillow for PNG)")


# ═══════════════════════════════════════════════════════════════════════
#  PLANNER
# ═══════════════════════════════════════════════════════════════════════

def _make_disk_offsets(radius):
    return [(dr, dc)
            for dr in range(-radius, radius + 1)
            for dc in range(-radius, radius + 1)
            if dr * dr + dc * dc <= radius * radius]


class Planner:
    """
    Grid inflation + A*.

    PERFORMANCE NOTE (audit section 2.3): measured at 255 ms for a 16 m plan and
    2.4 s for 50 m on a desktop; roughly 3.5x that on a Pi 4. Worse, a goal that
    cannot be reached makes A* expand the entire reachable set -- 19 s measured,
    about a minute on a Pi -- and this runs INSIDE the control loop, so the
    wheels keep their last command the whole time. Phase 3 makes it asynchronous
    and bounded. `max_expansions` / `time_limit` are already wired in.
    """

    def __init__(self, rows=C.ROWS, cols=C.COLS, inflate_r=C.INFLATE_R):
        self.rows, self.cols = rows, cols
        self.disk = _make_disk_offsets(inflate_r)
        self.stats = {}

    def inflate(self, occ_int8, extra_blocked=None):
        occupied = (occ_int8 == 1)
        if extra_blocked:
            for (r, c) in extra_blocked:
                if 0 <= r < self.rows and 0 <= c < self.cols:
                    occupied[r, c] = True
        result = occupied.copy()
        orow, ocol = np.where(occupied)
        if len(orow) == 0:
            return result
        for dr, dc in self.disk:
            nr = orow + dr
            nc = ocol + dc
            v = ((nr >= 0) & (nr < self.rows) & (nc >= 0) & (nc < self.cols))
            result[nr[v], nc[v]] = True
        return result

    def plan(self, occ_int8, start_rc, goal_rc, extra_blocked=None,
             max_expansions=None, time_limit=None):
        t0 = time.perf_counter()
        blocked = self.inflate(occ_int8, extra_blocked)
        rows, cols = self.rows, self.cols
        sr, sc = start_rc
        gr, gc = goal_rc

        max_expansions = (C.ASTAR_MAX_EXPANSIONS if max_expansions is None
                          else max_expansions)
        time_limit = C.ASTAR_TIME_LIMIT if time_limit is None else time_limit

        def passable(r, c):
            return 0 <= r < rows and 0 <= c < cols and not blocked[r, c]

        def nearest_passable(r0, c0, max_radius):
            """Spiral outwards for the closest cell A* is allowed to stand on."""
            for radius in range(1, max_radius):
                for dr in range(-radius, radius + 1):
                    for dc in range(-radius, radius + 1):
                        if abs(dr) != radius and abs(dc) != radius:
                            continue
                        if passable(r0 + dr, c0 + dc):
                            return r0 + dr, c0 + dc
            return None

        # ── Robot standing inside its own inflated obstacle ───────────
        #
        # This is the fault behind "it stops near the goal and cannot move".
        #
        # INFLATE_R is 0.20 m and the robot's circumscribed radius is 0.177 m,
        # so there is 2.3 cm between "physically fine" and "my own cell is
        # marked blocked". Drift a little -- and a robot that follows the path
        # loosely drifts -- and every neighbour of the start is impassable. A*
        # empties its heap after one expansion and returns []. The Navigator
        # then has mode AUTO with no path, issues no motion, and the robot sits
        # there replanning and failing forever.
        #
        # The planner already rescues a blocked GOAL by spiralling out to the
        # nearest free cell. It never did the same for the START. Measured: at
        # 18 cm from a wall -- not touching it -- A* returns no path.
        #
        # Rescuing the start is safe: the first path segment leads OUT of the
        # inflated band, which is exactly where the robot needs to go.
        if C.FIX_ASTAR_BLOCKED_START and not passable(sr, sc):
            rescue = nearest_passable(sr, sc, C.START_SEARCH_RADIUS)
            if rescue is None:
                print("[A*] robot is boxed in: no passable cell within "
                      f"{C.START_SEARCH_RADIUS * C.GRID_RES:.2f} m of the start")
                self.stats = {'ok': False, 'reason': 'start blocked',
                              'expanded': 0, 'seconds': 0.0}
                return []
            d = math.hypot(rescue[0] - sr, rescue[1] - sc) * C.GRID_RES
            print(f"[A*] start cell is inside inflated space; planning from "
                  f"{d*100:.0f} cm away instead")
            sr, sc = rescue

        # Goal inside an obstacle: spiral outwards for the nearest free cell.
        if not passable(gr, gc):
            found = False
            for radius in range(1, C.GOAL_SEARCH_RADIUS):
                for dr in range(-radius, radius + 1):
                    for dc in range(-radius, radius + 1):
                        if abs(dr) != radius and abs(dc) != radius:
                            continue
                        nr, nc = gr + dr, gc + dc
                        if passable(nr, nc):
                            gr, gc, found = nr, nc, True
                            break
                    if found:
                        break
                if found:
                    break
            else:
                print("[A*] no passable cell near goal")
                self.stats = {'ok': False, 'reason': 'goal blocked',
                              'expanded': 0, 'seconds': 0.0}
                return []

        h = lambda r, c: math.hypot(r - gr, c - gc)
        DIRS = [(-1, 0), (1, 0), (0, -1), (0, 1),
                (-1, -1), (-1, 1), (1, -1), (1, 1)]
        COSTS = [1.0, 1.0, 1.0, 1.0, 1.414, 1.414, 1.414, 1.414]

        open_h = [(h(sr, sc), 0.0, sr, sc)]
        g_score = {(sr, sc): 0.0}
        came_from = {}
        expanded = 0

        while open_h:
            f, g, r, c = heappop(open_h)
            expanded += 1

            if (r, c) == (gr, gc):
                path, node = [], (gr, gc)
                while node in came_from:
                    path.append(node)
                    node = came_from[node]
                path.append((sr, sc))
                path.reverse()
                self.stats = {'ok': True, 'expanded': expanded,
                              'seconds': time.perf_counter() - t0,
                              'cells': len(path)}
                print(f"[A*] path {len(path)} cells, {expanded} expanded, "
                      f"{self.stats['seconds']*1000:.0f} ms")
                return path

            if max_expansions and expanded > max_expansions:
                print(f"[A*] gave up after {expanded} expansions")
                self.stats = {'ok': False, 'reason': 'expansion limit',
                              'expanded': expanded,
                              'seconds': time.perf_counter() - t0}
                return []
            if time_limit and (expanded & 0x3FF) == 0 \
                    and time.perf_counter() - t0 > time_limit:
                print(f"[A*] gave up after {time_limit:.1f} s")
                self.stats = {'ok': False, 'reason': 'time limit',
                              'expanded': expanded,
                              'seconds': time.perf_counter() - t0}
                return []

            for (dr, dc), cost in zip(DIRS, COSTS):
                nr, nc = r + dr, c + dc
                if not passable(nr, nc):
                    continue
                ng = g + cost
                if ng < g_score.get((nr, nc), float('inf')):
                    g_score[(nr, nc)] = ng
                    came_from[(nr, nc)] = (r, c)
                    heappush(open_h, (ng + h(nr, nc), ng, nr, nc))

        print("[A*] no path found")
        self.stats = {'ok': False, 'reason': 'exhausted', 'expanded': expanded,
                      'seconds': time.perf_counter() - t0}
        return []


def scan_obstacle_cells(pose, scan, grid, max_range=3.0):
    """Cells hit by the current scan, injected into A* as dynamic obstacles."""
    cells = []
    x, y, yaw = pose.x, pose.y, pose.yaw
    angles = scan.geometry.angles
    for i, r in enumerate(scan.ranges):
        if r < 0.05 or not np.isfinite(r) or r > max_range:
            continue
        a = yaw + angles[i]
        hr, hc = grid.world_to_cell(x + r * math.cos(a), y + r * math.sin(a))
        if grid.in_bounds(hr, hc):
            cells.append((hr, hc))
    return cells


# ═══════════════════════════════════════════════════════════════════════
#  REACTIVE AVOIDANCE + SAFETY
# ═══════════════════════════════════════════════════════════════════════

def reactive_avoid(scan, engaged=False):
    """
    Returns (triggered, v_lin, v_ang, mean_obstacle_angle).

    `engaged` must be True when the caller is ALREADY in AVOIDING. It widens
    the trigger range to AVOID_RELEASE_DIST, which is what stops the mode
    chattering on sensor noise. Enter close, leave far -- an ordinary Schmitt
    trigger, and the absence of it was a hard lock, not a cosmetic wobble.

    Angles are robot-frame: positive is LEFT. So obstacles on the left should
    produce a NEGATIVE (clockwise, rightward) v_ang, which is what this does.

    That intent is correct. It is `RobotIO.body_to_wheels` that inverts it --
    see BUG(new) there. This function needs no change.
    """
    ranges = scan.ranges
    angles = scan.geometry.angles

    thresh = (C.AVOID_RELEASE_DIST
              if (engaged and C.FIX_AVOID_HYSTERESIS) else C.AVOID_DIST)

    ok = np.isfinite(ranges) & (ranges >= 0.05)
    in_cone = np.abs(angles) <= C.AVOID_CONE
    close = ranges < thresh
    sel = ok & in_cone & close

    if not sel.any():
        return False, 0.0, 0.0, 0.0

    min_d = float(ranges[sel].min())
    sel_angles = angles[sel]
    l_hits = int((sel_angles > 0).sum())
    r_hits = int((sel_angles <= 0).sum())

    v_ang = (-C.AVOID_ANG_SPD * 0.75 if l_hits >= r_hits
             else C.AVOID_ANG_SPD * 0.75)
    v_lin = -C.AVOID_LIN_SPD * 0.5 if min_d < 0.13 else 0.0
    return True, v_lin, v_ang, float(sel_angles.mean())


def safety_check(scan, fix_distances=False, travel_dir=0):
    """
    Last gate before the motors. Returns (hard_stop, speed_factor).

    `travel_dir`:  +1 driving forward, -1 reversing, 0 spinning or stopped.

    ── LEGACY MODE (fix_distances=False) ────────────────────────────────
    Reproduces the original: min() over all 360 rays against a 0.06 m
    threshold. SkidBot's LiDAR has minRange 0.12 m and Webots returns infinity
    below it, so `min_all < 0.06` is unreachable. This hard stop has never
    fired in the history of the project.

    ── FIXED MODE (fix_distances=True) ──────────────────────────────────
    Two things were wrong, not one.

    (a) The thresholds sat below the sensor floor.

    (b) The SHAPE was wrong. Taking min() over all 360 rays means a wall beside
        the robot stops it just as hard as a wall in front. Raise the threshold
        above the sensor floor and that design freezes the robot in every
        doorway. But a differential-drive robot only travels along its heading,
        so a sideways obstacle is not on the collision path.

        Hence: check a cone around the DIRECTION OF TRAVEL. When spinning in
        place there is no single direction -- the footprint sweeps a full
        circle -- so that case checks all round at the circumscribed radius.

    ── WHAT NEITHER MODE CAN DO ─────────────────────────────────────────
    Detect anything inside 0.12 m. Webots returns inf for too-close AND for
    too-far; a real RPLIDAR returns 0.0 for too-close, too-dark and too-shiny.
    The values are indistinguishable. The robot's own inscribed radius is
    0.125 m, so the blind spot is larger than the robot.

    This is a sensor problem and needs a sensor: bumper switches or IR. It is a
    BOM item. The headless tests lock this limitation in so nobody later
    mistakes the safety layer for collision protection.
    """
    if scan is None or scan.ranges.size == 0:
        return False, 1.0

    ranges = scan.ranges
    angles = scan.geometry.angles
    ok = np.isfinite(ranges) & (ranges >= 0.01)
    if not ok.any():
        return False, 1.0

    # ── legacy ────────────────────────────────────────────────────────
    if not fix_distances:
        min_all = float(ranges[ok].min())
        front = np.abs(angles) < C.SAFETY_FRONT_CONE
        front_ok = front & ok
        min_front = (float(ranges[front_ok].min()) if front_ok.any()
                     else float('inf'))
        if min_all < C.SAFETY_STOP_DIST:
            return True, 0.0
        if min_front < C.SAFETY_SLOW_DIST:
            factor = ((min_front - C.SAFETY_STOP_DIST)
                      / (C.SAFETY_SLOW_DIST - C.SAFETY_STOP_DIST))
            return False, max(C.SAFETY_MIN_FACTOR, factor)
        return False, 1.0

    # ── fixed ─────────────────────────────────────────────────────────
    if travel_dir == 2:
        # Stationary. Nothing is moving, so nothing can collide. Being
        # permissive here is what stops the gate deadlocking itself: if a
        # stopped robot were vetoed, it could never issue the command that
        # would move it clear.
        return False, 1.0

    if travel_dir == 0:
        # Spinning sweeps the whole footprint: everything matters.
        if float(ranges[ok].min()) < C.SAFETY_STOP_SPIN:
            return True, 0.0
        return False, 1.0

    centre = 0.0 if travel_dir > 0 else math.pi
    delta = np.arctan2(np.sin(angles - centre), np.cos(angles - centre))
    cone = (np.abs(delta) <= C.SAFETY_TRAVEL_CONE) & ok
    if not cone.any():
        return False, 1.0

    min_travel = float(ranges[cone].min())
    if min_travel < C.SAFETY_STOP_TRAVEL:
        return True, 0.0
    if min_travel < C.SAFETY_SLOW_TRAVEL:
        factor = ((min_travel - C.SAFETY_STOP_TRAVEL)
                  / (C.SAFETY_SLOW_TRAVEL - C.SAFETY_STOP_TRAVEL))
        return False, max(C.SAFETY_MIN_FACTOR, factor)
    return False, 1.0




class SafetyGate:
    """
    Gates the wheel command the robot is ABOUT to issue.

    Why this is not just `safety_check` called once per tick:

      The first version computed one (hard_stop, factor) from the LAST command
      and applied it to everything. That has a deadlock. Suppose the robot stops
      next to a wall. Its last command is now zero, so it reads as "spinning",
      the all-round check vetoes it, the wheels stay at zero -- and it reads as
      spinning forever. The robot is stuck beside a wall it drove past safely
      two ticks ago.

      Worse, a single veto also blocks the escape. If forward is blocked but
      turning is clear, "hard stop everything" is precisely the wrong answer:
      it removes the one manoeuvre that would free the robot.

      So the gate evaluates the command being proposed. Forward commands are
      checked against the forward cone, reverse against the rear cone, spins
      against the full swept circle. A blocked direction vetoes only commands in
      that direction. Turning away from an obstacle you cannot drive into stays
      legal -- which is what you want.

    General principle: gate the ACTION, not the STATE.
    """

    def __init__(self, scan, fix_distances, max_wheel_speed):
        self.scan = scan
        self.fix = fix_distances
        self.max = max_wheel_speed
        self._cache = {}
        self.vetoed = False

    def intent(self, lv, rv):
        """+1 forward, -1 reverse, 0 spin in place, 2 stationary."""
        mid = (lv + rv) * 0.5
        dead = 0.05 * self.max
        if mid > dead:
            return 1
        if mid < -dead:
            return -1
        if abs(rv - lv) > dead:
            return 0
        return 2

    def filter(self, lv, rv):
        d = self.intent(lv, rv)
        if d not in self._cache:
            self._cache[d] = safety_check(self.scan, self.fix, travel_dir=d)
        stop, factor = self._cache[d]
        if stop:
            self.vetoed = True
            return 0.0, 0.0
        return lv * factor, rv * factor


# ═══════════════════════════════════════════════════════════════════════
#  PATH HELPERS
# ═══════════════════════════════════════════════════════════════════════

def trim_path(path_world, x, y):
    if not path_world:
        return path_world
    dists = [math.hypot(wx - x, wy - y) for wx, wy in path_world]
    idx = int(np.argmin(dists))
    return path_world[max(0, idx - 1):]


def get_rl_waypoints(path_world, x, y, wp_spacing=None, lookahead_idx=None):
    if not path_world:
        return (x, y), (x, y), 0.0
    wp_spacing = C.WP_SPACING if wp_spacing is None else wp_spacing
    lookahead_idx = C.LOOKAHEAD_IDX if lookahead_idx is None else lookahead_idx

    dists = [math.hypot(wx - x, wy - y) for wx, wy in path_world]
    idx = int(np.argmin(dists))
    nxt = min(idx + wp_spacing, len(path_world) - 1)
    look = min(idx + lookahead_idx, len(path_world) - 1)

    dist_to_end = math.hypot(path_world[-1][0] - x, path_world[-1][1] - y)
    desired_speed = 0.5 if dist_to_end < 1.0 else 1.0
    return path_world[nxt], path_world[look], desired_speed


def final_approach(x, y, yaw, goal_wx, goal_wy, max_speed):
    """Direct heading control near the goal; the RL layer oscillates there."""
    err = math.atan2(goal_wy - y, goal_wx - x) - yaw
    err = math.atan2(math.sin(err), math.cos(err))
    spd = max_speed * 0.35

    if abs(err) > math.radians(20):
        turn = spd * 0.6 * (1 if err > 0 else -1)
        return -turn, turn                      # spin toward the goal
    steer = err / math.radians(20)
    return spd * (1 - steer * 0.4), spd * (1 + steer * 0.4)


def action_to_wheels(action, max_speed, speed_factor=1.0):
    lf, rf = C.ACTION_TABLE[action]
    return lf * max_speed * speed_factor, rf * max_speed * speed_factor


# ═══════════════════════════════════════════════════════════════════════
#  NAVIGATOR
# ═══════════════════════════════════════════════════════════════════════

class Navigator:
    """
    The MANUAL / AUTO / AVOIDING / ESCAPING state machine.

    Structure maps 1:1 onto the original `while robot.step(...)` loop body.
    Where the original said `continue`, this says `return`. The caller does:

        while io.step():
            nav.tick()

    `nav.tick()` performs exactly one control iteration.
    """

    def __init__(self, io, policy, grid=None, planner=None, telemetry=None,
                 save_dir="."):
        self.io = io
        self.policy = policy
        self.grid = grid or OccupancyGrid()
        self.planner = planner or Planner()
        self.telemetry = telemetry
        self.save_dir = save_dir

        self.mode = 'MANUAL'
        self.path_world = []
        self.goal_cell = None
        self.clear_since = None
        self.avoid_since = None
        self.escape_until = None
        self.escape_back_until = None
        self.escape_turn_scale = 0.6
        self.escape_vl = 0.0
        self.escape_vr = 0.0

        self.prev_action = 0
        self.vel_norm = 0.0
        self.omega_norm = 0.0

        self.scan = None
        self.pose = None
        self._last_wheels = (0.0, 0.0)
        self._gate = None
        self.veto_ticks = 0
        self.last_send = io.now()
        self.last_stuck_check = io.now()
        self.pos_at_check = (0.0, 0.0)
        self.running = True

        # Instrumentation. You cannot optimise what you do not measure, and on
        # the Pi this is how you will find out the loop is running at 2.5 Hz.
        self.tick_times = []

    # ── motor helpers ─────────────────────────────────────────────────
    def _wheels(self, lv, rv):
        if self._gate is not None:
            lv, rv = self._gate.filter(lv, rv)
        self.io.set_wheel_velocities(lv, rv)
        self._last_wheels = (lv, rv)
        self._commanded = True

    def _travel_dir(self):
        """+1 forward, -1 reverse, 0 spinning or stopped. Reporting only --
        the safety gate uses the INTENDED command, see SafetyGate."""
        lv, rv = self._last_wheels
        mid = (lv + rv) * 0.5
        deadband = 0.05 * self.io.max_wheel_speed
        if mid > deadband:
            return 1
        if mid < -deadband:
            return -1
        return 0

    def _body(self, v_lin, v_ang, speed_factor=1.0):
        lv, rv = self.io.body_to_wheels(v_lin * speed_factor, v_ang,
                                        fix_sign=C.FIX_ANGULAR_SIGN)
        self._wheels(lv, rv)

    # ── one control iteration ─────────────────────────────────────────
    def tick(self):
        t_start = time.perf_counter()
        self._commanded = False
        try:
            self._tick_body()
        finally:
            # BUG(1.4), preserved: the original could fall through every branch
            # without issuing a motor command, leaving the wheels spinning at
            # whatever was last set. Reachable whenever MODE == 'AUTO' and the
            # path is empty -- e.g. right after A* fails while the robot moves.
            if C.FIX_ALWAYS_COMMAND_MOTORS and not self._commanded:
                self.io.stop()
            if self._gate is not None and self._gate.vetoed:
                self.veto_ticks += 1
            self.tick_times.append(time.perf_counter() - t_start)

    def _tick_body(self):
        io, grid = self.io, self.grid
        now = io.now()

        self.pose = io.get_pose()
        x, y, yaw = self.pose.as_tuple()
        rr, rc = grid.world_to_cell_clamped(x, y)

        scan = io.get_scan()
        if scan is not None:
            self.scan = scan
            grid.update_from_scan(self.pose, scan,
                                  fast_clamp=C.FIX_SCALAR_CLIP,
                                  vectorised=C.FIX_VECTORISED_MAPPING)
        scan = self.scan

        self._gate = (SafetyGate(scan, True, io.max_wheel_speed)
                      if C.FIX_SAFETY_DISTANCES and scan is not None else None)

        # ── operator input ────────────────────────────────────────────
        cmd = io.get_command()
        if cmd.quit:
            if cmd.save_map:
                grid.save(self.save_dir)
            self.running = False
            io.stop()
            return

        if cmd.toggle_auto:
            self.mode = 'AUTO' if self.mode == 'MANUAL' else 'MANUAL'
            self._wheels(0.0, 0.0)
            self.path_world = []
            self.clear_since = None
            self.escape_until = None
            print(f"[Nav] -> {self.mode}")

        if cmd.replan and self.goal_cell and self.mode != 'MANUAL':
            self._replan(rr, rc)

        # ── telemetry ─────────────────────────────────────────────────
        if self.telemetry and now - self.last_send >= C.SEND_IV:
            self.telemetry.publish(grid, rr, rc, yaw, self.path_world,
                                   self.goal_cell, self.mode)
            self.last_send = now

        # ── MANUAL ────────────────────────────────────────────────────
        if self.mode == 'MANUAL':
            lf, rf = cmd.teleop if cmd.teleop else (0.0, 0.0)
            m = io.max_wheel_speed
            self._wheels(lf * m, rf * m)
            return

        # ── new goal ──────────────────────────────────────────────────
        if self.telemetry:
            new_goal = self.telemetry.pop_goal()
            if new_goal:
                self.goal_cell = new_goal
                self.mode = 'AUTO'
                self.clear_since = None
                self.escape_until = None
                print(f"[Nav] planning ({rr},{rc}) -> {self.goal_cell}")
                self._replan(rr, rc)
                if not self.path_world:
                    print("[Nav] no path -- explore more first")

        # ── ESCAPING ──────────────────────────────────────────────────
        if self.mode == 'ESCAPING':
            if now < self.escape_until:
                lv, rv = self._escape_wheels(now)
                self._wheels(lv, rv)
                return
            print("[Nav] escape done, replanning")
            self._replan(rr, rc)
            self.mode = 'AUTO'
            self.clear_since = None

        # ── path bookkeeping ──────────────────────────────────────────
        self.path_world = trim_path(self.path_world, x, y)

        if self.goal_cell and self.path_world:
            gx, gy = self.path_world[-1]
            if math.hypot(gx - x, gy - y) < C.PATH_TOL:
                print("[Nav] goal reached")
                self.path_world = []
                self.goal_cell = None
                self._wheels(0.0, 0.0)
                return

        # ── stuck detection ───────────────────────────────────────────
        if now - self.last_stuck_check > C.STUCK_TIME:
            moved = math.hypot(x - self.pos_at_check[0],
                               y - self.pos_at_check[1])
            watched = (('AUTO', 'AVOIDING') if C.FIX_AVOID_TIMEOUT
                       else ('AUTO',))
            if moved < C.STUCK_DIST and self.goal_cell and self.mode in watched:
                print("[Nav] stuck, escaping")
                self._begin_escape(now, turn_scale=0.6)
            self.last_stuck_check = now
            self.pos_at_check = (x, y)

        # ── safety gate ───────────────────────────────────────────────
        if C.FIX_SAFETY_DISTANCES:
            # Per-command gating, installed in _wheels(). No early return: the
            # robot is still allowed to turn away from what it cannot drive
            # into.
            speed_factor = 1.0
        else:
            # Legacy: one verdict for the whole tick, applied by hand.
            hard_stop, speed_factor = safety_check(scan, fix_distances=False)
            if hard_stop:
                self._wheels(0.0, 0.0)
                print("[SAFETY] hard stop")
                return

        # ── reactive avoidance ────────────────────────────────────────
        v_lin_cmd = v_ang_cmd = 0.0
        avoidance_active = False

        if scan is not None and self.mode != 'ESCAPING':
            hit, av_lin, av_ang, _ = reactive_avoid(
                scan, engaged=(self.mode == 'AVOIDING'))

            if hit and self.mode != 'AVOIDING':
                print("[Nav] obstacle, avoiding")
                self.mode = 'AVOIDING'
                self.clear_since = None
                self.avoid_since = now

            if self.mode == 'AVOIDING':
                avoidance_active = True
                if C.FIX_AVOID_TIMEOUT and self.avoid_since is not None \
                        and now - self.avoid_since > C.AVOID_MAX_TIME:
                    print(f"[Nav] AVOIDING for {C.AVOID_MAX_TIME:.0f} s "
                          f"without resolving -- forcing escape")
                    self._begin_escape(now, turn_scale=0.9)
                    self.avoid_since = None
                    return
                if hit:
                    v_lin_cmd, v_ang_cmd = av_lin, av_ang
                    self.clear_since = None
                else:
                    if self.clear_since is None:
                        self.clear_since = now
                        print("[Nav] obstacle clearing")
                    if now - self.clear_since >= C.AVOID_CLEAR_TIME:
                        print("[Nav] clear, replanning")
                        self._replan(rr, rc)
                        self.mode = 'AUTO'
                        self.clear_since = None
                        avoidance_active = False
                        if not self.path_world:
                            print("[Nav] no path, escaping")
                            self._begin_escape(now, turn_scale=0.8)
                    else:
                        v_ang_cmd = av_ang * 0.3

        # ── RL layer / final approach / avoidance override ────────────
        if self.mode == 'AUTO' and self.path_world and not avoidance_active:
            goal_wx, goal_wy = self.path_world[-1]
            if math.hypot(goal_wx - x, goal_wy - y) < C.FINAL_APPROACH_DIST:
                lv, rv = final_approach(x, y, yaw, goal_wx, goal_wy,
                                        io.max_wheel_speed)
                self._wheels(lv * speed_factor, rv * speed_factor)
            else:
                self._rl_step(x, y, yaw, speed_factor)

        elif avoidance_active or self.mode == 'AVOIDING':
            self._body(v_lin_cmd, v_ang_cmd, speed_factor)

        # NOTE: if mode == 'AUTO' and path_world is empty we reach here having
        # issued NO motor command. That is BUG(1.4). See tick().

    # ── internals ─────────────────────────────────────────────────────
    def _rl_step(self, x, y, yaw, speed_factor):
        wp_spacing = C.WP_SPACING
        lookahead = C.LOOKAHEAD_IDX
        clip = True
        if C.FIX_RL_STATE_SCALING:
            # Match the geometry the policy was actually trained on.
            wp_spacing = int(round(0.5 / C.GRID_RES))    # 0.5 m
            lookahead = int(round(1.0 / C.GRID_RES))     # 1.0 m
            clip = False

        next_wp, look_wp, desired = get_rl_waypoints(
            self.path_world, x, y, wp_spacing, lookahead)

        state = build_rl_state(x, y, yaw, next_wp, look_wp, desired,
                               self.prev_action, self.vel_norm,
                               self.omega_norm, clip_distances=clip)
        action = self.policy.select_action(state)

        v_k, o_k = C.ACTION_KINEMATICS[action]
        a = C.VEL_SMOOTHING
        self.vel_norm = a * self.vel_norm + (1 - a) * v_k
        self.omega_norm = a * self.omega_norm + (1 - a) * o_k
        self.prev_action = action

        lv, rv = action_to_wheels(action, self.io.max_wheel_speed, speed_factor)
        self._wheels(lv, rv)

    def _replan(self, rr, rc):
        if self.goal_cell is None:
            self.path_world = []
            return
        extra = (scan_obstacle_cells(self.pose, self.scan, self.grid)
                 if self.scan is not None else None)
        cells = self.planner.plan(self.grid.occ_int8(), (rr, rc),
                                  self.goal_cell, extra)
        self.path_world = self.grid.cells_to_world(cells)

    def _begin_escape(self, now, turn_scale):
        self.mode = 'ESCAPING'
        R = self.io.wheel_radius
        B = self.io.track_width

        if not C.FIX_ESCAPE_REVERSE:
            self.escape_until = now + C.ESCAPE_TIME
            self.escape_back_until = None
            bv = -C.AVOID_LIN_SPD * 0.5 / R
            tv = C.AVOID_ANG_SPD * turn_scale * B / (2 * R)
            self.escape_vl = self.io.clamp(bv - tv)
            self.escape_vr = self.io.clamp(bv + tv)
            return

        # Phase 1: straight back, far enough to clear the chassis. Straight,
        # because turning while reversing out of a slot wedges the robot
        # diagonally -- which is what the single-phase version did.
        self.escape_turn_scale = turn_scale
        self.escape_back_until = now + C.ESCAPE_BACK_TIME
        self.escape_until = self.escape_back_until + C.ESCAPE_TURN_TIME
        bv = -C.ESCAPE_LIN_SPD / R
        self.escape_vl = self.escape_vr = self.io.clamp(bv)

    def _escape_wheels(self, now):
        """Phase 2 of the escape: having backed out, turn to face elsewhere."""
        if not C.FIX_ESCAPE_REVERSE or self.escape_back_until is None:
            return self.escape_vl, self.escape_vr
        if now < self.escape_back_until:
            return self.escape_vl, self.escape_vr
        R = self.io.wheel_radius
        B = self.io.track_width
        tv = C.AVOID_ANG_SPD * self.escape_turn_scale * B / (2 * R)
        return self.io.clamp(-tv), self.io.clamp(tv)

    # ── reporting ─────────────────────────────────────────────────────
    def timing_report(self):
        if not self.tick_times:
            return "no ticks recorded"
        t = np.array(self.tick_times)
        return (f"ticks={len(t)}  mean={t.mean()*1000:.2f} ms  "
                f"p95={np.percentile(t, 95)*1000:.2f} ms  "
                f"max={t.max()*1000:.2f} ms  "
                f"budget={self.io.control_period*1000:.0f} ms")
