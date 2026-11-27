"""
nav.py -- mapping, planning, safety and control. No Webots, no signs.
======================================================================

Ported from the pharmabot stack, with three structural changes.

1. EVERYTHING COMMANDS BODY VELOCITY.  `Navigator` never produces a wheel
   number. It produces (v, omega) in metres and radians per second, and
   `drive.Drive` converts that using the MEASURED calibration. There is no
   second place where a sign can be got wrong, because there is no second
   place where a sign appears.

2. THE CLEARANCE NUMBERS COME FROM ONE PLACE.  Planner inflation, the safety
   stop distance and the goal tolerance used to be three independent constants
   set in three different phases; they drifted apart and the planner routed
   paths the safety layer refused to drive. They are now derived from the robot
   radius in `config.py`, and `config.check()` fails loudly if they stop being
   consistent.

3. THE PLANNER RESCUES A BLOCKED START.  A* had a spiral search for a blocked
   goal and none for a blocked start, so a robot 18 cm from a wall -- touching
   nothing -- could not plan at all and simply stopped.
"""

from __future__ import annotations

import math
import time
from heapq import heappop, heappush

import numpy as np

import config as C
import frames


# ═══════════════════════════════════════════════════════════════════════
#  Occupancy grid
# ═══════════════════════════════════════════════════════════════════════

class OccupancyGrid:
    """Log-odds grid, updated by a vectorised windowed scan integration."""

    def __init__(self, rows=C.ROWS, cols=C.COLS, res=C.GRID_RES):
        self.rows, self.cols, self.res = rows, cols, res
        # Named ori_row/ori_col, not ori_r/ori_c: telemetry._encode and
        # visualizer.py both read these off the grid object by name.
        self.ori_row, self.ori_col = rows // 2, cols // 2
        self.grid = np.zeros((rows, cols), dtype=np.float32)
        self._samples = None

    def world_to_cell(self, x, y):
        ax, ay = C.GRID_ANCHOR
        return (int(round(self.ori_row - (y - ay) / self.res)),
                int(round(self.ori_col + (x - ax) / self.res)))

    def cell_to_world(self, r, c):
        ax, ay = C.GRID_ANCHOR
        return ((c - self.ori_col) * self.res + ax,
                (self.ori_row - r) * self.res + ay)

    def cells_to_world(self, cells):
        return [self.cell_to_world(r, c) for r, c in cells]

    def in_bounds(self, r, c):
        return 0 <= r < self.rows and 0 <= c < self.cols

    def occ_int8(self):
        out = np.zeros(self.grid.shape, dtype=np.int8)
        out[self.grid > C.L_THRESH] = 1
        out[self.grid < -C.L_THRESH] = -1
        return out

    def update(self, pose, scan, max_ray=None):
        """
        Sample every ray at grid resolution in one array, deduplicate the
        consecutive samples that land in the same cell, and apply the update
        to only the window the sensor can reach.

        Two deliberate asymmetries, both safety-motivated:
          * hits accumulate per ray, so walls latch quickly -- a grid used for
            collision avoidance should fail toward "something is there";
          * the free trace stops one cell short of the return, because beam
            width and range noise make "definitely free" a claim not worth
            making right next to an obstacle.
        """
        max_ray = C.MAP_MAX_RAY if max_ray is None else max_ray
        r = np.asarray(scan.ranges, dtype=np.float64)
        valid = np.isfinite(r) & (r > scan.geometry.min_range)

        # "The sensor returned a range" and "that range is inside the mapping
        # cap" are DIFFERENT conditions. Conflating them writes a phantom
        # obstacle at exactly max_ray for every ray that sees further -- a ring
        # of fake wall at 6 m that follows the robot around and swamps the real
        # geometry. A ray that sees past the cap is evidence of FREE SPACE out
        # to the cap and evidence of nothing at all beyond it.
        within = valid & (r <= max_ray)
        if not valid.any():
            return

        ang = pose.yaw + scan.geometry.angles
        rr = np.where(within, r, max_ray)          # how far to trace free

        n_steps = int(max_ray / (self.res * 0.5)) + 1
        if self._samples is None or len(self._samples) != n_steps:
            self._samples = np.arange(n_steps) * (self.res * 0.5)
        s = self._samples

        # One cell short of a real return; all the way for a ray that saw
        # nothing inside the cap.
        limit = np.where(within, rr - self.res, rr)[:, None]
        valid = s[None, :] <= limit

        px = pose.x + np.cos(ang)[:, None] * s[None, :]
        py = pose.y + np.sin(ang)[:, None] * s[None, :]
        cr = np.rint(self.ori_row - py / self.res).astype(np.int32)
        cc = np.rint(self.ori_col + px / self.res).astype(np.int32)

        half = int(max_ray / self.res) + 2
        pr, pc = self.world_to_cell(pose.x, pose.y)
        r0, r1 = max(0, pr - half), min(self.rows, pr + half + 1)
        c0, c1 = max(0, pc - half), min(self.cols, pc + half + 1)
        if r1 <= r0 or c1 <= c0:
            return

        inwin = (valid & (cr >= r0) & (cr < r1) & (cc >= c0) & (cc < c1))
        # Deduplicate consecutive samples in the same cell: a ray is straight,
        # so repeats are always adjacent.
        same = np.zeros_like(inwin)
        same[:, 1:] = (cr[:, 1:] == cr[:, :-1]) & (cc[:, 1:] == cc[:, :-1])
        sel = inwin & ~same

        w, h = c1 - c0, r1 - r0
        delta = np.zeros(h * w, dtype=np.float32)
        idx = ((cr[sel] - r0) * w + (cc[sel] - c0)).astype(np.int64)
        np.add.at(delta, idx, C.L_FREE)

        hr = np.rint(self.ori_row - (pose.y + np.sin(ang) * rr) / self.res)
        hc = np.rint(self.ori_col + (pose.x + np.cos(ang) * rr) / self.res)
        hm = (within & (hr >= r0) & (hr < r1) & (hc >= c0) & (hc < c1))
        hidx = ((hr[hm] - r0) * w + (hc[hm] - c0)).astype(np.int64)
        np.add.at(delta, hidx, C.L_OCC - C.L_FREE)

        win = self.grid[r0:r1, c0:c1]
        win += delta.reshape(h, w)
        np.clip(win, C.L_MIN, C.L_MAX, out=win)


# ═══════════════════════════════════════════════════════════════════════
#  Planner
# ═══════════════════════════════════════════════════════════════════════

def _disk(radius):
    o = []
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            if dr * dr + dc * dc <= radius * radius:
                o.append((dr, dc))
    return o


class Planner:
    def __init__(self, rows=C.ROWS, cols=C.COLS, inflate_r=None):
        self.rows, self.cols = rows, cols
        self.inflate_r = C.INFLATE_R if inflate_r is None else inflate_r
        self.disk = _disk(self.inflate_r)
        self.stats = {}

    def inflate(self, occ):
        occupied = (occ == 1)
        out = occupied.copy()
        orow, ocol = np.where(occupied)
        if len(orow) == 0:
            return out
        for dr, dc in self.disk:
            nr, nc = orow + dr, ocol + dc
            v = (nr >= 0) & (nr < self.rows) & (nc >= 0) & (nc < self.cols)
            out[nr[v], nc[v]] = True
        return out

    def plan(self, occ, start_rc, goal_rc):
        t0 = time.perf_counter()
        blocked = self.inflate(occ)
        rows, cols = self.rows, self.cols
        sr, sc = start_rc
        gr, gc = goal_rc

        def passable(r, c):
            return 0 <= r < rows and 0 <= c < cols and not blocked[r, c]

        def nearest_free(r0, c0, max_radius):
            for rad in range(1, max_radius):
                for dr in range(-rad, rad + 1):
                    for dc in range(-rad, rad + 1):
                        if abs(dr) != rad and abs(dc) != rad:
                            continue
                        if passable(r0 + dr, c0 + dc):
                            return r0 + dr, c0 + dc
            return None

        # A robot standing inside its own inflated obstacle can still be
        # touching nothing: INFLATE_R only exceeds the robot radius by a few
        # centimetres. Without this rescue A* empties its heap after one
        # expansion, the Navigator gets an empty path, and the robot stops
        # dead and never recovers.
        if not passable(sr, sc):
            rescue = nearest_free(sr, sc, C.START_SEARCH_R)
            if rescue is None:
                self.stats = {"ok": False, "reason": "start boxed in",
                              "expanded": 0, "seconds": 0.0}
                return []
            sr, sc = rescue

        if not passable(gr, gc):
            rescue = nearest_free(gr, gc, C.GOAL_SEARCH_R)
            if rescue is None:
                self.stats = {"ok": False, "reason": "goal blocked",
                              "expanded": 0, "seconds": 0.0}
                return []
            gr, gc = rescue

        h = lambda r, c: math.hypot(r - gr, c - gc)          # noqa: E731
        DIRS = ((-1, 0), (1, 0), (0, -1), (0, 1),
                (-1, -1), (-1, 1), (1, -1), (1, 1))
        COST = (1.0, 1.0, 1.0, 1.0, 1.4142, 1.4142, 1.4142, 1.4142)

        open_h = [(h(sr, sc), 0.0, sr, sc)]
        g_score = {(sr, sc): 0.0}
        came = {}
        expanded = 0

        while open_h:
            _, g, r, c = heappop(open_h)
            expanded += 1

            if (r, c) == (gr, gc):
                path, node = [], (gr, gc)
                while node in came:
                    path.append(node)
                    node = came[node]
                path.append((sr, sc))
                path.reverse()
                self.stats = {"ok": True, "expanded": expanded,
                              "seconds": time.perf_counter() - t0,
                              "cells": len(path)}
                return path

            if C.ASTAR_MAX_EXPANSIONS and expanded > C.ASTAR_MAX_EXPANSIONS:
                self.stats = {"ok": False, "reason": "expansion limit",
                              "expanded": expanded,
                              "seconds": time.perf_counter() - t0}
                return []
            if C.ASTAR_TIME_LIMIT and not (expanded & 0x3FF) and \
                    time.perf_counter() - t0 > C.ASTAR_TIME_LIMIT:
                self.stats = {"ok": False, "reason": "time limit",
                              "expanded": expanded,
                              "seconds": time.perf_counter() - t0}
                return []

            for (dr, dc), cost in zip(DIRS, COST):
                nr, nc = r + dr, c + dc
                if not passable(nr, nc):
                    continue
                ng = g + cost
                if ng < g_score.get((nr, nc), 1e18):
                    g_score[(nr, nc)] = ng
                    came[(nr, nc)] = (r, c)
                    heappush(open_h, (ng + h(nr, nc), ng, nr, nc))

        self.stats = {"ok": False, "reason": "exhausted", "expanded": expanded,
                      "seconds": time.perf_counter() - t0}
        return []


# ═══════════════════════════════════════════════════════════════════════
#  Safety
# ═══════════════════════════════════════════════════════════════════════

class SafetyGate:
    """
    Gates the BODY VELOCITY about to be commanded.

    Direction-aware, because a differential robot only moves along its heading:
    a wall beside it is not on the collision path, and an omnidirectional stop
    threshold makes every doorway impassable.

    It gates the action, never the state. A blocked direction vetoes only
    commands in that direction, so turning away from something you cannot drive
    into stays legal -- which is the manoeuvre that frees you.
    """

    def __init__(self, scan):
        self.scan = scan
        self.vetoed = False
        self.reason = ""

    def _min_in_cone(self, centre, half):
        if self.scan is None:
            return math.inf
        a = self.scan.geometry.angles
        r = self.scan.ranges
        d = np.abs(np.arctan2(np.sin(a - centre), np.cos(a - centre)))
        sel = (d <= half) & np.isfinite(r) & (r > self.scan.geometry.min_range)
        return float(r[sel].min()) if sel.any() else math.inf

    def filter(self, v, omega):
        self.vetoed = False
        if self.scan is None:
            return v, omega

        if abs(v) > 1e-3:
            centre = 0.0 if v > 0 else math.pi
            m = self._min_in_cone(centre, C.SAFETY_CONE)
            if m < C.SAFETY_STOP:
                self.vetoed = True
                self.reason = f"{'ahead' if v > 0 else 'behind'} {m:.2f} m"
                v = 0.0
            elif m < C.SAFETY_SLOW:
                f = ((m - C.SAFETY_STOP) / (C.SAFETY_SLOW - C.SAFETY_STOP))
                v *= max(C.SAFETY_MIN_FACTOR, f)

        # A spin sweeps the whole footprint, so it needs all-round clearance --
        # but only enough for the circumscribed radius, not the travel margin.
        if abs(v) < 1e-3 and abs(omega) > 1e-3:
            m = self._min_in_cone(0.0, math.pi)
            if m < C.SAFETY_STOP_SPIN:
                self.vetoed = True
                self.reason = f"spin blocked, {m:.2f} m all round"
                omega = 0.0
        return v, omega


def reactive_hit(scan, engaged=False):
    """
    Is something close enough ahead to abandon the plan and turn away?

    Hysteresis is mandatory, not a refinement. The LiDAR has 1 cm of noise, so
    a bare threshold chatters when an obstacle sits near it: measured 208
    hit/no-hit flips in 400 ticks with the robot held perfectly still. Leaving
    the avoidance mode needs a continuous clear window, and chatter makes
    "continuous" unreachable -- the robot locks in AVOIDING forever with a
    valid path it is not allowed to follow.
    """
    if scan is None:
        return False, 0.0
    thresh = C.AVOID_RELEASE if engaged else C.AVOID_DIST
    a = scan.geometry.angles
    r = scan.ranges
    sel = (np.abs(a) <= C.AVOID_CONE) & np.isfinite(r) \
        & (r > scan.geometry.min_range) & (r < thresh)
    if not sel.any():
        return False, 0.0
    # Turn away from the side the obstacles are on.
    mean_angle = float(a[sel].mean())
    return True, -math.copysign(C.AVOID_OMEGA, mean_angle or 1.0)


# ═══════════════════════════════════════════════════════════════════════
#  Path following
# ═══════════════════════════════════════════════════════════════════════

def trim_path(path, x, y):
    if not path:
        return path
    p = np.asarray(path)
    i = int(np.argmin(np.hypot(p[:, 0] - x, p[:, 1] - y)))
    return path[max(0, i - 1):]


def waypoints(path, x, y, wp_cells, look_cells):
    if not path:
        return (x, y), (x, y), 0.0
    p = np.asarray(path)
    i = int(np.argmin(np.hypot(p[:, 0] - x, p[:, 1] - y)))
    nxt = min(i + wp_cells, len(path) - 1)
    look = min(i + look_cells, len(path) - 1)
    d_end = math.hypot(path[-1][0] - x, path[-1][1] - y)
    return path[nxt], path[look], (0.5 if d_end < 1.0 else 1.0)


def pure_pursuit(x, y, yaw, target, v_max):
    """Body velocity toward `target`. Turns in place when badly misaligned."""
    err = frames.wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
    if abs(err) > C.TURN_IN_PLACE:
        return 0.0, math.copysign(C.TURN_OMEGA, err)
    v = v_max * max(0.25, 1.0 - abs(err) / C.TURN_IN_PLACE)
    return v, C.HEADING_GAIN * err
