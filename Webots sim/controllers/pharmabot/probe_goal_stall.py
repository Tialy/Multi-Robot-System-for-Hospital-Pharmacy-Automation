#!/usr/bin/env python3
"""
probe_goal_stall.py -- when exactly does R3 fail to arrive?
============================================================

Symptom B is "near the goal it stops, tries to move further, and cannot".

The A/B run showed that once the RL scaling is fixed, every goal in an open
corridor is reached. So symptom B is NOT simply the RL fault -- something about
the *geometry around the goal* has to be involved. This sweeps that geometry
until it breaks, with the driving already fixed, so whatever shows up is a
second, independent fault.

Three suspects, all of which fire near an obstacle and all of which were tuned
in different phases:

    AVOID_DIST          0.25 m, +-50 deg   -> switches mode to AVOIDING
    SAFETY_STOP_TRAVEL  0.30 m, +-35 deg   -> vetoes forward
    INFLATE_R           0.20 m             -> what A* thinks is safe
    PATH_TOL            0.15 m             -> what counts as arrived

Note AVOID_DIST fires in a WIDER cone than the safety gate and at a SHORTER
range, and that entering AVOIDING removes final_approach() from the loop
entirely -- look at `if self.mode == 'AUTO' and ... and not avoidance_active`.
A goal parked near a wall may therefore never be approached at all.
"""

import contextlib
import io as _io
import math
import sys

import numpy as np

sys.path.insert(0, ".")

import config as C                                    # noqa: E402
from nav_core import Navigator, OccupancyGrid, Planner  # noqa: E402
from policy import NumpyPolicy                        # noqa: E402
from robot_io import Command, SimIO                   # noqa: E402
from telemetry import NullTelemetry                   # noqa: E402


def pocket_world(res=0.05, size_m=30.0, alcove_w=None):
    """Corridor ending in a wall; optionally a narrow dead-end alcove."""
    n = int(size_m / res)
    w = np.zeros((n, n), dtype=bool)
    c = n // 2
    w[0, :] = w[-1, :] = w[:, 0] = w[:, -1] = True

    def wall_x(y_m, x0, x1):
        r = int(c - y_m / res)
        w[r, int(c + x0 / res):int(c + x1 / res)] = True

    def wall_y(x_m, y0, y1):
        cc = int(c + x_m / res)
        w[int(c - y1 / res):int(c - y0 / res), cc] = True

    wall_x(+1.5, -2.0, 9.1)
    wall_x(-1.5, -2.0, 9.1)
    wall_y(+9.0, -1.5, 1.5)
    if alcove_w:                       # side pocket off the corridor
        h = alcove_w / 2.0
        wall_y(+6.0, 1.5, 3.0)         # pocket walls
        wall_y(+6.0 + 1.0, 1.5, 3.0)
        wall_x(+3.0, 6.0, 7.0)
    return w, (c, c)


POLICY = NumpyPolicy("skidbot_policy.npz", quiet=True)


def attempt(goal, world_kw=None, steps=3000, explore=90, scaling=True):
    old = C.FIX_RL_STATE_SCALING
    C.FIX_RL_STATE_SCALING = scaling
    try:
        world, origin = pocket_world(**(world_kw or {}))
        sim = SimIO(world_map=world, res=0.05, origin_rc=origin,
                    start=(0.0, 0.0, 0.0), n_rays=360, fov=2 * math.pi,
                    min_range=0.12, max_range=5.0, control_period=0.032,
                    max_wheel_speed=15.0, wheel_radius=0.04, track_width=0.22)
        grid = OccupancyGrid()
        tele = NullTelemetry()
        nav = Navigator(io=sim, policy=POLICY, grid=grid,
                        planner=Planner(), telemetry=tele)

        sim.script([Command(teleop=(0.35, 0.35))] * explore)
        for _ in range(explore):
            sim.step(); nav.tick()
        sim.script([Command(toggle_auto=True)])
        sim.step(); nav.tick()
        gr, gc = grid.world_to_cell(*goal)
        tele.inject_goal(gr, gc)
        sim.step(); nav.tick()

        end = nav.path_world[-1] if nav.path_world else goal
        modes, d_min, reached, t = {}, float("inf"), False, 0
        for _ in range(steps):
            if not sim.step():
                break
            nav.tick(); t += 1
            modes[nav.mode] = modes.get(nav.mode, 0) + 1
            x, y, _ = sim.true_pose
            d_min = min(d_min, math.hypot(end[0] - x, end[1] - y))
            if nav.goal_cell is None and not nav.path_world:
                reached = True
                break
        return dict(reached=reached, d_min=d_min, ticks=t, modes=modes,
                    end=end, vetoes=nav.veto_ticks)
    finally:
        C.FIX_RL_STATE_SCALING = old


def quiet(fn, *a, **k):
    buf = _io.StringIO()
    with contextlib.redirect_stdout(buf):
        r = fn(*a, **k)
    return r, buf.getvalue()


print("=" * 78)
print("SYMPTOM B PROBE -- RL scaling already FIXED in every row below")
print("=" * 78)
print(f"  AVOID_DIST {C.AVOID_DIST:.2f} m (+-{math.degrees(C.AVOID_CONE):.0f} deg)   "
      f"SAFETY_STOP_TRAVEL {C.SAFETY_STOP_TRAVEL:.2f} m "
      f"(+-{math.degrees(C.SAFETY_TRAVEL_CONE):.0f} deg)")
print(f"  INFLATE_R {C.INFLATE_R*C.GRID_RES:.2f} m        PATH_TOL {C.PATH_TOL:.2f} m")
print()
print("  goal x   A* ended   clear of wall   result    closest   AVOIDING%  "
      "ESCAPING%  veto%")
print("  " + "-" * 74)

for gx in (8.80, 8.75, 8.70, 8.60, 8.50, 8.30, 8.00, 7.50):
    r, log = quiet(attempt, (gx, 0.0))
    clear = 9.0 - r["end"][0]
    tot = max(1, r["ticks"])
    av = 100 * r["modes"].get("AVOIDING", 0) / tot
    es = 100 * r["modes"].get("ESCAPING", 0) / tot
    ve = 100 * r["vetoes"] / tot
    print(f"   {gx:5.2f}    {r['end'][0]:6.2f}      {clear*100:5.0f} cm     "
          f"{'reached' if r['reached'] else 'STALL  '}   "
          f"{r['d_min']*100:6.1f}cm   {av:6.0f}     {es:6.0f}   {ve:5.0f}")
    if not r["reached"]:
        stuck = log.count("stuck, escaping")
        avoid = log.count("obstacle, avoiding")
        print(f"            -> 'stuck, escaping' x{stuck}   "
              f"'obstacle, avoiding' x{avoid}")

print()
print("  Same sweep, but with the goal approached head-on into a dead end")
print("  (walls on three sides, which is what a docking bay looks like):")
print("  " + "-" * 74)
for gx in (8.80, 8.60, 8.30):
    r, log = quiet(attempt, (gx, 0.0), world_kw={"alcove_w": 0.8})
    tot = max(1, r["ticks"])
    print(f"   {gx:5.2f}    {'reached' if r['reached'] else 'STALL  '}   "
          f"closest {r['d_min']*100:6.1f} cm   "
          f"AVOIDING {100*r['modes'].get('AVOIDING',0)/tot:3.0f}%   "
          f"veto {100*r['vetoes']/tot:3.0f}%")
    if not r["reached"]:
        print(f"            -> 'stuck, escaping' x{log.count('stuck, escaping')}"
              f"   'obstacle, avoiding' x{log.count('obstacle, avoiding')}")
print("=" * 78)
