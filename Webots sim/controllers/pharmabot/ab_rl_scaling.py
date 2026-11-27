#!/usr/bin/env python3
"""
ab_rl_scaling.py -- does FIX_RL_STATE_SCALING actually fix the driving?
========================================================================

Audit section 3.2 predicted the RL layer is queried out of distribution.
`diagnose_r3.py` showed that with the real network the robot leaves the path
entirely. This isolates the cause by changing exactly one thing at a time:

    HeadingPolicy                    -- no network at all, the control baseline
    NumpyPolicy, scaling OFF         -- what ships today
    NumpyPolicy, scaling ON          -- the Phase 2 fix, never enabled
    NumpyPolicy, scaling ON + wider  -- fix plus a lookahead sweep

Everything else -- world, start pose, goal, safety layer, planner -- is held
identical, so any difference in the numbers is caused by the thing named in the
row label. That is the whole point of doing it this way rather than tuning by
eye in Webots.
"""

import math
import sys
import io as _io
import contextlib

import numpy as np

sys.path.insert(0, ".")

import config as C                                    # noqa: E402
from nav_core import Navigator, OccupancyGrid, Planner  # noqa: E402
from policy import HeadingPolicy, NumpyPolicy         # noqa: E402
from robot_io import Command, SimIO                   # noqa: E402
from telemetry import NullTelemetry                   # noqa: E402
from diagnose_r3 import corridor_world, make_sim, cross_track   # noqa: E402


def run(policy, scaling, wp_m=None, look_m=None, goal=(6.0, 0.0),
        steps=2500, explore=90):
    old = (C.FIX_RL_STATE_SCALING, C.WP_SPACING, C.LOOKAHEAD_IDX)
    C.FIX_RL_STATE_SCALING = scaling
    if wp_m is not None:
        C.WP_SPACING = int(round(wp_m / C.GRID_RES))
    if look_m is not None:
        C.LOOKAHEAD_IDX = int(round(look_m / C.GRID_RES))
    try:
        world, origin = corridor_world()
        sim = make_sim(world, origin)
        grid = OccupancyGrid()
        tele = NullTelemetry()
        nav = Navigator(io=sim, policy=policy, grid=grid,
                        planner=Planner(), telemetry=tele)

        sim.script([Command(teleop=(0.35, 0.35))] * explore)
        for _ in range(explore):
            sim.step(); nav.tick()
        sim.script([Command(toggle_auto=True)])
        sim.step(); nav.tick()
        gr, gc = grid.world_to_cell(*goal)
        tele.inject_goal(gr, gc)
        sim.step(); nav.tick()

        planned = list(nav.path_world)
        track, reached, t = [], False, 0
        for _ in range(steps):
            if not sim.step():
                break
            nav.tick(); t += 1
            x, y, _ = sim.true_pose
            track.append((x, y))
            if nav.goal_cell is None and not nav.path_world:
                reached = True
                break
        mx, mean = cross_track(planned, track)
        d_end = math.hypot(goal[0] - track[-1][0], goal[1] - track[-1][1])
        return dict(reached=reached, max_ct=mx, mean_ct=mean, d_end=d_end,
                    ticks=t, vetoes=nav.veto_ticks)
    finally:
        C.FIX_RL_STATE_SCALING, C.WP_SPACING, C.LOOKAHEAD_IDX = old


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(_io.StringIO()):
        return fn(*a, **k)


npz = NumpyPolicy("skidbot_policy.npz", quiet=True)

# A straight corridor does not discriminate: "drive straight" is optimal and
# every working controller finds it. The first version of this table showed
# four identical rows for exactly that reason. These goals need real steering.
GOALS = [
    ("straight  (6.0,  0.0)",  (6.0, 0.0)),
    ("lateral   (6.0, +1.0)",  (6.0, 1.0)),
    ("u-turn    (-1.5, 0.0)",  (-1.5, 0.0)),
    ("near wall (8.75, 0.0)",  (8.75, 0.0)),
]

rows = [
    ("HeadingPolicy (no network)",      HeadingPolicy(), False, None, None),
    ("NumpyPolicy, scaling OFF  <- ships today", npz,    False, None, None),
    ("NumpyPolicy, scaling ON   (0.5 / 1.0 m)",  npz,    True,  None, None),
    ("NumpyPolicy, OFF but wp 0.5 / 1.0 m",      npz,    False, 0.5,  1.0),
    ("NumpyPolicy, ON, wp 0.75 / 1.5 m",         npz,    True,  0.75, 1.5),
]

print("=" * 78)
print("A/B: what actually makes R3 leave the path?")
print("  world, start, goal (6.0, 0.0), planner and safety layer identical "
      "in every row")
print("=" * 78)
for gname, goal in GOALS:
    print(f"\n  GOAL {gname}")
    print(f"  {'configuration':<42} {'reached':>8} {'max ct':>9} {'end err':>9}")
    print("  " + "-" * 72)
    for label, pol, scale, wp, lk in rows:
        r = quiet(run, pol, scale, wp, lk, goal=goal)
        print(f"  {label:<42} {str(r['reached']):>8} "
              f"{r['max_ct']*100:8.1f}c {r['d_end']*100:8.1f}c")

print("\n" + "-" * 78)
print("ct = cross-track distance from the planned A* path, centimetres.")
print("end err = how far from the goal the robot finished.")

# ── what the network is actually being shown ─────────────────────────
print("\nState vector, same pose, both settings:")
from policy import build_rl_state                     # noqa: E402
from nav_core import get_rl_waypoints                 # noqa: E402

world, origin = corridor_world()
sim = make_sim(world, origin)
path = [(0.05 * i, 0.0) for i in range(200)]
x, y, yaw = 1.0, 0.0, 0.0

for label, wp_cells, look_cells, clip in [
        ("ships today (2.0 / 3.0 m, clipped)", C.WP_SPACING, C.LOOKAHEAD_IDX, True),
        ("scaling ON  (0.5 / 1.0 m, unclipped)", 10, 20, False)]:
    nwp, lwp, ds = get_rl_waypoints(path, x, y, wp_cells, look_cells)
    st = build_rl_state(x, y, yaw, nwp, lwp, ds, 0, 0.0, 0.0,
                        clip_distances=clip)
    q = npz.q_values(st)
    print(f"  {label:38}  d1={st[0]:.3f} d2={st[3]:.3f}  "
          f"argmax Q = action {int(np.argmax(q))}")
print("  training range for d1/d2 was about 0.00 - 0.53")
print("=" * 78)
