#!/usr/bin/env python3
"""
diagnose_r3.py -- reproduce and isolate the two AUTO-mode faults.
==================================================================

    python3 diagnose_r3.py

Two symptoms reported from Webots:

  A. The robot follows the A* path loosely rather than exactly.
  B. Near the goal it stops, keeps trying to move, and cannot.

Both appeared only after Phase 2/3a, when the planner and the RL layer were
combined with the new safety distances. Each part worked alone. That pattern --
"A works, B works, A+B does not" -- almost always means the two parts disagree
about a shared number rather than that either is broken.

This script runs the real Navigator against SimIO with instrumentation, so the
cause is measured rather than argued about. It changes nothing; it only reports.
"""

import math
import sys

import numpy as np

sys.path.insert(0, ".")

import config as C                                   # noqa: E402
from nav_core import (Navigator, OccupancyGrid, Planner,  # noqa: E402
                      safety_check)
from policy import HeadingPolicy, NumpyPolicy          # noqa: E402
from robot_io import Command, SimIO                   # noqa: E402
from telemetry import NullTelemetry                   # noqa: E402


# ═══════════════════════════════════════════════════════════════════════
#  Worlds
# ═══════════════════════════════════════════════════════════════════════

def corridor_world(res=0.05, size_m=30.0):
    """A 3 m corridor with a corner, and a wall to park a goal against."""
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

    wall_x(+1.5, -2.0, 9.0)
    wall_x(-1.5, -2.0, 9.0)
    wall_y(+9.0, -6.0, 1.5)        # end wall -- goals get parked against this
    return w, (c, c)


def make_sim(world, origin, start=(0.0, 0.0, 0.0)):
    return SimIO(world_map=world, res=0.05, origin_rc=origin, start=start,
                 n_rays=360, fov=2 * math.pi, min_range=0.12, max_range=5.0,
                 control_period=0.032, max_wheel_speed=15.0,
                 wheel_radius=0.04, track_width=0.22)


def load_policy():
    """The REAL network if the export exists, else the heading fallback.

    This matters: the first version of this script used HeadingPolicy and
    reproduced nothing, because HeadingPolicy is a hand-written controller that
    does not care what is in the state vector. Testing the RL fault without the
    RL policy proves only that the harness runs."""
    try:
        return NumpyPolicy("skidbot_policy.npz", quiet=True), "NumpyPolicy"
    except Exception as e:                                   # noqa: BLE001
        return HeadingPolicy(), f"HeadingPolicy (fallback: {e})"


POLICY, POLICY_NAME = load_policy()


def obstacle_clearance(world, origin, res, xy):
    """Distance from a world point to the nearest occupied cell."""
    r0 = origin[0] - int(round(xy[1] / res))
    c0 = origin[1] + int(round(xy[0] / res))
    occ = np.argwhere(world)
    d = np.hypot(occ[:, 0] - r0, occ[:, 1] - c0).min() * res
    return float(d)


def drive(goal_xy, steps=2500, explore=90, verbose=False):
    """Map a little, switch to AUTO, aim at goal_xy, and record what happens."""
    world, origin = corridor_world()
    io = make_sim(world, origin)
    grid = OccupancyGrid()
    tele = NullTelemetry()
    nav = Navigator(io=io, policy=POLICY, grid=grid,
                    planner=Planner(), telemetry=tele)

    io.script([Command(teleop=(0.35, 0.35))] * explore)
    for _ in range(explore):
        io.step(); nav.tick()

    io.script([Command(toggle_auto=True)])
    io.step(); nav.tick()

    gr, gc = grid.world_to_cell(*goal_xy)
    tele.inject_goal(gr, gc)
    io.step(); nav.tick()

    planned = list(nav.path_world)
    goal_actual = planned[-1] if planned else goal_xy
    track, vetoes, reached = [], 0, False
    d_min = float("inf")

    for _ in range(steps):
        if not io.step():
            break
        before = nav.veto_ticks
        nav.tick()
        vetoes += (nav.veto_ticks - before)
        x, y, _ = io.true_pose
        track.append((x, y))
        d = math.hypot(goal_xy[0] - x, goal_xy[1] - y)
        d_min = min(d_min, d)
        if nav.goal_cell is None and nav.path_world == []:
            reached = True
            break

    return dict(nav=nav, io=io, planned=planned, track=track,
                goal_actual=goal_actual, vetoes=vetoes,
                reached=reached, d_min=d_min,
                d_end=math.hypot(goal_xy[0] - track[-1][0],
                                 goal_xy[1] - track[-1][1]) if track else None,
                ticks=len(track))


def cross_track(planned, track):
    """Max and mean distance from each visited point to the planned path."""
    if not planned or not track:
        return 0.0, 0.0
    P = np.array(planned)
    errs = []
    for x, y in track:
        errs.append(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y)))
    return float(np.max(errs)), float(np.mean(errs))


# ═══════════════════════════════════════════════════════════════════════
print("=" * 72)
print("R3 AUTO-MODE DIAGNOSIS")
print("=" * 72)

# ─────────────────────────────────────────────────────────────────────
print("""
1. THE CONSTANTS, SIDE BY SIDE
------------------------------
Three subsystems each carry their own idea of "how close may the robot get to
an obstacle". They were set in different phases, by different reasoning, and
nothing ever compared them:""")

inflate_m = C.INFLATE_R * C.GRID_RES
print(f"""
   planner   INFLATE_R {C.INFLATE_R} cells      = {inflate_m:.3f} m   (A* keeps this clear)
   safety    SAFETY_STOP_TRAVEL           = {C.SAFETY_STOP_TRAVEL:.3f} m   (gate vetoes inside this)
   safety    SAFETY_STOP_SPIN             = {C.SAFETY_STOP_SPIN:.3f} m
   body      ROBOT_RADIUS (circumscribed) = {C.ROBOT_RADIUS:.3f} m
   goal      PATH_TOL                     = {C.PATH_TOL:.3f} m   ("arrived")
""")

conflict = C.SAFETY_STOP_TRAVEL - inflate_m
if conflict > 0:
    print(f"   >>> CONFLICT: the safety gate demands {C.SAFETY_STOP_TRAVEL:.3f} m of clearance ahead,")
    print(f"       but A* only guarantees {inflate_m:.3f} m. Every path that hugs the")
    print(f"       inflation boundary is {conflict*100:.0f} cm too close for the robot to be")
    print(f"       ALLOWED to drive it. The planner routes it; the gate refuses it.")
else:
    print("   planner and safety layer agree")

print(f"""
   Note the phase history. FIX_SAFETY_DISTANCES raised the stop distance from
   {0.06:.2f} m to {C.SAFETY_STOP_TRAVEL:.2f} m in Phase 2 -- correct on its own, and tested on its
   own. INFLATE_R has been {C.INFLATE_R} cells since before Phase 1 and was never revisited.
   That is why each part works alone and the combination does not.""")

# ─────────────────────────────────────────────────────────────────────
print("""
2. SYMPTOM A -- loose path following
------------------------------------""")

r = drive((6.0, 0.0))
mx, mean = cross_track(r["planned"], r["track"])
print(f"   goal (6.0, 0.0) in open corridor")
print(f"     reached          {r['reached']}")
print(f"     cross-track      max {mx*100:5.1f} cm   mean {mean*100:5.1f} cm")
print(f"     gate vetoes      {r['vetoes']} of {r['ticks']} ticks "
      f"({100*r['vetoes']/max(1,r['ticks']):.0f}%)")

print(f"""
   The RL layer is asked to steer toward a waypoint WP_SPACING = {C.WP_SPACING} cells
   = {C.WP_SPACING*C.GRID_RES:.1f} m ahead, with a lookahead at {C.LOOKAHEAD_IDX*C.GRID_RES:.1f} m. Aiming {C.WP_SPACING*C.GRID_RES:.1f} m down the path
   cuts every corner by construction -- that alone produces "follows it, but
   not exactly", before the network is even consulted.""")

# What the policy actually sees.
from policy import build_rl_state                     # noqa: E402
from nav_core import get_rl_waypoints                 # noqa: E402

if r["planned"]:
    x, y = r["track"][len(r["track"]) // 3]
    nwp, lwp, ds = get_rl_waypoints(r["planned"], x, y)
    st = build_rl_state(x, y, 0.0, nwp, lwp, ds, 0, 0.0, 0.0,
                        clip_distances=True)
    print(f"     state d1 = {st[0]:.3f}   d2 = {st[3]:.3f}   "
          f"(training range was about 0.00 - 0.53)")
    if st[0] >= 0.999 and st[3] >= 0.999:
        print("     >>> both pinned at 1.0: 2 of 11 inputs are constants the")
        print("         network never saw. FIX_RL_STATE_SCALING = "
              f"{C.FIX_RL_STATE_SCALING} .")

# ─────────────────────────────────────────────────────────────────────
print("""
3. SYMPTOM B -- stops near the goal and cannot move
---------------------------------------------------
FIRST HYPOTHESIS, AND IT WAS WRONG. I expected the safety gate to veto the last
few centimetres: A* only guarantees 0.20 m of clearance, the gate demands 0.30 m
ahead, so a goal parked against a wall should be unreachable.

Swept it (probe_goal_stall.py) with goals from 20 cm to 150 cm off a wall, in a
corridor and in a three-sided dead end. Every single one was reached, 0% vetoes.
The arithmetic says why: the robot stops PATH_TOL = 0.15 m short of the goal, so
a goal 0.20 m off a wall is approached to 0.35 m -- outside the 0.30 m veto.

THE ACTUAL CAUSE is in the planner, and it is one missing rescue.

    Planner.plan() spirals outwards to find a free cell when the GOAL is
    blocked. It never did the same for the START.

    INFLATE_R is 0.20 m. The robot's circumscribed radius is 0.177 m. That
    leaves 2.3 cm between "physically fine, touching nothing" and "my own cell
    is marked blocked". Inside that band every neighbour of the start is
    impassable, A* empties its heap after one expansion and returns [].

    The Navigator then has mode AUTO and no path. Neither branch of the motion
    block fires, FIX_ALWAYS_COMMAND_MOTORS stops the wheels, and the robot sits
    there replanning and failing. Stuck detection escapes, it drifts back in,
    and it repeats. That is exactly "it stops and tries to move further but
    cannot".

    Measured, before the fix:

        clearance 20 cm -> 41 cells      clearance 18 cm -> NO PATH
        clearance 15 cm -> NO PATH       clearance 10 cm -> NO PATH

    At 18 cm the robot is not touching anything. It is simply stranded.

WHY THE TWO SYMPTOMS ARE ONE STORY. The RL fault makes the robot wander off the
path; wandering puts it inside that 2.3 cm band; the missing start rescue then
strands it. Each part was fine alone -- the RL was trained without A*, and A*
tested with HeadingPolicy never drifts into inflated space -- which is exactly
why "individually they worked and together they do not".
""")

print("""
4. IS THE GATE ITSELF WRONG?  (no -- it is doing its job)
----------------------------------------------------------""")

world, origin = corridor_world()
io = make_sim(world, origin, start=(8.55, 0.0, 0.0))   # 45 cm from the wall
for _ in range(3):
    io.step()
scan = io.get_scan()
for d in (1, -1, 0):
    stop, factor = safety_check(scan, fix_distances=True, travel_dir=d)
    label = {1: "forward", -1: "reverse", 0: "spin"}[d]
    print(f"   at 45 cm from the wall, {label:8} -> "
          f"{'VETO' if stop else f'allowed (factor {factor:.2f})'}")

io = make_sim(world, origin, start=(8.75, 0.0, 0.0))   # 25 cm from the wall
for _ in range(3):
    io.step()
scan = io.get_scan()
for d in (1, -1, 0):
    stop, factor = safety_check(scan, fix_distances=True, travel_dir=d)
    label = {1: "forward", -1: "reverse", 0: "spin"}[d]
    print(f"   at 25 cm from the wall, {label:8} -> "
          f"{'VETO' if stop else f'allowed (factor {factor:.2f})'}")

print("""
   Reverse stays legal, which is the Phase 2 "gate the action, not the state"
   rule working correctly. The fault is not in the gate. It is that the planner
   hands the gate a path the gate is obliged to refuse.""")

print("=" * 72)
