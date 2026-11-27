#!/usr/bin/env python3
"""
test_nav.py -- the navigation stack, including on mis-wired robots.
====================================================================

    python3 test_nav.py

The headline test is section 4: the SAME goal is driven by a correctly wired
robot and by one that is inverted, one that is swapped, and one that is both.
All four have to arrive. That is the property the old stack did not have and
could not have been tested for, because its simulator could only be wired the
one way the code expected.
"""

import math
import sys

import numpy as np

sys.path.insert(0, ".")

import calib                                     # noqa: E402
import config as C                               # noqa: E402
import drive as D                                # noqa: E402
import frames                                    # noqa: E402
import nav                                       # noqa: E402
from navigator import ARRIVED, Navigator         # noqa: E402
from robot_io import SimIO                       # noqa: E402

PASS = FAIL = 0


def check(cond, label, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"  [{detail}]" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"  [{detail}]" if detail else ""))


def corridor(res=0.05, size_m=30.0):
    n = int(size_m / res)
    w = np.zeros((n, n), dtype=bool)
    c = n // 2
    w[0, :] = w[-1, :] = w[:, 0] = w[:, -1] = True

    def wx(y, x0, x1):
        w[int(c - y / res), int(c + x0 / res):int(c + x1 / res)] = True

    def wy(x, y0, y1):
        w[int(c - y1 / res):int(c - y0 / res), int(c + x / res)] = True

    wx(+1.6, -2.0, 9.1)
    wx(-1.6, -2.0, 9.1)
    wy(+9.0, -1.6, 1.6)
    return w, (c, c)


def build(invert=False, swap=False, noise=0.0, start=(0.0, 0.0, 0.0)):
    world, origin = corridor()
    io = SimIO(world_map=world, res=0.05, origin_rc=origin, start=start,
               n_rays=360, fov=2 * math.pi, min_range=0.12, max_range=6.0,
               control_period=C.CONTROL_PERIOD,
               max_wheel_speed=C.MAX_WHEEL_SPEED,
               wheel_radius=C.WHEEL_RADIUS, track_width=C.TRACK_WIDTH,
               invert=invert, swap=swap, noise=noise)
    model = calib.measure(io, verbose=False)
    drv = D.Drive(io, model, verbose=False)
    pol, _ = D.load_policy(quiet=True)
    return io, drv, Navigator(io, drv, pol, verbose=False), model


def run_to(navr, io, goal, seconds=90.0):
    steps = int(seconds / C.CONTROL_PERIOD)
    # map a little first so A* has something to plan on
    for _ in range(60):
        navr.drive.request(0.10, 0.0)
        navr.drive.flush()
        p = io.get_pose()
        s = io.get_scan()
        if s is not None:
            navr.grid.update(p, s)
        io.step()
    navr.set_goal_world(*goal)
    track = []
    for _ in range(steps):
        if not navr.tick():
            break
        p = io.get_pose()
        track.append((p.x, p.y))
        if navr.mode == ARRIVED:
            break
    return track


print("=" * 74)
print("R3 NAVIGATION -- rebuilt stack")
print("=" * 74)

print("\n1. Configuration relationships")
problems = C.check(verbose=False)
check(not problems, "clearance numbers are mutually consistent",
      "; ".join(problems) if problems else
      f"inflate {C.INFLATE_R*C.GRID_RES:.2f} > stop {C.SAFETY_STOP:.2f} "
      f"> tol {C.PATH_TOL:.2f}")

print("\n2. Frames")
o, b = frames.self_check(verbose=False)
check(b == 0, "frames.py self-check", f"{o}/{o+b}")

print("\n3. Planner rescues a robot inside its own inflated space")
world, origin = corridor()
g = nav.OccupancyGrid()
occ = np.zeros((C.ROWS, C.COLS), dtype=np.int8)
rr, cc = np.where(world)
occ[rr + g.ori_row - origin[0], cc + g.ori_col - origin[1]] = 1
pl = nav.Planner()
goal = g.world_to_cell(2.0, 0.0)
for clear in (0.30, 0.20, 0.15, 0.08):
    start = g.world_to_cell(0.0, 1.6 - clear)
    path = pl.plan(occ, start, goal)
    check(len(path) > 0, f"plans with only {clear*100:.0f} cm of wall clearance",
          f"{len(path)} cells" if path else pl.stats.get("reason"))

print("\n4. THE HEADLINE: the same goal, four different wirings")
print(f"   {'robot':<24} {'arrived':>8} {'ticks':>7} {'end err':>9} "
      f"{'max cross-track':>16}")
print("   " + "-" * 68)
for inv in (False, True):
    for sw in (False, True):
        io, drv, navr, model = build(invert=inv, swap=sw)
        planned = None
        track = run_to(navr, io, (6.0, 0.0))
        p = io.get_pose()
        err = math.hypot(6.0 - p.x, 0.0 - p.y)
        arrived = navr.mode == ARRIVED
        print(f"   invert={str(inv):<5} swap={str(sw):<5}   {str(arrived):>8} "
              f"{navr.ticks:7d} {err*100:8.1f}c")
        check(arrived, f"({inv},{sw}) reaches the goal", f"err {err*100:.1f} cm")
        check(model.invert == inv and model.swap == sw,
              f"({inv},{sw}) calibration matched the wiring")

print("\n5. Exactly one actuator write per tick")
io, drv, navr, _ = build()
w0 = drv.writes
for _ in range(50):
    navr.tick()
check(drv.writes - w0 == 50, "50 ticks produced 50 wheel writes",
      f"{drv.writes - w0}")

print("\n6. Avoidance releases instead of locking on")
io, drv, navr, _ = build(noise=0.02, start=(8.5, 0.0, 0.0))
navr.mode = "DRIVE"
navr.path = [(8.5, 0.0), (8.7, 0.0)]
modes = {}
for _ in range(600):
    navr.tick()
    modes[navr.mode] = modes.get(navr.mode, 0) + 1
spam = sum("obstacle close" in e for e in navr.events)
check(modes.get("AVOID", 0) < 550, "does not sit in AVOID forever",
      f"{100*modes.get('AVOID',0)/sum(modes.values()):.0f}% of ticks")
check(spam <= 3, "does not spam the console", f"{spam} announcements")

print("\n7. Loop cost")
io, drv, navr, _ = build()
navr.set_goal_world(6.0, 0.0)
import time                                        # noqa: E402
t0 = time.perf_counter()
n = 0
for _ in range(400):
    navr.tick()
    n += 1
ms = (time.perf_counter() - t0) / n * 1000
print(f"      mean {ms:.2f} ms per tick, budget {C.CONTROL_PERIOD*1000:.0f} ms")
print(f"      estimated Pi 4: {ms*3.5:.2f} ms ({1000/(ms*3.5):.0f} Hz)")
check(ms < C.CONTROL_PERIOD * 1000 / 3, "ample headroom", f"{ms:.2f} ms")

print("\n" + "=" * 74)
print(f"{PASS}/{PASS+FAIL} checks passed" + (f"   ({FAIL} FAILED)" if FAIL else ""))
print("=" * 74)
sys.exit(1 if FAIL else 0)
