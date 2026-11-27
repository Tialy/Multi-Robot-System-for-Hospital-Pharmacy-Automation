#!/usr/bin/env python3
"""
probe_avoid_lock.py -- the "obstacle clearing" forever loop.
=============================================================

Observed in Webots: mode stuck on AVOIDING, console printing

    [Nav] obstacle clearing
    [Nav] obstacle clearing
    ... forever

That line can only print when `clear_since is None`, and it sets `clear_since`
immediately afterwards. Printing it every tick therefore means `clear_since` is
being reset to None every tick -- which happens only in the `if hit:` branch.
So `hit` is flipping true/false on alternate ticks.

    reactive_avoid():   close = ranges < C.AVOID_DIST      # bare threshold
    SkidBot.proto:      Lidar { noise 0.01 }               # 1 cm of noise

An obstacle sitting near 0.25 m crosses that threshold on sensor noise alone.

Why that is fatal rather than merely noisy: leaving AVOIDING requires
AVOID_CLEAR_TIME = 0.6 s of CONTINUOUS no-hit. Chatter makes "continuous"
impossible, so the robot can never leave the mode. And while in AVOIDING,
`avoidance_active` is true, so neither the RL layer nor final_approach() runs --
the robot has a valid A* path and is forbidden from following it.

Worse, the one mechanism that could rescue it is switched off:

    if moved < C.STUCK_DIST and self.goal_cell and self.mode == 'AUTO':

Stuck detection only fires in AUTO. In AVOIDING, nothing is watching.
"""

import contextlib
import io as _io
import math
import sys

import numpy as np

sys.path.insert(0, ".")

import config as C                                     # noqa: E402
from nav_core import (Navigator, OccupancyGrid, Planner,   # noqa: E402
                      reactive_avoid)
from policy import NumpyPolicy                         # noqa: E402
from robot_io import Command, SimIO                    # noqa: E402
from telemetry import NullTelemetry                    # noqa: E402


def wall_world(res=0.05, size_m=20.0):
    n = int(size_m / res)
    w = np.zeros((n, n), dtype=bool)
    c = n // 2
    w[0, :] = w[-1, :] = w[:, 0] = w[:, -1] = True
    w[:, int(c + 3.0 / res)] = True          # wall straight ahead at x = 3.0
    return w, (c, c)


def chatter_count(clearance, noise=0.01, ticks=400, engaged_mode=False):
    """Park the robot `clearance` from the wall and count hit/no-hit flips."""
    world, origin = wall_world()
    sim = SimIO(world_map=world, res=0.05, origin_rc=origin,
                start=(3.0 - clearance, 0.0, 0.0), n_rays=360,
                fov=2 * math.pi, min_range=0.12, max_range=5.0,
                control_period=0.032, max_wheel_speed=15.0,
                wheel_radius=0.04, track_width=0.22, noise=noise, seed=1)
    flips, prev, hits = 0, None, 0
    for _ in range(ticks):
        sim.step()
        sim.set_wheel_velocities(0.0, 0.0)      # hold still: only noise moves
        scan = sim.get_scan()
        if scan is None:
            continue
        try:
            hit = reactive_avoid(scan, engaged=engaged_mode)[0]
        except TypeError:                        # pre-fix signature
            hit = reactive_avoid(scan)[0]
        hits += hit
        if prev is not None and hit != prev:
            flips += 1
        prev = hit
    return flips, hits, ticks


print("=" * 74)
print("AVOIDANCE CHATTER -- robot held still, only LiDAR noise changes")
print("=" * 74)
print(f"  AVOID_DIST = {C.AVOID_DIST:.2f} m,  LiDAR noise = 0.01 m (SkidBot.proto)")
print(f"  leaving AVOIDING needs {C.AVOID_CLEAR_TIME:.1f} s of CONTINUOUS no-hit "
      f"= {int(C.AVOID_CLEAR_TIME/0.032)} ticks\n")
print(f"  {'clearance':>10} {'hit/400':>9} {'flips/400':>11}  "
      f"{'longest clear run':>18}  verdict")
print("  " + "-" * 70)

for clearance in (0.40, 0.30, 0.27, 0.25, 0.23, 0.20, 0.15):
    flips, hits, n = chatter_count(clearance)
    # longest run of consecutive no-hits, re-derived
    world, origin = wall_world()
    sim = SimIO(world_map=world, res=0.05, origin_rc=origin,
                start=(3.0 - clearance, 0.0, 0.0), n_rays=360,
                fov=2 * math.pi, min_range=0.12, max_range=5.0,
                control_period=0.032, max_wheel_speed=15.0,
                wheel_radius=0.04, track_width=0.22, noise=0.01, seed=1)
    run = best = 0
    for _ in range(n):
        sim.step(); sim.set_wheel_velocities(0.0, 0.0)
        s = sim.get_scan()
        if s is None:
            continue
        try:
            h = reactive_avoid(s, engaged=False)[0]
        except TypeError:
            h = reactive_avoid(s)[0]
        run = 0 if h else run + 1
        best = max(best, run)
    need = int(C.AVOID_CLEAR_TIME / 0.032)
    ok = "can exit" if best >= need else "LOCKED IN AVOIDING"
    print(f"  {clearance*100:8.0f}cm {hits:9d} {flips:11d}  {best:15d} tk  {ok}")

print(f"\n  'can exit' needs a clear run of {int(C.AVOID_CLEAR_TIME/0.032)} "
      f"ticks. Anything less and the mode never releases.")

print("\n" + "=" * 74)
print("WITH HYSTERESIS -- same test, but asking as if already in AVOIDING")
print("=" * 74)
print(f"  enter at {C.AVOID_DIST:.2f} m, release only beyond "
      f"{C.AVOID_RELEASE_DIST:.2f} m\n")
print(f"  {'clearance':>10} {'hit/400':>9} {'flips/400':>11}   interpretation")
print("  " + "-" * 66)
for clearance in (0.40, 0.36, 0.33, 0.30, 0.27, 0.25, 0.20):
    flips, hits, n = chatter_count(clearance, engaged_mode=True)
    if hits == 0:
        note = "clear -- releases cleanly"
    elif hits == n:
        note = "still too close -- keeps turning away, correct"
    else:
        note = f"CHATTER ({flips} flips)"
    print(f"  {clearance*100:8.0f}cm {hits:9d} {flips:11d}   {note}")
print(f"""
  Read that honestly. Hysteresis did not abolish chatter -- it MOVED it, from
  {C.AVOID_DIST:.2f} m to {C.AVOID_RELEASE_DIST:.2f} m. Every single threshold against a noisy sensor has
  a band like this; there is no value that makes it go away.

  What changed is which band the robot lives in. It ENTERS avoidance at {C.AVOID_DIST:.2f} m
  and is then decisively "hit" (400/400) all the way from {C.AVOID_DIST:.2f} m outward, so it
  turns away instead of dithering. It only meets the noisy band at {C.AVOID_RELEASE_DIST:.2f} m while
  actively moving through it, not parked in it.

  For the case where it does end up parked in it, there is a second, independent
  bound: AVOIDING is capped at AVOID_MAX_TIME = {C.AVOID_MAX_TIME:.0f} s and then forced into an
  escape, and stuck detection now runs in AVOIDING instead of only in AUTO.
  One mechanism to make the common case rare, another to make the rare case
  finite. Relying on the threshold alone is what produced the original lock.""")
print("=" * 74)
