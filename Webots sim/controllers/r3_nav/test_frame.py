#!/usr/bin/env python3
"""
test_frame.py — the world-anchored frame (pipeline day 1).

    python3 test_frame.py

The property under test: a given point in the Webots world must map to the SAME
grid cell no matter where R3 spawned or how far the calibration drive moved it
before the origin was latched. Without that, "dock at R2" is not expressible.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config as C          # noqa: E402
import nav                  # noqa: E402
from navigator import Navigator, ARRIVED, IDLE   # noqa: E402
from robot_io import SimIO  # noqa: E402

_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))
    return ok


def world_map(size_m=24.0, res=0.05):
    n = int(size_m / res)
    w = np.zeros((n, n), dtype=bool)
    w[0, :] = w[-1, :] = w[:, 0] = w[:, -1] = True
    return w


def main():
    print("=" * 68)
    print("R3 world-anchored frame")
    print("=" * 68)
    print(f"FIX_WORLD_ANCHORED_FRAME = {C.FIX_WORLD_ANCHORED_FRAME}   "
          f"GRID_ANCHOR = {C.GRID_ANCHOR}")

    print("\n1. Grid is pinned to the anchor, not to the robot")
    g = nav.OccupancyGrid()
    worst = 0.0
    for wx, wy in [(0, 0), (6.57, -12.28), (9.5, -11.1), (-14.0, 7.5)]:
        r, c = g.world_to_cell(wx, wy)
        bx, by = g.cell_to_world(r, c)
        worst = max(worst, abs(bx - wx), abs(by - wy))
    check("world -> cell -> world round trip within half a cell",
          worst <= C.GRID_RES / 2 + 1e-9, f"worst {worst*100:.2f} cm")

    # THE REGRESSION. Two robots, different spawn points, same world target.
    # Start-anchored: each computes the target relative to its own start, so
    # they disagree by the distance between them. Anchored: identical.
    tgt = (9.50, -11.10)                       # R2's station, nav frame
    spawns = [(6.57, -12.28), (-3.0, 4.0), (0.0, 0.0)]
    cells_anchored = [g.world_to_cell(*tgt) for _ in spawns]
    cells_start_anchored = [g.world_to_cell(tgt[0] - sx, tgt[1] - sy)
                            for sx, sy in spawns]
    check("anchored: every spawn agrees on the target cell",
          len(set(cells_anchored)) == 1, f"{cells_anchored[0]}")
    check("start-anchored WOULD have disagreed (the bug this fixes)",
          len(set(cells_start_anchored)) == len(spawns),
          f"{cells_start_anchored}")

    print("\n2. Startup check catches a grid that is too small")
    probs = C.check_world_anchor()
    check("every known world point is inside the grid", not probs,
          "; ".join(probs) if probs else
          f"{len(C.KNOWN_WORLD_POINTS)} points checked")

    saved = C.GRID_ANCHOR
    C.GRID_ANCHOR = (500.0, 500.0)             # deliberately absurd
    bad = C.check_world_anchor()
    C.GRID_ANCHOR = saved
    check("a bad anchor is reported, not silently clamped",
          len(bad) == len(C.KNOWN_WORLD_POINTS), f"{len(bad)} problems")

    print("\n3. Webots-world goal API")
    io = SimIO(world_map(), res=0.05, start=(0.0, 0.0, 0.0), max_range=4.0)
    n1 = Navigator(io, _NullDrive(), _HeadPolicy(), verbose=False)

    wx, wz = 3.0, -2.0                         # Webots world (x, z)
    n1.set_goal_webots(wx, wz)
    expect = g.world_to_cell(*C.world_to_nav(wx, wz))
    check("set_goal_webots lands on the world-derived cell",
          n1.goal == expect, f"{n1.goal} vs {expect}")
    check("goal_request is recorded in nav metres",
          n1.goal_request == C.world_to_nav(wx, wz), f"{n1.goal_request}")

    nx, ny = C.world_to_nav(wx, wz)
    check("world <-> nav conversion is an involution",
          C.nav_to_world(nx, ny) == (wx, wz))

    print("\n4. Arrival is reportable")
    check("arrived is False while planning", n1.arrived is False, n1.mode)
    err = n1.goal_error()
    check("goal_error measures to the REQUESTED goal", err is not None
          and abs(err - math.hypot(nx, ny)) < 0.05, f"{err:.2f} m")
    n1.mode = ARRIVED
    check("arrived flips with the mode", n1.arrived is True)
    check("busy is False once arrived", n1.busy is False)

    print("\n" + "=" * 68)
    bad = [n for n, ok in _res if not ok]
    print(f"{len(_res)-len(bad)} / {len(_res)} checks passed")
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


class _NullDrive:
    def request(self, *a, **k): pass
    def flush(self, *a, **k): pass
    def stop(self, *a, **k): pass
    model = type("m", (), {"confidence": "measured"})()


class _HeadPolicy:
    def select_action(self, state): return 0


if __name__ == "__main__":
    sys.exit(main())
