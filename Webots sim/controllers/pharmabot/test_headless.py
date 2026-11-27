#!/usr/bin/env python3
"""
test_headless.py — run the whole navigation stack with no Webots and no robot.
===============================================================================

    python3 test_headless.py

This exists because of the RobotIO interface. Navigator cannot tell SimIO from
WebotsIO, so we can exercise every line of navigation logic in a few seconds on
any machine.

Two kinds of test in here, and the difference matters:

  ASSERTIONS      things that must be true. If one fails, you broke something.

  CHARACTERISATION TESTS
                  tests that lock in behaviour we KNOW is wrong. They pass right
                  now because the bug is present. In Phase 2 you flip the
                  matching FIX_* flag and the test flips with it. This is how you
                  refactor safely: first prove you can reproduce the bug on
                  demand, then fix it and watch the proof change.

If you only take one habit from this project, take that one.
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import config as C
from nav_core import (Navigator, OccupancyGrid, Planner, reactive_avoid,
                      safety_check)
from policy import HeadingPolicy, build_rl_state
from robot_io import Command, Pose, Scan, ScanGeometry, SimIO
from telemetry import NullTelemetry

PASS, FAIL = "  PASS", "  FAIL"
_results = []


def check(name, condition, detail=""):
    _results.append((name, bool(condition)))
    print(f"{PASS if condition else FAIL}  {name}" + (f"  [{detail}]" if detail else ""))
    return condition


# ═══════════════════════════════════════════════════════════════════════
#  A TINY HOSPITAL
# ═══════════════════════════════════════════════════════════════════════

def build_world(res=0.05, size_m=30.0):
    """Occupancy bitmap: outer walls, a corridor, and a couple of obstacles."""
    n = int(size_m / res)
    world = np.zeros((n, n), dtype=bool)
    c = n // 2

    world[0, :] = world[-1, :] = True
    world[:, 0] = world[:, -1] = True

    def wall_x(y_m, x0_m, x1_m):
        r = int(c - y_m / res)
        world[r, int(c + x0_m / res):int(c + x1_m / res)] = True

    def wall_y(x_m, y0_m, y1_m):
        cc = int(c + x_m / res)
        world[int(c - y1_m / res):int(c - y0_m / res), cc] = True

    # A corridor running along +x, 3 m wide, with a doorway on each side.
    wall_x(+1.5, -2.0, 6.0)
    wall_x(+1.5, 7.5, 12.0)
    wall_x(-1.5, -2.0, 4.0)
    wall_x(-1.5, 5.5, 12.0)
    wall_y(+12.0, -6.0, 6.0)

    # A trolley parked in the corridor.
    r0 = int(c - 0.4 / res)
    c0 = int(c + 8.0 / res)
    world[r0:r0 + 16, c0:c0 + 8] = True

    return world, (c, c)


def make_sim(**kw):
    world, origin = build_world()
    defaults = dict(
        world_map=world, res=0.05, origin_rc=origin,
        start=(0.0, 0.0, 0.0),
        n_rays=360, fov=2 * math.pi,
        min_range=0.12, max_range=5.0,   # short range keeps the test quick
        control_period=0.032, max_wheel_speed=15.0,
        wheel_radius=0.04, track_width=0.22,
    )
    defaults.update(kw)
    return SimIO(**defaults)


def synth_scan(hits, n_rays=360, min_range=0.12, max_range=12.0):
    """hits: {ray_index: range_m}. Everything else is inf (no measurement)."""
    geom = ScanGeometry(n_rays, 2 * math.pi, min_range, max_range)
    ranges = np.full(n_rays, np.inf)
    for i, r in hits.items():
        ranges[i] = r
    return Scan(ranges=ranges, geometry=geom, stamp=0.0)


# ═══════════════════════════════════════════════════════════════════════
#  1. CONVENTIONS
# ═══════════════════════════════════════════════════════════════════════

def test_scan_geometry():
    print("\n1. Scan geometry -- ray indexing")
    g = ScanGeometry(360, 2 * math.pi, 0.12, 12.0)
    check("ray 180 points forward", abs(g.angles[180]) < 1e-9,
          f"{math.degrees(g.angles[180]):+.1f} deg")
    check("ray 90 points left (+90 deg)", abs(g.angles[90] - math.pi / 2) < 1e-9,
          f"{math.degrees(g.angles[90]):+.1f} deg")
    check("ray 0 points backward, NOT forward",
          abs(abs(g.angles[0]) - math.pi) < 1e-9,
          f"{math.degrees(g.angles[0]):+.1f} deg")


# ═══════════════════════════════════════════════════════════════════════
#  2. CHARACTERISATION: the steering sign bug
# ═══════════════════════════════════════════════════════════════════════

def test_avoidance_steering_direction():
    print("\n2. Reactive avoidance steering direction  [CHARACTERISATION]")
    io = make_sim()

    # Obstacle 20 cm away on the FRONT-LEFT.
    # Rays 155/160/165 sit at +25/+20/+15 deg, i.e. inside AVOID_CONE (50 deg).
    # Note ray 90 would be at +90 deg -- outside the cone, correctly ignored.
    scan = synth_scan({155: 0.20, 160: 0.18, 165: 0.20})
    hit, v_lin, v_ang, _ = reactive_avoid(scan)
    check("avoidance triggers", hit)
    check("asks to turn RIGHT (negative omega)", v_ang < 0, f"v_ang={v_ang:+.2f}")

    vl_buggy, vr_buggy = io.body_to_wheels(v_lin, v_ang, fix_sign=False)
    vl_fixed, vr_fixed = io.body_to_wheels(v_lin, v_ang, fix_sign=True)

    turns_left_buggy = vr_buggy > vl_buggy
    turns_left_fixed = vr_fixed > vl_fixed

    check("BUG present: legacy kinematics steer INTO the left obstacle",
          turns_left_buggy, f"vl={vl_buggy:+.1f} vr={vr_buggy:+.1f}")
    check("fix_sign=True steers away from it",
          not turns_left_fixed, f"vl={vl_fixed:+.1f} vr={vr_fixed:+.1f}")

    if C.FIX_ANGULAR_SIGN:
        print("      NOTE: FIX_ANGULAR_SIGN is ON, so the robot now steers "
              "correctly.")


# ═══════════════════════════════════════════════════════════════════════
#  3. CHARACTERISATION: the safety gate that cannot fire
# ═══════════════════════════════════════════════════════════════════════

def test_safety_hard_stop():
    print("\n3. Safety gate  [CHARACTERISATION + new direction-aware design]")

    fwd = synth_scan({179: 0.25, 180: 0.25, 181: 0.25}, min_range=0.12)
    stop_legacy, factor = safety_check(fwd, fix_distances=False)
    check("LEGACY: 25 cm obstacle ahead does not trip the 6 cm hard stop",
          stop_legacy is False, f"hard_stop={stop_legacy} factor={factor:.2f}")

    stop_fixed, _ = safety_check(fwd, fix_distances=True, travel_dir=+1)
    check("FIXED: same obstacle hard-stops when driving forward",
          stop_fixed is True)

    # THE DOORWAY REGRESSION.
    # The obvious fix -- raise the threshold and keep min() over all 360 rays --
    # freezes the robot every time it passes a wall. SkidBot is 0.25 m wide, so
    # a 0.9 m doorway leaves ~0.30 m clearance per side. An omnidirectional
    # 0.30 m stop would make it impossible to drive through a door.
    doorway = synth_scan({90: 0.32, 270: 0.32, 180: 3.0}, min_range=0.12)
    stop_door, f_door = safety_check(doorway, fix_distances=True, travel_dir=+1)
    check("FIXED: walls 32 cm to either side do NOT stop forward motion",
          stop_door is False and f_door == 1.0,
          f"hard_stop={stop_door} factor={f_door}")

    # Reversing must look BEHIND, not ahead.
    behind = synth_scan({0: 0.25, 5: 0.26, 355: 0.26, 180: 5.0}, min_range=0.12)
    stop_rev_fwd, _ = safety_check(behind, fix_distances=True, travel_dir=+1)
    stop_rev_bwd, _ = safety_check(behind, fix_distances=True, travel_dir=-1)
    check("FIXED: obstacle behind is ignored when driving forward",
          stop_rev_fwd is False)
    check("FIXED: same obstacle stops the robot when reversing",
          stop_rev_bwd is True)

    # Spinning sweeps the whole footprint, so everything counts.
    side = synth_scan({90: 0.20, 180: 5.0}, min_range=0.12)
    stop_spin, _ = safety_check(side, fix_distances=True, travel_dir=0)
    stop_fwd2, _ = safety_check(side, fix_distances=True, travel_dir=+1)
    check("FIXED: spinning stops for an obstacle 20 cm to the side",
          stop_spin is True)
    check("FIXED: driving straight past that same obstacle is allowed",
          stop_fwd2 is False)

    # THE UNFIXABLE CASE. A wall 5 cm ahead reads as INFINITY (Webots returns
    # inf below minRange; an RPLIDAR returns 0.0). Indistinguishable from
    # "clear to the horizon". The robot's own inscribed radius is 0.125 m and
    # minRange is 0.12 m, so the blind spot is bigger than the robot.
    blind = synth_scan({}, min_range=0.12)
    s1, _ = safety_check(blind, fix_distances=False)
    s2, _ = safety_check(blind, fix_distances=True, travel_dir=+1)
    check("blind spot is NOT solvable in software -- needs a bumper (Phase 4)",
          s1 is False and s2 is False,
          "both report 'clear' for a wall at 5 cm")

    openf = synth_scan({180: 4.5, 170: 4.4, 190: 4.6}, min_range=0.12)
    s3, f3 = safety_check(openf, fix_distances=True, travel_dir=+1)
    check("open corridor does not hard-stop", s3 is False and f3 == 1.0)


def test_safety_gate_deadlock():
    """Regression: the gate must never trap the robot beside a wall."""
    print("\n3c. SafetyGate -- deadlock and escape-route regressions")
    from nav_core import SafetyGate

    # Robot stopped, wall 20 cm to the LEFT (ray 90), corridor clear ahead.
    scan = synth_scan({90: 0.20, 180: 3.0}, min_range=0.12)
    gate = SafetyGate(scan, fix_distances=True, max_wheel_speed=15.0)

    lv, rv = gate.filter(0.0, 0.0)
    check("stationary command is not vetoed (no deadlock)",
          gate.intent(0.0, 0.0) == 2 and (lv, rv) == (0.0, 0.0))

    g2 = SafetyGate(scan, True, 15.0)
    lv, rv = g2.filter(10.0, 10.0)
    check("driving forward past a side wall is still allowed",
          lv > 0 and rv > 0, f"vl={lv:.1f} vr={rv:.1f}")

    g3 = SafetyGate(scan, True, 15.0)
    lv, rv = g3.filter(-8.0, 8.0)
    check("spinning next to that wall IS vetoed",
          (lv, rv) == (0.0, 0.0) and g3.vetoed)

    # Wall dead ahead: forward vetoed, but turning away must stay legal.
    ahead = synth_scan({178: 0.25, 180: 0.22, 182: 0.25, 90: 4.0}, min_range=0.12)
    g4 = SafetyGate(ahead, True, 15.0)
    fl, fr = g4.filter(12.0, 12.0)
    check("forward into a wall is vetoed", (fl, fr) == (0.0, 0.0))

    g5 = SafetyGate(ahead, True, 15.0)
    bl, br = g5.filter(-6.0, -6.0)
    check("reversing away from that wall is ALLOWED (escape route preserved)",
          bl < 0 and br < 0, f"vl={bl:.1f} vr={br:.1f}")


# ═══════════════════════════════════════════════════════════════════════
#  3b. NUMPY POLICY EQUIVALENCE
# ═══════════════════════════════════════════════════════════════════════

def test_numpy_policy():
    print("\n3b. NumPy policy backend")
    npz = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "skidbot_policy.npz")
    if not os.path.exists(npz):
        print("      skipped -- run export_policy.py first")
        return

    from policy import NumpyPolicy
    p = NumpyPolicy(npz, quiet=True)

    rng = np.random.default_rng(7)
    acts = [p.select_action(rng.standard_normal(11).astype(np.float32))
            for _ in range(500)]
    check("numpy policy returns valid actions",
          all(0 <= a < 7 for a in acts), f"{len(set(acts))} distinct actions used")

    # Determinism matters: same state must always give the same action.
    s0 = rng.standard_normal(11).astype(np.float32)
    check("numpy policy is deterministic",
          len({p.select_action(s0) for _ in range(50)}) == 1)

    try:
        import torch  # noqa
        from policy import TorchPolicy
        pth = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "..", "fused_controller", "skidbot_best.pth")
        if os.path.exists(pth):
            t = TorchPolicy(pth)
            mism = sum(1 for _ in range(1000)
                       if t.select_action(s := rng.standard_normal(11).astype(np.float32))
                       != p.select_action(s))
            check("numpy matches PyTorch action-for-action", mism == 0,
                  f"{mism}/1000 mismatches")
    except ImportError:
        print("      (PyTorch not installed here -- equivalence was verified "
              "at export time)")

    # And the thing that actually matters on a Pi.
    import time as _t
    st = rng.standard_normal(11).astype(np.float32)
    t0 = _t.perf_counter()
    for _ in range(2000):
        p.select_action(st)
    us = (_t.perf_counter() - t0) / 2000 * 1e6
    print(f"      inference: {us:.0f} us/call  "
          f"(~{us*3.5:.0f} us est. on a Pi 4; control budget is 32000 us)")


def test_vectorised_mapping():
    """
    The rewrite must not change what the planner decides.

    NOTE ON TEST DESIGN. My first version of this test fed both mappers
    hand-made scans that kept the walls at a fixed distance while the pose
    moved. That is not a world -- it is a smear, and the cells near L_THRESH
    flip on noise. I spent four rounds "fixing" the mapper to chase a
    disagreement that my own test data had manufactured.

    So this drives SimIO along a real trajectory and feeds BOTH mappers the
    identical (pose, scan) pairs from a consistent world.

    Lesson worth more than the optimisation: when a test disagrees with you,
    check the test before you change the code.
    """
    print("\n3d. Vectorised mapping vs the naive reference")
    import time as _t

    io = make_sim()
    poses, scans = [], []
    for k in range(40):
        io.set_wheel_velocities(6.0, 6.0 if k % 12 else 2.0)   # drive and curve
        io.step()
        poses.append(io.get_pose())
        scans.append(io.get_scan())

    MAX = 4.0
    ga, gb = OccupancyGrid(), OccupancyGrid()
    t0 = _t.perf_counter()
    for p, s in zip(poses, scans):
        ga.update_from_scan(p, s, fast_clamp=True, vectorised=False, max_ray=MAX)
    tn = (_t.perf_counter() - t0) / len(poses)
    t0 = _t.perf_counter()
    for p, s in zip(poses, scans):
        gb.update_from_scan(p, s, vectorised=True, max_ray=MAX)
    tv = (_t.perf_counter() - t0) / len(poses)

    check("vectorised mapping is substantially faster", tv < tn / 2,
          f"{tn*1000:.1f} ms -> {tv*1000:.1f} ms  ({tn/tv:.1f}x)")

    A, B = ga.occ_int8(), gb.occ_int8()
    oa, ob = (A == 1), (B == 1)
    iou = (oa & ob).sum() / max(1, (oa | ob).sum()) * 100
    check("occupied cells agree closely", iou > 80,
          f"IoU {iou:.1f}%  (naive {oa.sum()}, vec {ob.sum()})")

    # The map exists to be planned on. Cell-by-cell equality is the WRONG
    # equivalence test: sampling and Bresenham are different rasterisations and
    # will never match exactly. What must not change is the planner's decision.
    planner = Planner()
    start_rc = ga.world_to_cell(poses[-1].x, poses[-1].y)
    same = total = 0
    for gx, gy in [(4.0, 0.0), (2.0, 0.8), (5.5, -0.5), (1.0, -0.9)]:
        goal = ga.world_to_cell(gx, gy)
        pa = planner.plan(A, start_rc, goal)
        pb = planner.plan(B, start_rc, goal)
        total += 1
        if bool(pa) == bool(pb) and abs(len(pa) - len(pb)) <= max(2, 0.05 * len(pa)):
            same += 1
    check("planner reaches the same decision on both maps", same == total,
          f"{same}/{total} goals")


# ═══════════════════════════════════════════════════════════════════════
#  4. CHARACTERISATION: the missing motor command
# ═══════════════════════════════════════════════════════════════════════

def test_motor_command_gap():
    print("\n4. Motor command on every tick  [CHARACTERISATION]")
    io = make_sim()
    nav = Navigator(io=io, policy=HeadingPolicy(), telemetry=NullTelemetry())

    # Put the robot into the failure state: AUTO, moving, no path.
    nav.mode = 'AUTO'
    nav.path_world = []
    nav.goal_cell = None
    io.set_wheel_velocities(10.0, 10.0)     # already driving at ~0.4 m/s

    io.step()
    nav.tick()

    still_driving = abs(io._vl) > 1e-6 or abs(io._vr) > 1e-6
    if C.FIX_ALWAYS_COMMAND_MOTORS:
        check("FIX on: wheels are commanded to zero", not still_driving,
              f"vl={io._vl:.2f} vr={io._vr:.2f}")
    else:
        check("BUG present: no command issued, wheels keep spinning",
              still_driving, f"vl={io._vl:.2f} vr={io._vr:.2f}")


# ═══════════════════════════════════════════════════════════════════════
#  5. END TO END
# ═══════════════════════════════════════════════════════════════════════

def test_end_to_end(steps_manual=60, steps_auto=400, verbose=False):
    print("\n5. End-to-end: explore, plan, drive")
    io = make_sim()
    grid = OccupancyGrid()
    tele = NullTelemetry()
    nav = Navigator(io=io, policy=HeadingPolicy(), grid=grid,
                    planner=Planner(), telemetry=tele)

    # ── drive forward in MANUAL to build some map ─────────────────────
    io.script([Command(teleop=(0.35, 0.35))] * steps_manual)
    for _ in range(steps_manual):
        if not io.step():
            break
        nav.tick()

    known = int((grid.grid != 0).sum())
    check("mapping produced a non-empty map", known > 1000,
          f"{known} cells touched")

    x0, y0, _ = io.true_pose
    check("robot moved forward in MANUAL", x0 > 0.3, f"x={x0:.2f} m")

    # ── switch to AUTO and set a goal further down the corridor ───────
    io.script([Command(toggle_auto=True)])
    io.step()
    nav.tick()
    check("mode switched to AUTO", nav.mode == 'AUTO', nav.mode)

    goal_r, goal_c = grid.world_to_cell(6.0, 0.0)
    tele.inject_goal(goal_r, goal_c)

    io.step()
    nav.tick()
    check("planner produced a path", len(nav.path_world) > 0,
          f"{len(nav.path_world)} waypoints; A* {nav.planner.stats}")

    # ── run ───────────────────────────────────────────────────────────
    start_d = math.hypot(6.0 - x0, 0.0 - y0)
    modes = {}
    for _ in range(steps_auto):
        if not io.step():
            break
        nav.tick()
        modes[nav.mode] = modes.get(nav.mode, 0) + 1
        if nav.goal_cell is None and not nav.path_world:
            break

    x1, y1, _ = io.true_pose
    end_d = math.hypot(6.0 - x1, 0.0 - y1)
    check("robot made progress toward the goal", end_d < start_d,
          f"{start_d:.2f} m -> {end_d:.2f} m")
    check("no crash through the full run", True)

    print(f"      modes visited: {modes}")
    print(f"      final pose: x={x1:.2f} y={y1:.2f}")
    print(f"      timing: {nav.timing_report()}")

    # The headline performance number, on THIS machine. A Pi 4 is ~3.5x slower.
    t = np.array(nav.tick_times)
    if len(t):
        mean_ms = t.mean() * 1000
        print(f"\n      Estimated Pi 4 control rate: "
              f"{1000/(mean_ms*3.5):.1f} Hz "
              f"(budget is {1/io.control_period:.0f} Hz)")


# ═══════════════════════════════════════════════════════════════════════

def main():
    print("=" * 70)
    print("PharmaBot headless test rig -- no Webots, no hardware")
    print("=" * 70)
    active = [k for k, v in vars(C).items() if k.startswith("FIX_") and v]
    print("Active FIX_* flags: " + (", ".join(active) if active else "none (Phase 1 baseline)"))

    test_scan_geometry()
    test_avoidance_steering_direction()
    test_safety_hard_stop()
    test_safety_gate_deadlock()
    test_numpy_policy()
    test_vectorised_mapping()
    test_motor_command_gap()
    test_end_to_end()

    print("\n" + "=" * 70)
    failed = [n for n, ok in _results if not ok]
    print(f"{len(_results) - len(failed)}/{len(_results)} checks passed")
    if failed:
        print("FAILED:")
        for n in failed:
            print("  - " + n)
        return 1
    print("All checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
