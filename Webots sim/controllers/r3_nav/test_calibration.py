#!/usr/bin/env python3
"""
test_calibration.py -- prove the stack survives a mis-wired robot.
===================================================================

    python3 test_calibration.py

THE POINT

Every earlier test in this project ran against a simulator that implemented the
convention the code *intended*. So when the robot model disagreed, the tests
and the code agreed with each other and both were wrong about the machine.
33/33 passed while the robot could not follow a path.

`SimIO` here has two switches, `invert` and `swap`, that wire the robot the
wrong way ON PURPOSE. These tests build all four robots -- correct, inverted,
swapped, both -- and require that after calibration the stack drives every one
of them correctly. That is a claim about the *mechanism*, and it holds no
matter which way the real SkidBot turns out to be wired.

If I have the real robot's sign wrong again, calibration finds it at startup
and the robot still drives. That is the whole design.
"""

import math
import sys

import numpy as np

sys.path.insert(0, ".")

import calib                                     # noqa: E402
import frames                                    # noqa: E402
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


def open_world(size_m=40.0, res=0.05):
    n = int(size_m / res)
    w = np.zeros((n, n), dtype=bool)
    w[0, :] = w[-1, :] = w[:, 0] = w[:, -1] = True
    return w, (n // 2, n // 2)


def make(invert=False, swap=False, slip=1.0, noise=0.0):
    world, origin = open_world()
    return SimIO(world_map=world, res=0.05, origin_rc=origin,
                 start=(0.0, 0.0, 0.0), n_rays=360, fov=2 * math.pi,
                 min_range=0.12, max_range=5.0, control_period=0.032,
                 max_wheel_speed=15.0, wheel_radius=0.04, track_width=0.22,
                 invert=invert, swap=swap, slip=slip, noise=noise)


def body_move(io, model, v, omega, seconds):
    """Command a body velocity through the calibrated model and measure."""
    p0 = io.get_pose()
    l, r = model.apply(*model.body_to_wheels(v, omega))
    io.set_wheels_raw(l, r)
    for _ in range(int(seconds / io.control_period())):
        io.step()
    io.set_wheels_raw(0.0, 0.0)
    io.step()
    p1 = io.get_pose()
    along = ((p1.x - p0.x) * math.cos(p0.yaw)
             + (p1.y - p0.y) * math.sin(p0.yaw))
    return along, frames.wrap(p1.yaw - p0.yaw)


print("=" * 74)
print("DRIVE CALIBRATION -- against robots wired wrong on purpose")
print("=" * 74)

print("\n1. Does calibration identify the wiring?")
print(f"   {'robot as built':<26} {'detected':<26} correct?")
print("   " + "-" * 62)
models = {}
for inv in (False, True):
    for sw in (False, True):
        io = make(invert=inv, swap=sw)
        m = calib.measure(io, verbose=False)
        models[(inv, sw)] = m
        built = f"invert={inv}, swap={sw}"
        found = f"invert={m.invert}, swap={m.swap}"
        ok = (m.invert == inv and m.swap == sw)
        print(f"   {built:<26} {found:<26} {'yes' if ok else 'NO'}")
        check(ok, f"identified ({inv}, {sw})", found)

print("\n2. After calibration, does every robot drive correctly?")
print("   commanding +0.20 m/s and +0.8 rad/s (forward, turning LEFT)")
print(f"   {'robot':<22} {'forward (m)':>12} {'yaw (deg)':>12}")
print("   " + "-" * 50)
for (inv, sw), m in models.items():
    io = make(invert=inv, swap=sw)
    fwd, _ = body_move(io, m, 0.20, 0.0, 2.0)
    io = make(invert=inv, swap=sw)
    _, turn = body_move(io, m, 0.0, 0.8, 1.0)
    print(f"   invert={str(inv):<5} swap={str(sw):<5} {fwd:+12.3f} "
          f"{math.degrees(turn):+12.1f}")
    check(fwd > 0.15, f"({inv},{sw}) drives FORWARD on a +v command",
          f"{fwd:+.3f} m")
    check(turn > 0.1, f"({inv},{sw}) turns LEFT on a +omega command",
          f"{math.degrees(turn):+.1f} deg")

print("\n3. Are the measured gains right, not just the signs?")
for (inv, sw), m in models.items():
    check(abs(m.k_v - 0.04) < 0.002,
          f"({inv},{sw}) effective radius recovers the true 0.0400 m/rad",
          f"{m.k_v:.4f}")
    check(abs(m.k_w - 0.04 / 0.22) < 0.01,
          f"({inv},{sw}) effective k_w recovers R/track = 0.1818",
          f"{m.k_w:.4f}")

print("\n4. Commanded velocity vs achieved velocity")
m = models[(False, False)]
print(f"   {'commanded':>12} {'achieved':>12}   {'error':>8}")
print("   " + "-" * 40)
for v in (0.10, 0.20, 0.35):
    io = make()
    fwd, _ = body_move(io, m, v, 0.0, 2.0)
    got = fwd / 2.0
    print(f"   {v:10.2f} m/s {got:10.3f} m/s {100*(got-v)/v:+7.1f}%")
    check(abs(got - v) / v < 0.05, f"v={v} m/s is delivered within 5%",
          f"{got:.3f}")
for om in (0.4, 0.8, 1.5):
    io = make()
    _, turn = body_move(io, m, 0.0, om, 1.0)
    got = turn / 1.0
    check(abs(got - om) / om < 0.05, f"omega={om} rad/s delivered within 5%",
          f"{got:.3f}")

print("\n5. Calibration REFUSES a robot it cannot characterise")
io = make(slip=0.01)                     # wheels turn, robot barely moves
try:
    calib.measure(io, verbose=False)
    check(False, "no-traction robot is rejected", "it returned a model")
except calib.CalibrationError as e:
    check("No traction" in str(e) or "moved only" in str(e),
          "no-traction robot is rejected with a useful message", str(e)[:64])

print("\n6. Noise does not fool it")
for inv, sw in ((False, False), (True, True)):
    io = make(invert=inv, swap=sw, noise=0.02)
    m = calib.measure(io, verbose=False)
    check(m.invert == inv and m.swap == sw,
          f"({inv},{sw}) identified with 2 cm of scan noise",
          f"invert={m.invert} swap={m.swap}")

print("\n7. Frame conventions")
o, b = frames.self_check(verbose=False)
check(b == 0, "frames.py self-check", f"{o}/{o+b}")

print("\n" + "=" * 74)
print(f"{PASS}/{PASS+FAIL} checks passed" + (f"   ({FAIL} FAILED)" if FAIL else ""))
print("=" * 74)
sys.exit(1 if FAIL else 0)
