#!/usr/bin/env python3
"""
calibrate_wheels.py -- measure R3's drive conventions instead of assuming them.
================================================================================

Set the SkidBot node's `controller` field to "calibrate_wheels", run for about
fifteen seconds, read the console, then set it back to "pharmabot".

WHY THIS EXISTS
---------------
The wheel conventions in SkidBot.proto were wrong in two ways at once, and both
were invisible: a rotation of angle ZERO documented as a 90 degree rotation, and
an axle sign that made positive motor velocity drive this robot backwards
relative to the robot the RL policy was trained on.

Neither shows up in the world file. Neither shows up in the headless rig, because
SimIO implements the *intended* convention rather than the *modelled* one -- so
the tests agreed with the code and both were wrong about the robot. The only way
to be sure is to command a known input and measure the resulting motion in the
actual simulator.

It asserts nothing and changes nothing. It reports six facts, every one of which
the navigation stack silently assumes:

    1. does positive wheel velocity move the robot forward?
    2. does the "left" command drive the left-hand wheels?
    3. does ACTION_TABLE action 3 ("spin left") actually turn left?
    4. what is the effective rolling radius, measured?
    5. what is the resting ride height -- is it on its wheels or its belly?
    6. does the pose frame agree with the direction of travel?
"""

import math

from controller import Supervisor

MAX_SPEED = 15.0

# Must match controllers/pharmabot/config.py and the training env.py.
ACTION_TABLE = [
    (1.0, 1.0), (0.5, 0.5), (-0.5, -0.5),
    (-1.0, 1.0), (1.0, -1.0), (0.0, 0.5), (0.5, 0.0),
]

robot = Supervisor()
ts = int(robot.getBasicTimeStep())
node = robot.getSelf()

motors, sensors = {}, {}
for n in ("fl", "fr", "rl", "rr"):
    m = robot.getDevice(f"{n}_motor")
    s = robot.getDevice(f"{n}_sensor")
    m.setPosition(float("inf"))
    m.setVelocity(0.0)
    if s:
        s.enable(ts)
    motors[n], sensors[n] = m, s


def pose():
    """The same 2D frame robot_io.WebotsIO.get_pose() builds: (x, -z, yaw)."""
    p = node.getField("translation").getSFVec3f()
    r = node.getField("rotation").getSFRotation()
    yaw = r[3] if r[1] > 0 else -r[3]
    return p[0], -p[2], math.atan2(math.sin(yaw), math.cos(yaw)), p[1]


def drive(lv, rv, seconds):
    motors["fl"].setVelocity(lv)
    motors["rl"].setVelocity(lv)
    motors["fr"].setVelocity(rv)
    motors["rr"].setVelocity(rv)
    for _ in range(int(seconds * 1000 / ts)):
        if robot.step(ts) == -1:
            return
    for m in motors.values():
        m.setVelocity(0.0)
    for _ in range(int(500 / ts)):
        robot.step(ts)


def settle(seconds=2.0):
    for _ in range(int(seconds * 1000 / ts)):
        robot.step(ts)


print("=" * 70)
print("R3 WHEEL CALIBRATION -- measuring, not assuming")
print("=" * 70)

settle(2.0)
x0, y0, yaw0, h0 = pose()

print("\n5. RIDE HEIGHT")
print(f"   robot origin rests at Y = {h0:.4f} m")
print("   on 0.04 m wheels with the axle at local Y=-0.03 -> expect 0.0700 m")
print("   resting on the chassis belly instead              -> expect 0.0300 m")
if abs(h0 - 0.07) < 0.012:
    print("   -> standing on its wheels. Good.")
elif abs(h0 - 0.03) < 0.012:
    print("   -> ON ITS BELLY. The wheel boundingObjects are not holding it")
    print("      up, so there is no rolling contact at all.")
else:
    print("   -> neither; check the world file's translation for this node.")

# ── 1. forward sense ─────────────────────────────────────────────────
v = 0.3 * MAX_SPEED
drive(v, v, 2.0)
x1, y1, yaw1, _ = pose()
fwd = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
print(f"\n1. DRIVE SENSE   both wheels +{v:.1f} rad/s for 2 s")
print(f"   moved {fwd:+.3f} m along its own heading")
if fwd > 0.02:
    print("   -> POSITIVE = FORWARD. Correct.")
elif fwd < -0.02:
    print("   -> POSITIVE = BACKWARD. The joint axis sign is wrong; the PROTO")
    print("      needs `axis 0 0 -1` on all four wheels.")
else:
    print("   -> barely moved. No traction: the wheels are not touching, or")
    print("      the boundingObjects are degenerate.")

# ── 4. effective rolling radius ──────────────────────────────────────
print("\n4. ROLLING RADIUS")
if sensors["fl"]:
    a0 = sensors["fl"].getValue()
    drive(v, v, 2.0)
    a1 = sensors["fl"].getValue()
    x2, y2, _, _ = pose()
    dist = math.hypot(x2 - x1, y2 - y1)
    dtheta = abs(a1 - a0)
    if dtheta > 0.1:
        print(f"   wheel turned {dtheta:.2f} rad, robot moved {dist:.3f} m")
        print(f"   -> effective radius {dist/dtheta:.4f} m   (PROTO says 0.0400)")
        print("      A large shortfall means it is sliding, not rolling.")
    else:
        print("   the wheel did not turn; motor or sensor problem.")
else:
    print("   no PositionSensor on fl_motor; skipped.")

# ── 2. which side is which ───────────────────────────────────────────
xa, ya, yawa, _ = pose()
drive(v, 0.0, 1.5)                                   # left wheels only
_, _, yawb, _ = pose()
dyaw = math.atan2(math.sin(yawb - yawa), math.cos(yawb - yawa))
print("\n2. SIDE MAPPING   left command only, right stopped")
print(f"   yaw changed {math.degrees(dyaw):+.1f} deg")
if dyaw < -1e-3:
    print("   -> driving the left side turns the robot RIGHT. Correct.")
elif dyaw > 1e-3:
    print("   -> the 'left' command turned the robot LEFT: the left/right")
    print("      motor mapping in set_wheel_velocities() is swapped.")
else:
    print("   -> no rotation; check traction.")

# ── 3. does ACTION_TABLE mean what it says ───────────────────────────
lf, rf = ACTION_TABLE[3]                             # "spin left"
xa, ya, yawa, _ = pose()
drive(lf * MAX_SPEED * 0.3, rf * MAX_SPEED * 0.3, 1.5)
_, _, yawb, _ = pose()
dyaw = math.atan2(math.sin(yawb - yawa), math.cos(yawb - yawa))
print("\n3. ACTION TABLE   action 3, labelled 'spin left'")
print(f"   yaw changed {math.degrees(dyaw):+.1f} deg")
if dyaw > 1e-3:
    print("   -> turns LEFT (CCW, +yaw). The policy's actions mean what they")
    print("      say, and match the training environment.")
elif dyaw < -1e-3:
    print("   -> turns RIGHT. Every action the RL policy picks comes out")
    print("      mirrored. This is the fault that made AUTO mode unusable.")
else:
    print("   -> no rotation.")

# ── 6. pose frame self-consistency ───────────────────────────────────
xa, ya, yawa, _ = pose()
drive(v, v, 1.5)
xb, yb, _, _ = pose()
if math.hypot(xb - xa, yb - ya) > 0.02:
    moved = math.atan2(yb - ya, xb - xa)
    err = math.degrees(abs(math.atan2(math.sin(moved - yawa),
                                      math.cos(moved - yawa))))
    print("\n6. POSE FRAME")
    print(f"   drove straight; travel direction differs from reported yaw by "
          f"{err:.1f} deg")
    if err < 15:
        print("   -> pose frame and heading agree.")
    elif err > 165:
        print("   -> travelling backwards relative to its own heading, which")
        print("      is the same fault as check 1.")
    else:
        print("   -> yaw does NOT match the direction of travel: the (x, -z)")
        print("      frame or the yaw sign extraction is wrong.")
else:
    print("\n6. POSE FRAME   skipped -- the robot did not move.")

print("\n" + "=" * 70)
print("Set the SkidBot controller back to 'pharmabot' when you are done.")
print("=" * 70)

while robot.step(ts) != -1:
    pass
