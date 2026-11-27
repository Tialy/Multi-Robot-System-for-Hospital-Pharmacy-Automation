#!/usr/bin/env python3
"""
test_proto_conventions.py -- lint the robot MODEL, not just the code.
======================================================================

    python3 test_proto_conventions.py

WHY THIS EXISTS
---------------
Every test in this project until now checked the software against SimIO. SimIO
implements the convention the software *intends*. So when SkidBot.proto modelled
a different robot -- flat pancake wheels, and an axle sign that drove the robot
backwards -- the tests and the code agreed with each other and both were wrong
about the machine. 33/33 passed while the real robot could not follow a path.

The gap is that nothing ever read the .proto. This does. It is deliberately
static -- no Webots, no physics -- because the faults it catches are things you
can see in the text once you know to look:

    rotation 1 0 0 0      an angle of ZERO, documented as a 90 degree rotation
    axis   0 0 1          the sign that reverses the drive direction

Both cost days. Both are one grep.

The training robot, controllers/2nd/SkidBot.proto, is used as the reference:
it is the machine the shipped policy was actually trained on, so where the two
models disagree about a convention, the deployed one is the one that is wrong.
"""

import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEPLOY = os.path.join(HERE, "..", "..", "protos", "SkidBot.proto")
TRAIN = os.path.join(HERE, "..", "2nd", "SkidBot.proto")

PASS = FAIL = 0


def check(cond, label, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"  [{detail}]" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"  [{detail}]" if detail else ""))


def wheel_blocks(text):
    """(joint, motor, axis, anchor, geom_rotation, bound_rotation) per wheel."""
    out = []
    for m in re.finditer(
            r'DEF ((?:FL|FR|RL|RR)_JOINT) HingeJoint \{(.*?)\n      \}',
            text, re.S):
        blk = m.group(2)
        ax = re.search(r'axis\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', blk)
        an = re.search(r'anchor\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', blk)
        nm = re.search(r'RotationalMotor \{\s*name\s+"(\w+)"', blk)
        # rotation applied to the wheel MESH and to the boundingObject
        geom = re.search(r'children \[\s*(?:Pose|Transform) \{\s*'
                         r'rotation ([-\d.]+) ([-\d.]+) ([-\d.]+) ([-\d.]+)',
                         blk)
        bound = re.search(r'boundingObject (?:Pose|Transform) \{\s*'
                          r'rotation ([-\d.]+) ([-\d.]+) ([-\d.]+) ([-\d.]+)',
                          blk)
        cyl = re.search(r'Cylinder \{ radius ([\d.]+) height ([\d.]+)', blk)
        out.append(dict(
            joint=m.group(1), motor=nm.group(1) if nm else "?",
            axis=tuple(map(float, ax.groups())) if ax else None,
            anchor=tuple(map(float, an.groups())) if an else None,
            geom_rot=tuple(map(float, geom.groups())) if geom else None,
            bound_rot=tuple(map(float, bound.groups())) if bound else None,
            radius=float(cyl.group(1)) if cyl else None,
        ))
    return out


def cylinder_axis_after(rot):
    """Where does a Webots Cylinder's default +Y axis point after `rot`?"""
    if rot is None:
        return (0.0, 1.0, 0.0)
    ax, ay, az, th = rot
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    v = (0.0, 1.0, 0.0)
    c, s = math.cos(th), math.sin(th)
    dot = ax * v[0] + ay * v[1] + az * v[2]
    cross = (ay * v[2] - az * v[1], az * v[0] - ax * v[2], ax * v[1] - ay * v[0])
    return tuple(v[i] * c + cross[i] * s + (ax, ay, az)[i] * dot * (1 - c)
                 for i in range(3))


def parallel(a, b, tol=1e-3):
    cx = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0])
    return math.sqrt(sum(c * c for c in cx)) < tol


print("=" * 72)
print("SkidBot.proto -- model conventions")
print("=" * 72)

deploy = wheel_blocks(open(DEPLOY).read())
train = wheel_blocks(open(TRAIN).read()) if os.path.exists(TRAIN) else []

print("\n1. All four wheels present and named")
check(len(deploy) == 4, "four HingeJoints found", f"{len(deploy)}")
check({w["motor"] for w in deploy} ==
      {"fl_motor", "fr_motor", "rl_motor", "rr_motor"},
      "motors named fl/fr/rl/rr",
      ", ".join(sorted(w["motor"] for w in deploy)))

print("\n2. The wheel is a WHEEL, not a pancake")
print("   A Webots Cylinder's default axis is +Y. The axle is horizontal, so")
print("   the mesh must be rotated onto the joint axis. An identity rotation")
print("   leaves a horizontal disc that cannot roll -- the original fault.")
for w in deploy:
    if w["axis"] is None:
        continue
    cyl = cylinder_axis_after(w["geom_rot"])
    ok = parallel(cyl, w["axis"])
    check(ok, f"{w['joint']}: mesh cylinder axis lies along the axle",
          f"rot={w['geom_rot']} -> cyl axis "
          f"({cyl[0]:+.2f},{cyl[1]:+.2f},{cyl[2]:+.2f}) vs axle {w['axis']}")

print("\n3. Collision matches what you can see")
for w in deploy:
    check(w["geom_rot"] == w["bound_rot"],
          f"{w['joint']}: boundingObject rotation equals the mesh rotation",
          f"mesh={w['geom_rot']} bound={w['bound_rot']}")

print("\n4. Drive sense: positive motor velocity must move the robot FORWARD")
print("   Contact point sits directly below the axle. v = omega x r; the robot")
print("   moves opposite to the contact point. Worked out per wheel:")


def forward_sign(axis, up):
    """+1 if positive wheel speed drives +X, -1 if it drives -X."""
    r = tuple(-u * 1.0 for u in up)                 # downward unit vector
    w = axis
    cross = (w[1] * r[2] - w[2] * r[1], w[2] * r[0] - w[0] * r[2],
             w[0] * r[1] - w[1] * r[0])
    return -1.0 if cross[0] > 0 else 1.0            # robot moves opposite


for w in deploy:
    s = forward_sign(w["axis"], (0.0, 1.0, 0.0))    # deployed world is Y-up
    check(s > 0, f"{w['joint']}: positive velocity drives forward",
          f"axis {w['axis']} -> {'forward' if s > 0 else 'BACKWARD'}")

if train:
    print("\n5. Agreement with the robot the policy was TRAINED on")
    print("   Training world is Z-up, deployment is Y-up, so the axis vectors")
    print("   differ by construction. What must match is the resulting sign.")
    ts = forward_sign(train[0]["axis"], (0.0, 0.0, 1.0))
    ds = forward_sign(deploy[0]["axis"], (0.0, 1.0, 0.0))
    check(ts == ds,
          "positive velocity means the same thing on both robots",
          f"training {'forward' if ts > 0 else 'backward'}, "
          f"deployed {'forward' if ds > 0 else 'backward'}")

    tl = [w for w in train if w["motor"] == "fl_motor"][0]
    dl = [w for w in deploy if w["motor"] == "fl_motor"][0]
    # training Z-up: +Y is left.  deployed Y-up with pose frame (x,-z): -Z is left.
    check(tl["anchor"][1] > 0 and dl["anchor"][2] < 0,
          "fl_motor is on the left-hand side of BOTH robots",
          f"training y={tl['anchor'][1]:+.2f}, deployed z={dl['anchor'][2]:+.2f}")
    check(abs(tl["radius"] - dl["radius"]) < 1e-6,
          "same wheel radius on both", f"{tl['radius']} vs {dl['radius']}")
else:
    print("\n5. Training PROTO not found; cross-check skipped.")

print("\n6. Ride height implied by the model")
w = deploy[0]
axle_y = w["anchor"][1]
ride = w["radius"] - axle_y
print(f"   wheel radius {w['radius']:.3f} m, axle at local Y={axle_y:+.3f} m")
print(f"   -> the robot origin must sit {ride:.3f} m above the floor.")
print(f"      Set the SkidBot translation's Y to {ride:.3f} in the world file;")
print(f"      starting lower drives the wheels through the ground on load.")

print("\n" + "=" * 72)
print(f"{PASS}/{PASS+FAIL} checks passed" + (f"   ({FAIL} FAILED)" if FAIL else ""))
print("=" * 72)
sys.exit(1 if FAIL else 0)
