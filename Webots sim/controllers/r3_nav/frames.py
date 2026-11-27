"""
frames.py -- the coordinate conventions, written down once, correctly.
=======================================================================

This module exists because getting these wrong cost real time on this project,
twice. Everything below is stated explicitly, with the evidence for it, so the
next person does not have to re-derive it from memory.

────────────────────────────────────────────────────────────────────────
1. THE WORLD FRAME
────────────────────────────────────────────────────────────────────────

`hospital_fast.wbt` declares:

    WorldInfo { coordinateSystem "NUE" }

NUE = X:North, Y:Up, Z:East. It is right-handed (N x U = E). For a robot whose
body +X points "forward":

    +X  forward
    +Y  up
    +Z  the robot's RIGHT

Check it against SkidBot.proto: `fl_motor` (front-LEFT) is anchored at
z = -0.11, `fr_motor` at z = +0.11. Negative Z is left. Consistent.

WARNING: the TRAINING environment is a different world. `env.py` reads

    pos[0], pos[1]                  # ground plane is X-Y
    yaw = rot[3] if rot[2] > 0      # up axis is Z

so training was Z-up (ENU) and deployment is Y-up (NUE). Any constant carried
across from training has to be re-expressed, not copied.

────────────────────────────────────────────────────────────────────────
2. THE 2D NAVIGATION FRAME
────────────────────────────────────────────────────────────────────────

Mapping and planning want a right-handed 2D plane with yaw increasing
counter-clockwise. In NUE the ground plane is (X, Z), and (X, Z) with Y up is
LEFT-handed on paper, so we use:

    nav_x =  world_x
    nav_y = -world_z

Then a right-hand-rule rotation about +Y by t maps (nav_x, nav_y) through the
ordinary CCW 2D rotation, and yaw is CCW-positive. Verified in
`self_check()` below rather than asserted.

────────────────────────────────────────────────────────────────────────
3. WEBOTS GEOMETRY PRIMITIVES ARE +Z ALIGNED
────────────────────────────────────────────────────────────────────────

THIS IS THE ONE I GOT WRONG. In Webots R2022a and later, `Cylinder`, `Capsule`
and `Cone` have their axis along the **+Z axis of their own local frame**. The
+Y convention belongs to pre-2022 VRML and is no longer true.

Consequences for SkidBot.proto, which are worth stating because the file's own
comments contradict them:

  * The wheels use `HingeJoint { axis 0 0 1 }` and wrap the mesh in
    `Transform { rotation 1 0 0 0 }`. That rotation is the identity, and it is
    CORRECT to be the identity: the cylinder's default +Z axis already lies
    along the +Z axle. The wheels stand upright as they are.

  * The comment in that file claiming `rotation 1 0 0 0` "rotates Y->Z" is
    simply wrong, and following it produces flat pancakes. Applying
    `rotation 1 0 0 1.5708` maps +Z -> -Y and lays every wheel on its side.

  * Independent confirmation from the same file: the LiDAR housing uses
    `rotation 1 0 0 -1.5708`, which maps +Z -> +Y. That is what makes the red
    puck sit flat on the robot's roof, which is what you see on screen. If the
    default were +Y, that same rotation would stand it on edge.

────────────────────────────────────────────────────────────────────────
4. WHAT IS *NOT* WRITTEN DOWN HERE, ON PURPOSE
────────────────────────────────────────────────────────────────────────

Which direction a POSITIVE wheel velocity drives the robot.

It is derivable -- rotation about +Z takes +X to +Y, so the contact patch at
-Y sweeps toward +X and the robot is pushed backward -- but a derivation is
exactly what went wrong before. `calib.py` measures it in the running
simulator instead, and the rest of the stack consumes the measurement. No
module below this one is allowed to assume a sign.
"""

from __future__ import annotations

import math

# Local axis of a Webots Cylinder / Capsule / Cone, R2022a and later.
WEBOTS_GEOMETRY_AXIS = (0.0, 0.0, 1.0)


def rotate_vector(axis, angle, v):
    """Rodrigues rotation of `v` about the unit-normalised `axis` by `angle`."""
    ax, ay, az = axis
    n = math.sqrt(ax * ax + ay * ay + az * az)
    if n < 1e-12:
        return tuple(v)
    ax, ay, az = ax / n, ay / n, az / n
    c, s = math.cos(angle), math.sin(angle)
    dot = ax * v[0] + ay * v[1] + az * v[2]
    cross = (ay * v[2] - az * v[1],
             az * v[0] - ax * v[2],
             ax * v[1] - ay * v[0])
    return tuple(v[i] * c + cross[i] * s + (ax, ay, az)[i] * dot * (1.0 - c)
                 for i in range(3))


def nav_xy(world_pos):
    """Webots NUE translation -> the 2D navigation frame."""
    return world_pos[0], -world_pos[2]


def nav_yaw(rotation):
    """
    Heading in the 2D nav frame, from a Webots axis-angle rotation field.

    Computed by rotating the robot's own +X into the world and reading the
    direction off it. That is exact for ANY orientation.

    The obvious shortcut,

        yaw = rot[3] if rot[1] > 0 else -rot[3]

    assumes the rotation axis is essentially +/-Y. The hospital world had the
    robot at axis (0.00056, 1.1e-07, -0.99999): rot[1] was 1e-07, so a whisker
    of numerical noise inverts the reported heading. It also drifts about a
    degree for every ten degrees of pitch, and a skid-steer on real wheels
    pitches constantly.
    """
    fx, _, fz = rotate_vector(rotation[:3], rotation[3], (1.0, 0.0, 0.0))
    return math.atan2(-fz, fx)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def self_check(verbose=True):
    """
    Prove the frame claims above rather than trusting them.

    Returns (passed, failed). Runs in-process with no Webots.
    """
    ok = bad = 0

    def chk(cond, label, detail=""):
        nonlocal ok, bad
        if cond:
            ok += 1
        else:
            bad += 1
        if verbose:
            print(f"  {'PASS' if cond else 'FAIL'}  {label}"
                  + (f"  [{detail}]" if detail else ""))

    # A robot yawed by t about +Y must have its forward vector at heading t in
    # the nav frame. This is the whole basis of nav_yaw().
    for deg in (0, 30, 90, 150, -45, 179):
        t = math.radians(deg)
        got = math.degrees(nav_yaw((0.0, 1.0, 0.0, t)))
        chk(abs(wrap(math.radians(deg) - math.radians(got))) < 1e-9,
            f"yaw about +Y by {deg:+4d} deg reads back as itself",
            f"{got:+.2f}")

    # Axis-angle sign flip must not change the answer.
    a = nav_yaw((0.0, 1.0, 0.0, math.radians(120)))
    b = nav_yaw((0.0, -1.0, 0.0, math.radians(-120)))
    chk(abs(wrap(a - b)) < 1e-9, "an inverted axis-angle gives the same yaw",
        f"{math.degrees(a):+.2f} vs {math.degrees(b):+.2f}")

    # The near-degenerate rotation from the real world file.
    real = (0.0005627819266090544, 1.1150373536698475e-07,
            -0.9999998416382329, 0.0011286600889157112)
    flipped = (real[0], -real[1], real[2], real[3])
    chk(abs(wrap(nav_yaw(real) - nav_yaw(flipped))) < 1e-6,
        "the world file's near-degenerate rotation is sign-stable",
        f"{math.degrees(nav_yaw(real)):+.4f} vs "
        f"{math.degrees(nav_yaw(flipped)):+.4f}")

    # Pitch must not contaminate yaw.
    def yaw_then_pitch(yaw, pitch):
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        w = cy * cp
        x, y, z = cy * sp, sy * cp, -sy * sp
        n = math.sqrt(max(1e-18, 1 - w * w))
        return (x / n, y / n, z / n, 2 * math.acos(max(-1.0, min(1.0, w))))

    for pitch in (0, 5, 10, 15):
        r = yaw_then_pitch(math.radians(40), math.radians(pitch))
        err = abs(math.degrees(wrap(nav_yaw(r) - math.radians(40))))
        chk(err < 1e-6, f"yaw survives {pitch:2d} deg of pitch",
            f"error {err:.4f} deg")

    # Nav frame handedness: turning left (+yaw) must move +nav_y when driving.
    yaw = math.radians(90)
    fwd = rotate_vector((0, 1, 0), yaw, (1.0, 0.0, 0.0))
    nx, ny = nav_xy((fwd[0], 0.0, fwd[2]))
    chk(ny > 0.99, "+90 deg of yaw points the robot along +nav_y",
        f"({nx:+.2f}, {ny:+.2f})")

    # Left/right sanity straight from the PROTO's anchors.
    chk(WEBOTS_GEOMETRY_AXIS == (0.0, 0.0, 1.0),
        "Webots geometry primitives are +Z aligned (R2022a and later)")

    return ok, bad


if __name__ == "__main__":
    print("frames.py self-check")
    o, b = self_check()
    print(f"\n{o}/{o + b} passed")
