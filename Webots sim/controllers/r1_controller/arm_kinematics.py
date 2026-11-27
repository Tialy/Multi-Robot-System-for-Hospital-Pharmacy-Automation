"""
Kinematics for the R1 articulated picking arm.

Mechanism
    A linear rail carries a shoulder; below it hang an upper arm, a forearm, a
    pitching wrist and a rolling tool.  Five actuated axes:

        rail   linear, along +X (the rack axis)
        q1     shoulder pitch, about +X
        q2     elbow pitch,    about +X
        q3     wrist pitch,    about +X
        q4     tool roll,      about the tool axis

    The three pitch joints all turn about the same axis, so the arm works
    entirely within one vertical Y-Z plane and the rail slides that plane along
    the rack.  That is deliberate: the picking task needs exactly four degrees
    of freedom - a position (x, y, z) and a yaw for the jaws - and this gives
    exactly four.  No redundancy means one closed-form solution branch rather
    than a numerical solver that can wander into a singularity mid-pick.

Frames
    All coordinates are ARM-LOCAL: the origin sits on this arm's own shelf
    board, so every arm on the rack shares one set of numbers.

    Within the wrist body, +Y is the tool direction.  When the accumulated
    pitch q1+q2+q3 equals -pi/2 the tool points straight down, which is the
    orientation used for both scanning and picking.

Solution
    Position the rail at the target's X, then solve the remaining Y-Z problem
    as a planar two-link chain:

        r        = |target - shoulder|
        cos(q2)  = (r^2 - L1^2 - L2^2) / (2 L1 L2)
        q1       = atan2(dz, dy) - atan2(L2 sin q2, L1 + L2 cos q2)
        q3       = -pi/2 - q1 - q2          (keeps the tool vertical)

    The elbow can bend either way for the same fingertip position.  Both
    branches are evaluated and the one that keeps every joint inside its limits
    and every link inside the tier's headroom wins - on a shelf with 420 mm
    between boards, an elbow that swings the wrong way hits the shelf above.

Nothing here is trusted on inspection: tests/run_tests.py drives random targets
through inverse() and back through forward() and asserts they agree to a
micrometre, which is what catches a sign error.
"""

import math

import r1_config as cfg


def forward(rail, q1, q2, q3, q4=0.0):
    """Joint values -> (fingertip x, y, z, jaw yaw) in the arm-local frame.

    Also returns the elbow and wrist points, which the branch chooser needs in
    order to check the links against the shelf above.
    """
    sy, sz = cfg.SHOULDER_Y, cfg.SHOULDER_Z

    a1 = q1
    a2 = q1 + q2
    a3 = q1 + q2 + q3

    ey = sy + cfg.LINK1 * math.cos(a1)
    ez = sz + cfg.LINK1 * math.sin(a1)
    wy = ey + cfg.LINK2 * math.cos(a2)
    wz = ez + cfg.LINK2 * math.sin(a2)
    ty = wy + cfg.TOOL_LEN * math.cos(a3)
    tz = wz + cfg.TOOL_LEN * math.sin(a3)

    return dict(x=rail, y=ty, z=tz, yaw=tool_yaw(q4),
                elbow=(rail, ey, ez), wrist=(rail, wy, wz), pitch=a3)


def tool_yaw(q4):
    """Roll angle -> world yaw of the jaw axis.

    With the tool pointing down, the wrist body's +Y is world -Z, so rolling by
    q4 about it turns the jaws by -q4 about world +Z.
    """
    return wrap_half(-q4)


def roll_for_yaw(yaw):
    """Inverse of tool_yaw."""
    return wrap_half(-yaw)


def wrap_half(a):
    return (a + math.pi / 2.0) % math.pi - math.pi / 2.0


def _planar(dy, dz, elbow_sign):
    """Two-link planar IK.  Returns (q1, q2) or None if out of reach."""
    l1, l2 = cfg.LINK1, cfg.LINK2
    r2 = dy * dy + dz * dz
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c2 < -1.0 or c2 > 1.0:
        return None                      # target is outside the annulus
    q2 = elbow_sign * math.acos(max(-1.0, min(1.0, c2)))
    q1 = math.atan2(dz, dy) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return q1, q2


def _within(v, lo_hi, slack=1e-9):
    return lo_hi[0] - slack <= v <= lo_hi[1] + slack


def inverse(x, y, z, yaw=0.0, tool_pitch=None):
    """Fingertip pose -> joint values, or None if the pose is not reachable.

    `z` is the fingertip height in the arm-local frame; `yaw` is the world yaw
    the jaws should close across.
    """
    if tool_pitch is None:
        tool_pitch = -math.pi / 2.0       # tool pointing straight down

    if not _within(x, cfg.RAIL_RANGE):
        return None

    # Back the tool length off along the tool direction to get the wrist point.
    wy = y - cfg.TOOL_LEN * math.cos(tool_pitch)
    wz = z - cfg.TOOL_LEN * math.sin(tool_pitch)
    dy = wy - cfg.SHOULDER_Y
    dz = wz - cfg.SHOULDER_Z

    best = None
    for sign in (+1, -1):
        sol = _planar(dy, dz, sign)
        if sol is None:
            continue
        q1, q2 = sol
        q3 = tool_pitch - q1 - q2
        q4 = roll_for_yaw(yaw)
        if not (_within(q1, cfg.Q1_RANGE) and _within(q2, cfg.Q2_RANGE)
                and _within(q3, cfg.Q3_RANGE) and _within(q4, cfg.Q4_RANGE)):
            continue

        fk = forward(x, q1, q2, q3, q4)
        # Every link must stay under the shelf above and clear of the bins.
        ceiling = cfg.TIER_PITCH - cfg.SHELF_T - 0.010
        if fk["elbow"][2] > ceiling or fk["wrist"][2] > ceiling:
            continue
        # Prefer the branch that keeps the elbow highest, so the forearm comes
        # down into the bin steeply instead of sweeping across its neighbours.
        score = fk["elbow"][2]
        if best is None or score > best[0]:
            best = (score, (x, q1, q2, q3, q4))

    return best[1] if best else None


def reachable(x, y, z, yaw=0.0):
    return inverse(x, y, z, yaw) is not None


def workspace_report(samples=25):
    """Coarse reachability map over the bins, used by the tests and handy when
    retuning link lengths."""
    ok = bad = 0
    misses = []
    ys = [cfg.BIN_Y - cfg.BIN_INNER[1] / 2, cfg.BIN_Y, cfg.BIN_Y + cfg.BIN_INNER[1] / 2]
    zs = [cfg.fingertip_z(cfg.Z_GRASP), cfg.fingertip_z(cfg.Z_SCAN),
          cfg.fingertip_z(cfg.Z_TRAVEL)]
    for bx in cfg.BIN_COLS_X + [cfg.CHUTE_X]:
        for y in ys:
            for z in zs:
                for yaw in (-1.4, 0.0, 1.4):
                    if reachable(bx, y, z, yaw):
                        ok += 1
                    else:
                        bad += 1
                        misses.append((round(bx, 3), round(y, 3), round(z, 3)))
    return ok, bad, misses[:6]
