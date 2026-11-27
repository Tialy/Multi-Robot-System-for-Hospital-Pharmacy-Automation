"""
carousel_geometry.py -- where things are, as pure functions.
=============================================================

No Webots import. Every position the controller writes into the scene comes
out of here, so test_carousel.py can check the numbers without a simulator.

Two frames only:
    station  R2's own frame (see carousel_config.py)
    world    Webots' frame

and one convention for angles on the rotor (right-handed about +Y, from +X).
"""

import math

import carousel_config as C

# ═══════════════════════════════════════════════════════════════════════
#  small linear algebra (3-vectors as tuples, 3x3 as row tuples)
# ═══════════════════════════════════════════════════════════════════════


def v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def v_norm(a):
    return math.sqrt(v_dot(a, a))


def v_unit(a):
    n = v_norm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def v_lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t)


def m_from_columns(cx, cy, cz):
    return ((cx[0], cy[0], cz[0]),
            (cx[1], cy[1], cz[1]),
            (cx[2], cy[2], cz[2]))


def m_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def m_vec(m, v):
    return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])


def m_transpose(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def rot_y(angle):
    """Right-handed rotation about +Y."""
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


# ── quaternions (w, x, y, z) ──────────────────────────────────────────

def q_from_m(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
             (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s,
             (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s,
             (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s,
             (m[1][2] + m[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def q_to_m(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def q_slerp(a, b, t):
    d = sum(a[i] * b[i] for i in range(4))
    if d < 0.0:
        b, d = tuple(-c for c in b), -d
    if d > 0.9995:
        q = tuple(a[i] + (b[i] - a[i]) * t for i in range(4))
    else:
        th = math.acos(max(-1.0, min(1.0, d)))
        s = math.sin(th)
        wa, wb = math.sin((1 - t) * th) / s, math.sin(t * th) / s
        q = tuple(wa * a[i] + wb * b[i] for i in range(4))
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def q_to_axis_angle(q):
    w, x, y, z = q
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    s = math.sqrt(max(0.0, 1.0 - w * w))
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    if s < 1e-9:
        return (0.0, 1.0, 0.0, 0.0)
    return (x / s, y / s, z / s, angle)


def axis_angle_to_m(aa):
    x, y, z, a = aa
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s, t = math.cos(a), math.sin(a), 1.0 - math.cos(a)
    return ((t * x * x + c, t * x * y - s * z, t * x * z + s * y),
            (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
            (t * x * z - s * y, t * y * z + s * x, t * z * z + c))


def m_to_axis_angle(m):
    return q_to_axis_angle(q_from_m(m))


# ═══════════════════════════════════════════════════════════════════════
#  station <-> world
# ═══════════════════════════════════════════════════════════════════════

# The station pose. Defaults to the config; the controller replaces it with
# R2's ACTUAL pose read from the scene at boot, so moving R2 in the world
# cannot leave the strip paths behind.
_POSE = {"origin": tuple(C.STATION_TRANSLATION), "yaw": C.STATION_YAW}
_R_STATION = rot_y(C.STATION_YAW)
_R_STATION_T = m_transpose(_R_STATION)


def set_station_pose(origin, yaw):
    global _R_STATION, _R_STATION_T
    _POSE["origin"] = tuple(origin)
    _POSE["yaw"] = yaw
    _R_STATION = rot_y(yaw)
    _R_STATION_T = m_transpose(_R_STATION)


def station_pose():
    return _POSE["origin"], _POSE["yaw"]


def station_to_world(p):
    return v_add(_POSE["origin"], m_vec(_R_STATION, p))


def world_to_station(p):
    return m_vec(_R_STATION_T, v_sub(p, _POSE["origin"]))


def station_dir_to_world(d):
    return m_vec(_R_STATION, d)


def station_m_to_world(m):
    return m_mul(_R_STATION, m)


def world_m_to_station(m):
    return m_mul(_R_STATION_T, m)


# ═══════════════════════════════════════════════════════════════════════
#  the rotor
# ═══════════════════════════════════════════════════════════════════════

def polar(r, angle, y):
    """Station-local point at radius r, rotor angle `angle`, height y."""
    return (C.AXIS_X + r * math.cos(angle), y, C.AXIS_Z - r * math.sin(angle))


def radius_angle(p):
    """Inverse of polar(): (r, angle) of a station-local point."""
    dx, dz = p[0] - C.AXIS_X, p[2] - C.AXIS_Z
    return math.hypot(dx, dz), math.atan2(-dz, dx)


def wrap(a):
    """Angle into (-pi, pi]."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def compartment_angle(k, rotor):
    """Angle of compartment k's centre line for a rotor reading."""
    return C.FILL_ANGLE + k * C.PITCH_ANGLE + rotor


def compartment_at(station_angle, rotor):
    """Which compartment's centre line is nearest `station_angle`."""
    rel = wrap(station_angle - C.FILL_ANGLE - rotor)
    return int(round(rel / C.PITCH_ANGLE)) % C.N_COMPARTMENTS


def rotor_target(k, station_angle, current):
    """Rotor reading that puts compartment k's centre at `station_angle`,
    taking the SHORTER way round from `current`. A stepper can turn either
    way and the rotor has no cable to wind up, so there is no reason to go
    the long way."""
    want = station_angle - C.FILL_ANGLE - k * C.PITCH_ANGLE
    return current + wrap(want - current)


def rotor_for_fill(k, current):
    return rotor_target(k, C.FILL_ANGLE, current)


def rotor_for_discharge(k, current):
    return rotor_target(k, C.DISCHARGE_ANGLE, current)


# ═══════════════════════════════════════════════════════════════════════
#  strips: how they lie, and where
# ═══════════════════════════════════════════════════════════════════════
#
# A strip node is a Box whose local axes are (length, width, thickness).
# "Flat" means thickness vertical. `heading` is the station-frame direction
# its LENGTH points along.

def strip_flat_m_station(heading):
    u = (math.cos(heading), 0.0, -math.sin(heading))     # length
    z = (0.0, 1.0, 0.0)                                  # thickness -> up
    y = v_cross(z, u)                                    # width
    return m_from_columns(u, y, z)


def strip_on_slope_m_station(slope_rad):
    """Lying on the discharge chute: length down the slope toward +X."""
    c, s = math.cos(slope_rad), math.sin(slope_rad)
    u = (c, -s, 0.0)
    z = (s, c, 0.0)                                      # floor normal
    y = v_cross(z, u)
    return m_from_columns(u, y, z)


def stack_heights(thicknesses, gap=C.STACK_GAP):
    """Centre heights above a floor for strips stacked in this order."""
    out, top = [], 0.0
    for t in thicknesses:
        out.append(top + t / 2.0)
        top += t + gap
    return out, top


def compartment_slot(k, rotor, y_centre):
    """Station-local centre of a strip in compartment k at height y."""
    return polar(C.PITCH_R, compartment_angle(k, rotor), y_centre)


def neck_hold():
    return (C.FUNNEL_X, C.NECK_HOLD_Y, C.FUNNEL_Z)


def in_capture(p_station):
    """Is a (station-local) point inside the funnel's capture column?"""
    if not (C.CAPTURE_Y_LO <= p_station[1] <= C.CAPTURE_Y_HI):
        return False
    return math.hypot(p_station[0] - C.FUNNEL_X,
                      p_station[2] - C.FUNNEL_Z) <= C.CAPTURE_R


# ═══════════════════════════════════════════════════════════════════════
#  the discharge chute
# ═══════════════════════════════════════════════════════════════════════

SLOPE = math.radians(C.CHUTE_SLOPE_DEG)


def chute_floor_y(x):
    """Top of the chute floor at station x."""
    return C.CHUTE_START_Y - (x - C.CHUTE_START_X) * math.tan(SLOPE)


def chute_rest(x, thickness):
    """Centre of a strip lying on the chute floor, centre at station x."""
    nrm = (math.sin(SLOPE), math.cos(SLOPE), 0.0)
    base = (x, chute_floor_y(x), 0.0)
    return v_add(base, v_scale(nrm, thickness / 2.0 + 0.001))


def dock_container_station():
    """Nominal centre of R3's container floor (inner top), station-local."""
    return (C.DOCK_CONT_X, C.R3_CONT_FLOOR_Y, C.DOCK_CONT_Z)


# ═══════════════════════════════════════════════════════════════════════
#  R3's pose, in the station frame
# ═══════════════════════════════════════════════════════════════════════

def yaw_of_world_m(m):
    """Heading of a robot's +X axis about world +Y, from its rotation matrix."""
    fx, fz = m[0][0], m[2][0]
    return math.atan2(-fz, fx)


def dock_error(r3_pos_world, r3_m_world):
    """(dx, dz, dyaw) of R3 against the dock pose, in the station frame."""
    p = world_to_station(r3_pos_world)
    yaw_w = yaw_of_world_m(r3_m_world)
    yaw_s = yaw_w - _POSE["yaw"]
    return (p[0] - C.DOCK_R3_X, p[2] - C.DOCK_R3_Z,
            wrap(yaw_s - C.DOCK_R3_YAW))


def dock_pose_world():
    """(x, z, yaw) in the world where R3's centre should stop."""
    p = station_to_world((C.DOCK_R3_X, 0.0, C.DOCK_R3_Z))
    return p[0], p[2], wrap(C.DOCK_R3_YAW + _POSE["yaw"])


def r3_container_world(r3_pos_world, r3_m_world):
    """Where R3's container floor centre actually is, from R3's real pose."""
    local = (C.R3_CONT_AHEAD, C.R3_CONT_FLOOR_Y - R3_ORIGIN_Y, 0.0)
    return v_add(r3_pos_world, m_vec(r3_m_world, local))


# R3's origin (its Robot translation) sits this high above the floor: the
# middle of its tracks. The PROTO is built around it.
R3_ORIGIN_Y = C.R3_WHEEL_R
