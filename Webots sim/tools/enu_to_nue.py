#!/usr/bin/env python3
"""
enu_to_nue.py — lift R1's ENU (Z-up) world into a NUE (Y-up) world.
====================================================================

WHY THIS IS A SEPARATE SCRIPT

R1's world is emitted by its own `tools/generate_world.py`, which writes
`coordinateSystem "ENU"`. The hospital world, R2 and R3 are all NUE. Webots has
exactly ONE coordinateSystem per world, so the two cannot simply be concatenated.

Rather than editing R1's generator (team8 owns it, and they will regenerate),
this post-processes its output. Regenerate R1 whenever you like; re-run this
afterwards.

THE KEY INSIGHT — why this is ~200 lines and not a rewrite

Every joint axis, camera mount, bin position and link length inside an R1 node is
expressed in that node's OWN local frame. Rotating the node rotates all of it,
consistently, for free. So only the TOP-LEVEL nodes' `translation` and `rotation`
need touching; the entire internal hierarchy — 4 arms, 24 bins, 16 motors, 28
sensors — is untouched and cannot drift.

Gravity is global and points along -Y in NUE. After the rotation each rack's
local "down" (-Z in its authoring frame) maps to world -Y, so the physics is
correct without changing a single mass or inertia.

THE TRANSFORM

  R = rotation of -90 deg about X.      point (x, y, z)_ENU  ->  (x, z, -y)_NUE

  local +Z (ENU "up")    -> world +Y (NUE "up")     ✓
  local +Y               -> world -Z
  local +X               -> world +X                 (rack length unchanged)

A node's new orientation is R composed with its old one, not R applied to its
axis — composing rotations is not the same as rotating an axis vector, and
getting that wrong tilts every arm by 90 degrees in a way that looks like a
kinematics bug.
"""

import math
import re
import sys

import numpy as np

# -90 deg about X: the ENU -> NUE lift.
_C, _S = math.cos(-math.pi / 2), math.sin(-math.pi / 2)
R_ENU2NUE = np.array([[1.0, 0.0, 0.0],
                      [0.0, _C, -_S],
                      [0.0, _S,  _C]])


def R_yaw(theta):
    """Rotation about world +Y (the NUE up axis) — used to aim the rack."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])


def axis_angle_to_matrix(ax, ay, az, th):
    v = np.array([ax, ay, az], dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12 or abs(th) < 1e-12:
        return np.eye(3)
    x, y, z = v / n
    c, s, t = math.cos(th), math.sin(th), 1.0 - math.cos(th)
    return np.array([
        [t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
        [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
        [t*x*z - s*y, t*y*z + s*x, t*z*z + c],
    ])


def matrix_to_axis_angle(m):
    """Webots wants a unit axis and an angle. Handle the 180-degree case."""
    cos_th = (np.trace(m) - 1.0) / 2.0
    cos_th = max(-1.0, min(1.0, cos_th))
    th = math.acos(cos_th)
    if th < 1e-9:
        return (0.0, 1.0, 0.0, 0.0)                 # Webots' identity default
    if abs(math.pi - th) < 1e-6:
        # Near 180 deg: sin(th) ~ 0, the usual formula loses all precision.
        # Take the axis from the largest diagonal of (m + I)/2.
        d = (m + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(d)))
        ax = np.zeros(3)
        ax[k] = math.sqrt(max(0.0, d[k, k]))
        for i in range(3):
            if i != k:
                ax[i] = d[k, i] / ax[k] if ax[k] > 1e-12 else 0.0
        ax /= np.linalg.norm(ax)
        return (ax[0], ax[1], ax[2], math.pi)
    s = 2.0 * math.sin(th)
    ax = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]]) / s
    ax /= np.linalg.norm(ax)
    return (ax[0], ax[1], ax[2], th)


def split_top_level(src):
    """Return [(head_line_index, end_line_index, lines)] for each top-level node."""
    lines = src.split("\n")
    out, depth, start = [], 0, None
    for i, ln in enumerate(lines):
        if depth == 0 and re.match(r'^(DEF \S+ )?[A-Z][A-Za-z0-9]*\s*\{', ln):
            start = i
        depth += ln.count("{") - ln.count("}")
        if depth == 0 and start is not None:
            out.append((start, i, lines[start:i + 1]))
            start = None
    return out


_NUM = r'[-+0-9.eE]+'


def _find_field(block, name):
    """Index of the node's OWN `name` field (depth 1), or None."""
    depth = 0
    for i, ln in enumerate(block):
        if i > 0 and depth == 1 and re.match(r'\s*%s\s+%s' % (name, _NUM), ln):
            return i
        depth += ln.count("{") - ln.count("}")
    return None


def convert_node(block, offset, R):
    """Rotate one top-level node by `R` and shift it by `offset` (NUE metres)."""
    block = list(block)

    ti = _find_field(block, "translation")
    if ti is not None:
        x, y, z = [float(v) for v in re.findall(_NUM, block[ti])[:3]]
    else:
        x = y = z = 0.0

    ri = _find_field(block, "rotation")
    if ri is not None:
        ax, ay, az, th = [float(v) for v in re.findall(_NUM, block[ri])[:4]]
    else:
        ax, ay, az, th = 0.0, 0.0, 1.0, 0.0

    p = R @ np.array([x, y, z]) + np.array(offset)
    m = R @ axis_angle_to_matrix(ax, ay, az, th)
    nax, nay, naz, nth = matrix_to_axis_angle(m)

    t_line = "  translation %.6g %.6g %.6g" % (p[0], p[1], p[2])
    r_line = "  rotation %.9g %.9g %.9g %.9g" % (nax, nay, naz, nth)

    if ti is not None:
        block[ti] = t_line
    if ri is not None:
        block[ri] = r_line

    # A node with neither field defaults to the origin; it still has to move.
    if ti is None or ri is None:
        insert_at = 1
        add = []
        if ti is None:
            add.append(t_line)
        if ri is None:
            add.append(r_line)
        block[insert_at:insert_at] = add
    return block


SKIP_HEADS = ("WorldInfo", "Viewpoint", "Background", "DirectionalLight",
              "PointLight", "SpotLight", "Fog", "TexturedBackground")


def convert(src, offset=(0.0, 0.0, 0.0), yaw=0.0):
    """yaw: extra rotation about world +Y applied AFTER the ENU->NUE lift."""
    R = R_yaw(yaw) @ R_ENU2NUE
    kept, skipped = [], []
    for _, _, block in split_top_level(src):
        head = block[0].strip()
        kind = head.split()[-2] if head.startswith("DEF") else head.split()[0]
        if kind in SKIP_HEADS:
            skipped.append(kind)
            continue
        kept.append("\n".join(convert_node(block, offset, R)))
    return kept, skipped


if __name__ == "__main__":
    src_path, out_path = sys.argv[1], sys.argv[2]
    off = tuple(float(v) for v in sys.argv[3:6]) if len(sys.argv) > 5 else (0, 0, 0)
    yaw = math.radians(float(sys.argv[6])) if len(sys.argv) > 6 else 0.0
    nodes, skipped = convert(open(src_path).read(), off, yaw)
    with open(out_path, "w") as fh:
        fh.write("\n".join(nodes) + "\n")
    print("converted %d nodes, skipped %d world-level nodes (%s)"
          % (len(nodes), len(skipped), ", ".join(sorted(set(skipped)))))
    print("offset applied: %s   yaw: %.1f deg" % (off, math.degrees(yaw)))
