#!/usr/bin/env python3
"""
handover.py — the R1 -> R2 transfer chute, as one set of numbers.
=============================================================================

R1's rail stops at local x = 0.620. With R2 hand-placed at z = 10.70 its funnel
sits at world z = 10.355, and R1's release point is at world z = 10.125. Even
driven to the hard stop the arm is **155 mm short** of a 110 mm mouth, so no
amount of re-aiming makes the strip land in the funnel. Something has to span
the gap.

That something is a chute, which is what R1's own design already assumed: its
config has CHUTE_X / CHUTE_INNER / CHUTE_WALL and a guided descent at
CHUTE_SPEED, because a free-falling 20 g strip covers 40 mm per timestep and
tunnels through walls. The chute node was deleted from the merged world only
because at R2's old position it occupied the same space as the station. Moving
R2 away opened exactly the gap the chute belongs in.

WHY ONE MODULE

The chute is drawn in the world and R1 walks a strip down it. Those are two
files, and if they disagree by 20 mm the strip slides through a wall. So both
come from here: `solid()` returns the Webots node, `entry()` and `tail()`
return the waypoints, and both are derived from the same measured endpoints.
build_merged.py emits both in one pass.

GEOMETRY

    head   at R1's release point, high enough that the slope is real
     \\
      \\   floor, SLOPE_DEG down, side walls converging inward
       \\
        lip  over the funnel mouth, discharging just inside the rim

The strip is walked along a path held FLOOR_GAP above the floor, so a chute
with a collision shell and a supervisor-driven strip never interpenetrate --
the mistake that had the belt flinging containers across the deck.
"""

import math

SLOPE_DEG = 25.0        # a chute shallower than ~20 deg does not feed
LIP_ABOVE_RIM = 0.021   # m the discharge lip clears the funnel rim by
LIP_INSIDE_R = 0.050    # m short of the funnel axis the lip stops, so it
                        # discharges over the mouth without capping the throat
HALF_W_HEAD = 0.130     # m — takes the +-70 mm arm fan plus a 90 mm strip
HALF_W_LIP = 0.075      # m — still wider than the strip, inside the mouth
WALL_H = 0.045
FLOOR_T = 0.008

# Half the carried strip's VERTICAL extent, measured from the world file.
#
# The strip node is Box { size 0.080 0.026 0.008 }, and while it is carried
# arm.py sets its rotation to yaw_to_world_rotation(yaw), which in the merged
# world is [0, 1, 0, yaw] -- a pure yaw about world +Y. A rotation about Y
# leaves the strip's LOCAL Y pointing up, so the 26 mm dimension is the
# vertical one and the strip stands on edge. Half of that is 13 mm.
#
# The first version of this file used 1 mm here, taken from R2's STRIP_SIZE
# (0.090, 0.002, 0.032), which describes the strips R2 spawns and not the
# nodes R1 actually carries. The clearance came out 8 mm under a 13 mm strip,
# so every delivery dragged a 20 g dynamic body 5 mm through a static
# collision box, teleported and physics-reset once per tick. Webots crashed
# the instant a strip touched the chute.
STRIP_HALF_H = 0.013
CLEARANCE = 0.006       # m of daylight under the strip

# How far the guided path rides above the floor's CENTRELINE.
FLOOR_GAP = FLOOR_T / 2.0 + STRIP_HALF_H + CLEARANCE


class Chute:
    """
    All coordinates WORLD (NUE, Y up).

        release_xz  (x, z) of R1's release centre
        fan_x       the four per-arm offsets in world X, as R1 actually fans
        funnel      (x, y, z) of the funnel axis at the rim
    """

    def __init__(self, release_xz, fan_x, funnel,
                 capture_r=0.110, capture_y=(0.405, 0.650)):
        self.rx, self.rz = release_xz
        self.fan_x = list(fan_x)
        self.fx, self.fy, self.fz = funnel
        self.capture_r = capture_r
        self.capture_y = capture_y

        # The run is fixed by where the two machines are; the rise follows
        # from the slope we insist on.
        self.z_head = self.rz
        self.z_lip = self.fz - LIP_INSIDE_R
        self.run = self.z_lip - self.z_head
        self.y_lip = self.fy + LIP_ABOVE_RIM
        self.y_head = self.y_lip + abs(self.run) * math.tan(
            math.radians(SLOPE_DEG))

    # ── the path R1 walks ─────────────────────────────────────────────
    def entry(self):
        """One entry point per arm — where each fan offset meets the chute."""
        return [[self.rx + dx, self.y_head + FLOOR_GAP, self.z_head]
                for dx in self.fan_x]

    def tail(self):
        """Shared: down the chute, over the lip, into the capture volume."""
        mid = 0.5
        return [
            # half way down, the converging walls have pulled the strip in
            [self.fx, self.y_head + (self.y_lip - self.y_head) * mid
             + FLOOR_GAP, self.z_head + self.run * mid],
            # at the lip
            [self.fx, self.y_lip + FLOOR_GAP, self.z_lip],
            # released INSIDE R2's funnel capture volume, so the station takes
            # ownership on entry and physics never gets a chance to eject it
            [self.fx, self.release_y(), self.z_lip + LIP_INSIDE_R * 0.5],
        ]

    def release_y(self):
        """Comfortably inside the capture band, below the lip."""
        lo, hi = self.capture_y
        return min(hi - 0.020, max(lo + 0.020, self.y_lip - 0.008))

    def path(self, slot_index):
        return [self.entry()[slot_index % len(self.fan_x)]] + self.tail()

    # ── checks ────────────────────────────────────────────────────────
    def release_miss(self):
        """How far the release point is from the funnel axis, metres."""
        p = self.tail()[-1]
        return math.hypot(p[0] - self.fx, p[2] - self.fz)

    def problems(self):
        """Everything that would make this chute not work. Empty is good."""
        bad = []
        if self.run <= 0.050:
            bad.append("the run is only %.0f mm — there is no gap to bridge, "
                       "move R2 or drop the chute" % (self.run * 1000))
        if self.y_head <= self.y_lip:
            bad.append("the head is not above the lip")
        d = self.release_miss()
        if d > self.capture_r:
            bad.append("release lands %.0f mm off the funnel axis, outside "
                       "the %.0f mm capture radius" % (d * 1000,
                                                       self.capture_r * 1000))
        ry = self.release_y()
        if not (self.capture_y[0] <= ry <= self.capture_y[1]):
            bad.append("release height %.3f is outside the capture band "
                       "%.3f..%.3f" % ((ry,) + tuple(self.capture_y)))
        for i, p in enumerate(self.entry()):
            if abs(p[0] - self.rx) > HALF_W_HEAD - 0.010:
                bad.append("arm %d's fan offset %+.0f mm reaches the chute "
                           "wall" % (i, (p[0] - self.rx) * 1000))
        return bad

    def report(self):
        lines = ["     chute  head (%.3f %.3f) -> lip (%.3f %.3f), "
                 "run %.0f mm, slope %.0f deg"
                 % (self.z_head, self.y_head, self.z_lip, self.y_lip,
                    self.run * 1000, SLOPE_DEG),
                 "     width  %.0f mm at the head converging to %.0f mm"
                 % (HALF_W_HEAD * 2000, HALF_W_LIP * 2000),
                 "     drops the strip %.0f mm from the funnel axis at "
                 "y %.3f (capture r %.0f mm, band %.3f..%.3f)"
                 % (self.release_miss() * 1000, self.release_y(),
                    self.capture_r * 1000, *self.capture_y)]
        for b in self.problems():
            lines.append("     !! " + b)
        return "\n".join(lines)

    # ── the Webots node ───────────────────────────────────────────────
    def solid(self, defname="R1_R2_CHUTE"):
        pitch = math.atan2(self.y_head - self.y_lip, abs(self.run))
        length = math.hypot(self.run, self.y_head - self.y_lip)
        cz = (self.z_head + self.z_lip) / 2.0
        cy = (self.y_head + self.y_lip) / 2.0

        # The floor runs along +Z and tilts about X. A box's local +Z is its
        # third size component, so pitch about X lifts the -Z end.
        yaw_in = math.atan2(HALF_W_HEAD - HALF_W_LIP, abs(self.run))

        def wall(sign):
            wx = self.rx + sign * (HALF_W_HEAD + HALF_W_LIP) / 2.0
            return """      Pose {
        translation %.4f %.4f %.4f
        rotation %s
        children [
          Shape {
            appearance USE CHUTE_APP
            geometry Box { size 0.006 %.3f %.4f }
          }
        ]
      }""" % (wx, cy + WALL_H / 2.0, cz,
                    _yaw_then_pitch(-sign * yaw_in, pitch),
                    WALL_H, length)

        return """DEF %s Solid {
  # GENERATED by tools/handover.py via build_merged.py -- do not hand-edit.
  #
  # R1 cannot reach R2's funnel: its rail stops %.0f mm short of a %.0f mm
  # mouth. This chute spans the gap. R1 walks each strip down it under
  # supervisor control (a free strip tunnels at this timestep) and lets go
  # inside the funnel's capture volume, where R2 takes ownership.
  name "r1_r2_transfer_chute"
  translation 0 0 0
  children [
    # The appearance is DEF'd on the floor's own Shape. It used to sit in
    # `children` on its own, which Webots rejects ("Cannot insert
    # PBRAppearance node in 'children' field") -- and every USE below then
    # fell back to a default grey. Found by running the world headless.
    Pose {
      translation %.4f %.4f %.4f
      rotation 1 0 0 %.5f
      children [
        Shape {
          appearance DEF CHUTE_APP PBRAppearance {
            baseColor 0.62 0.64 0.68
            roughness 0.35
            metalness 0.85
          }
          geometry Box { size %.3f %.4f %.4f }
        }
      ]
    }
%s
%s
  ]
  # NO boundingObject, NO physics -- deliberately, and at the cost of a crash
  # to learn it twice.
  #
  # The strip's whole journey down this chute is written by the supervisor:
  # arm.py sets its translation every tick and calls resetPhysics(). The chute
  # never has to hold anything up, so a collision shell buys nothing -- and
  # what it costs is a dynamic body being teleported into a static box once
  # per tick, which is the same mistake that had R2's belt flinging containers
  # across the deck, except this one took Webots down with it.
  #
  # The guided path still rides %.0f mm above the floor's top face, so it
  # LOOKS like a strip sliding down a chute. It just isn't being simulated
  # as one.
}""" % (defname,
        (self.fz - self.capture_r - self.rz) * 1000, self.capture_r * 2000,
        self.rx, cy, cz, pitch,
        (HALF_W_HEAD + HALF_W_LIP), FLOOR_T, length,
        wall(+1), wall(-1),
        (FLOOR_GAP - FLOOR_T / 2.0 - STRIP_HALF_H) * 1000)


def from_world(world_src, r2_config, r1_config):
    """
    Build the Chute the world implies, from the world itself.

    build_merged makes the chute from the placement it just computed. Anything
    downstream -- the tests, tools/regen_handover.py -- has to derive the same
    chute from the built world instead, or it is checking its own arithmetic
    rather than the file. One function, so those two never drift.
    """
    import re
    NUM = r'[-+0-9.eE]+'

    def block(head):
        i = world_src.index(head)
        depth, j = 0, i
        while True:
            if world_src[j] == "{":
                depth += 1
            elif world_src[j] == "}":
                depth -= 1
                if depth == 0:
                    return world_src[i:j + 1]
            j += 1

    drop = block("DEF R1_DROP_POINT ")
    dt = [float(v) for v in re.search(
        r'translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM), drop).groups()]
    r2 = block("R2SortingStation {")
    rt = [float(v) for v in re.search(
        r'translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM), r2).groups()]
    rr = [float(v) for v in re.search(
        r'rotation\s+(%s)\s+(%s)\s+(%s)\s+(%s)'
        % (NUM, NUM, NUM, NUM), r2).groups()]
    yaw = rr[3] if rr[1] > 0 else -rr[3]
    c, s = math.cos(yaw), math.sin(yaw)
    funnel = (rt[0] + r2_config.FUNNEL_X * c, r2_config.FUNNEL_Y,
              rt[2] - r2_config.FUNNEL_X * s)

    span = r1_config.CHUTE_INNER[1] - 0.07
    fan = [-span / 2.0 + i * (span / 3.0) for i in range(4)]
    return Chute(release_xz=(dt[0], dt[2]), fan_x=fan, funnel=funnel,
                 capture_r=r2_config.FUNNEL_CAPTURE_R,
                 capture_y=(r2_config.FUNNEL_CAPTURE_Y_LO,
                            r2_config.FUNNEL_CAPTURE_Y_HI))


def _yaw_then_pitch(yaw, pitch):
    """
    One axis-angle for 'yaw about Y, then pitch about X'.

    Composed as quaternions rather than by the textbook axis-angle formula,
    which produced a non-unit axis (|axis| = 0.973) the last time this came up
    in gen_r2_funnel.py and had to be replaced there for the same reason.
    """
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    # q = q_yaw(Y) * q_pitch(X)
    w = cy * cp
    x = cy * sp
    y = sy * cp
    z = -sy * sp
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    ang = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-9:
        return "1 0 0 0"
    ax, ay, az = x / s, y / s, z / s
    m = math.sqrt(ax * ax + ay * ay + az * az)
    assert abs(m - 1.0) < 1e-9, "axis is not unit: %.6f" % m
    return "%.6f %.6f %.6f %.5f" % (ax, ay, az, ang)
