"""
gears.py -- involute spur gear outlines for printing.
=====================================================

Returns closed 2D point lists (mm) centred on the origin, tooth 0 on +X.
Backlash is taken off each tooth's thickness at the pitch circle, which is
what makes a printed pair turn freely without slop you can feel.
"""

import math


def involute_outline(module, teeth, pressure_deg=20.0, backlash=0.15,
                     flank_pts=8, arc_pts=4):
    m, n = float(module), int(teeth)
    alpha = math.radians(pressure_deg)
    rp = m * n / 2.0
    rb = rp * math.cos(alpha)
    ra = rp + m
    rf = rp - 1.25 * m

    def inv(a):
        return math.tan(a) - a

    # half the tooth's angular thickness at the pitch circle
    psi_p = (math.pi * m / 2.0 - backlash) / (2.0 * rp)

    def half_angle(r):
        """Half the tooth's angular thickness at radius r (r >= rb)."""
        ar = math.acos(min(1.0, rb / r))
        return psi_p + inv(alpha) - inv(ar)

    r_start = max(rb, rf)
    radii = [r_start + (ra - r_start) * i / flank_pts for i in range(flank_pts + 1)]
    flank = [(r, half_angle(r)) for r in radii]          # +side, root -> tip

    pitch = 2.0 * math.pi / n
    pts = []
    for k in range(n):
        c = k * pitch
        # right flank (negative side), from root to tip
        if rf < rb:
            pts.append(_p(rf, c - flank[0][1]))
        for r, h in flank:
            pts.append(_p(r, c - h))
        # tip land
        h_tip = flank[-1][1]
        for i in range(1, arc_pts):
            a = c - h_tip + 2 * h_tip * i / arc_pts
            pts.append(_p(ra, a))
        # left flank, tip -> root
        for r, h in reversed(flank):
            pts.append(_p(r, c + h))
        if rf < rb:
            pts.append(_p(rf, c + flank[0][1]))
        # root land to the next tooth
        a0 = c + flank[0][1]
        a1 = c + pitch - flank[0][1]
        for i in range(1, arc_pts):
            pts.append(_p(rf, a0 + (a1 - a0) * i / arc_pts))
    return pts, dict(rp=rp, rb=rb, ra=ra, rf=rf)


def _p(r, a):
    return (r * math.cos(a), r * math.sin(a))
