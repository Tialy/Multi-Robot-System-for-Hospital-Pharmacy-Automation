"""
parts.py -- every 3D-printed part of the carousel R2, in CadQuery.
==================================================================

Each builder returns the part as a solid IN ITS ASSEMBLED POSITION, so the
assembly, the interference checks and the renders all use the very same
solids that get exported for printing. build.py lays each one flat on the
bed afterwards.

CAD FRAME (mm, Z up) vs the simulation's station frame (m, Y up):

    X_cad = 1000 * X_station        toward R3 ("front")
    Y_cad = -1000 * Z_station
    Z_cad = 1000 * Y_station        up; 0 = the floor R3 drives on

Rotor angles are then ordinary counter-clockwise angles in the XY plane,
the same numbers carousel_config uses.
"""

import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_carousel"))

import carousel_config as C          # noqa: E402
import print_config as P             # noqa: E402
from gears import involute_outline   # noqa: E402

MM = 1000.0
AX, AY = C.AXIS_X * MM, -C.AXIS_Z * MM          # rotor axis
FX, FY = C.FUNNEL_X * MM, -C.FUNNEL_Z * MM      # funnel axis

PLATE_TOP = C.PLATE_TOP_Y * MM                  # 455
PLATE_BOT = PLATE_TOP - C.PLATE_T * MM          # 449
ROTOR_Z0, ROTOR_Z1 = C.ROTOR_BOTTOM_Y * MM, C.ROTOR_TOP_Y * MM
HUB_R = C.HUB_R * MM
RIM_R, RIM_T = C.RIM_R * MM, C.RIM_T * MM
DIV_T = C.DIVIDER_T * MM
PITCH_DEG = 360.0 / C.N_COMPARTMENTS
FILL_DEG = math.degrees(C.FILL_ANGLE)
DIV_ANGLES = [FILL_DEG + PITCH_DEG / 2.0 + k * PITCH_DEG
              for k in range(C.N_COMPARTMENTS)]          # 210, 270, ... 150
COMP_ANGLES = [FILL_DEG + k * PITCH_DEG for k in range(C.N_COMPARTMENTS)]

SH_Z1 = C.SHUTTER_TOP_Y * MM                    # 448
SH_Z0 = SH_Z1 - C.SHUTTER_T * MM                # 444
RING_Z0, RING_Z1 = C.RING_BOTTOM_Y * MM, C.RING_TOP_Y * MM   # 437, 444
BOSS_R, BOSS_Z0 = C.BOSS_R * MM, C.BOSS_BOTTOM_Y * MM        # 26, 436
FLANGE_R, FLANGE_Z0 = C.FLANGE_R * MM, C.FLANGE_BOTTOM_Y * MM  # 35, 432
MOTOR_FACE = C.MOTOR_FACE_Y * MM                # 397
CAGE_TOP = FLANGE_Z0                            # 432
CAGE_PLATE_TOP = MOTOR_FACE + 5.0               # 402
CAGE_HALF = 23.0
CAGE_WALL_IN = 19.0

SERVO_DEG = math.degrees(C.SERVO_ANGLE)
SERVO_CD = C.SERVO_R * MM                       # 52.5 centre distance
MOD = C.GEAR_MODULE * MM


def polar(r, a_deg, cx=AX, cy=AY):
    a = math.radians(a_deg)
    return (cx + r * math.cos(a), cy + r * math.sin(a))


SERVO_AXIS = polar(SERVO_CD, SERVO_DEG)
LEG_CENTRES = {round(math.degrees(a)): polar(C.LEG_R * MM, math.degrees(a))
               for a in C.LEG_ANGLES}            # 45, -45, 135, -135

# ── chute frame ─────────────────────────────────────────────────────────
SLOPE = math.radians(C.CHUTE_SLOPE_DEG)
CH_O = (C.CHUTE_START_X * MM, 0.0, C.CHUTE_START_Y * MM)   # board top, start
CH_D = (math.cos(SLOPE), 0.0, -math.sin(SLOPE))            # down the chute
CH_N = (math.sin(SLOPE), 0.0, math.cos(SLOPE))             # board normal
CH_LEN = (C.CHUTE_EXIT_X - C.CHUTE_START_X) * MM / math.cos(SLOPE)  # 400
CH_HALF = C.CHUTE_HALF_W * MM                   # 84 inside
CH_WALL_H = C.CHUTE_WALL_H * MM                 # 35
RAIL_SEGMENTS = 3
CH_BACK = 4.0                                   # back wall thickness


def board_top_z(x):
    return CH_O[2] - (x - CH_O[0]) * math.tan(SLOPE)


# ═══════════════════════════════════════════════════════════════════════
#  small solid helpers
# ═══════════════════════════════════════════════════════════════════════

def cyl(r, z0, z1, x=0.0, y=0.0):
    return (cq.Workplane("XY").workplane(offset=z0).center(x, y)
            .circle(r).extrude(z1 - z0))


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def hexprism(af, z0, z1, x, y, rot=0.0):
    return (cq.Workplane("XY").workplane(offset=z0).center(x, y)
            .polygon(6, af / math.cos(math.radians(30))).extrude(z1 - z0)
            .rotate((x, y, 0), (x, y, 1), rot))


def rot_about_axis(wp, deg, cx=AX, cy=AY):
    return wp.rotate((cx, cy, 0), (cx, cy, 1), deg)


def radial_box(r0, r1, w0, w1, z0, z1, a_deg, cx=AX, cy=AY):
    """Box in a frame whose +X points radially out at angle a."""
    b = box(cx + r0, cx + r1, cy + w0, cy + w1, z0, z1)
    return rot_about_axis(b, a_deg, cx, cy)


def sector(r_in, r_out, a0, a1, z0, z1, cx=AX, cy=AY):
    """Annular sector between angles a0 < a1 (degrees)."""
    def pt(r, a):
        return (cx + r * math.cos(math.radians(a)),
                cy + r * math.sin(math.radians(a)))
    am = (a0 + a1) / 2.0
    wp = (cq.Workplane("XY").workplane(offset=z0)
          .moveTo(*pt(r_out, a0)).threePointArc(pt(r_out, am), pt(r_out, a1))
          .lineTo(*pt(r_in, a1)).threePointArc(pt(r_in, am), pt(r_in, a0))
          .close())
    return wp.extrude(z1 - z0)


def ring(r_in, r_out, z0, z1, x=AX, y=AY):
    return cyl(r_out, z0, z1, x, y).cut(cyl(r_in, z0 - 1, z1 + 1, x, y))


def vhole(d, z0, z1, x, y):
    return cyl(d / 2.0, z0, z1, x, y)


def csk_down(d, dk, z_top, depth, x, y):
    """Countersunk hole whose head sits flush at z_top, bolt going down."""
    h = (dk - d) / 2.0
    cone = cq.Solid.makeCone(d / 2.0, dk / 2.0, h, cq.Vector(x, y, z_top - h),
                             cq.Vector(0, 0, 1))
    top = cyl(dk / 2.0, z_top, z_top + 5, x, y)
    shank = cyl(d / 2.0, z_top - depth, z_top, x, y)
    return shank.union(cq.Workplane("XY").add(cone)).union(top)


def csk_up(d, dk, z_bot, depth, x, y):
    """Countersunk hole whose head sits flush at z_bot, screw going up."""
    h = (dk - d) / 2.0
    cone = cq.Solid.makeCone(dk / 2.0, d / 2.0, h, cq.Vector(x, y, z_bot),
                             cq.Vector(0, 0, 1))
    bot = cyl(dk / 2.0, z_bot - 5, z_bot, x, y)
    shank = cyl(d / 2.0, z_bot, z_bot + depth, x, y)
    return shank.union(cq.Workplane("XY").add(cone)).union(bot)


def hhole(d, p0, p1):
    """Hole of diameter d from point p0 to point p1 (any direction)."""
    v = cq.Vector(*p1) - cq.Vector(*p0)
    s = cq.Solid.makeCylinder(d / 2.0, v.Length, cq.Vector(*p0), v.normalized())
    return cq.Workplane("XY").add(s)


def lipped_socket(x, y, z0, z_top, lip=4.0):
    """The cut for a socket that a 25 mm batten pushes up into until its
    top edges seat on a 45-degree lip. Open above the lip, so the part
    prints socket-down with no bridge to sag (a flat roof is a 26 mm
    bridge)."""
    s2 = P.LEG_SOCKET / 2.0
    cut = box(x - s2, x + s2, y - s2, y + s2, z0, z_top)
    sk_bot = cq.Sketch().rect(2 * s2, 2 * s2)
    sk_top = cq.Sketch().rect(2 * (s2 - lip), 2 * (s2 - lip))
    cone = (cq.Workplane("XY").workplane(offset=z_top).center(x, y)
            .placeSketch(sk_bot, sk_top.moved(cq.Location(cq.Vector(0, 0,
                                                                     lip))))
            .loft())
    cut = cut.union(cone)
    return cut.union(box(x - s2 + lip, x + s2 - lip, y - s2 + lip,
                         y + s2 - lip, z_top + lip - 0.01, z_top + 200.0))


def chute_pt(s, w, h):
    """Chute-local (along, across, up-from-board) -> CAD point."""
    return (CH_O[0] + s * CH_D[0] + h * CH_N[0], CH_O[1] + w,
            CH_O[2] + s * CH_D[2] + h * CH_N[2])


def chute_box(s0, s1, w0, w1, h0, h1):
    """A box in the chute's own frame, placed on the slope."""
    b = box(0, s1 - s0, w0, w1, h0, h1).translate((s0, 0, 0))
    # local X along the slope: rotate about Y by +slope (X tips down)
    b = b.rotate((0, 0, 0), (0, 1, 0), C.CHUTE_SLOPE_DEG)
    return b.translate(CH_O)


def rrect_points(a, b, rc, n=240):
    """Dense outline of a rounded rectangle, half sizes a (X) by b (Y)."""
    pts = []
    corners = [(a - rc, b - rc, 0), (-(a - rc), b - rc, 90),
               (-(a - rc), -(b - rc), 180), (a - rc, -(b - rc), 270)]
    per = n // 4
    for cx, cy, a0 in corners:
        for i in range(per):
            t = math.radians(a0 + 90.0 * i / per)
            pts.append((cx + rc * math.cos(t), cy + rc * math.sin(t)))
    return pts


def polar_profile(shape_pts, angles):
    """Radius of a star-shaped outline at each polar angle (interpolated)."""
    pol = sorted(((math.atan2(y, x) % (2 * math.pi), math.hypot(x, y))
                  for x, y in shape_pts))
    out = []
    for th in angles:
        th = th % (2 * math.pi)
        lo = max((p for p in pol if p[0] <= th), default=pol[-1])
        hi = min((p for p in pol if p[0] >= th), default=pol[0])
        t0, r0 = lo
        t1, r1 = hi
        span = (t1 - t0) % (2 * math.pi)
        f = 0.0 if span < 1e-12 else ((th - t0) % (2 * math.pi)) / span
        out.append(r0 + (r1 - r0) * f)
    return out


# ═══════════════════════════════════════════════════════════════════════
#  ROTOR: hub, 6 dividers, 6 coloured rim arcs
# ═══════════════════════════════════════════════════════════════════════

HUB_Z1 = 500.0
SLOT_R0 = 14.5
SLOT_Z0 = ROTOR_Z0 + 3.0
SET_SCREW_Z = 480.0


def hub():
    h = cyl(HUB_R, ROTOR_Z0, HUB_Z1, AX, AY)
    h = h.cut(cyl(P.SHAFT_BORE / 2.0, ROTOR_Z0 - 1, HUB_Z1 + 1, AX, AY))
    for a in DIV_ANGLES:
        h = h.cut(radial_box(SLOT_R0, HUB_R + 1, -(DIV_T / 2 + 0.2),
                             DIV_T / 2 + 0.2, SLOT_Z0, HUB_Z1 + 1, a))
    # M3 set screw at 0 deg (between two dividers), nut dropped in from above
    h = h.cut(radial_box(3.0, HUB_R + 1, -P.M3_CLEAR / 2, P.M3_CLEAR / 2,
                         SET_SCREW_Z - P.M3_CLEAR / 2,
                         SET_SCREW_Z + P.M3_CLEAR / 2, 0.0))
    h = h.cut(radial_box(8.6, 8.6 + P.M3_NUT_H, -P.M3_NUT_AF / 2,
                         P.M3_NUT_AF / 2, SET_SCREW_Z - P.M3_NUT_AF / 2,
                         HUB_Z1 + 1, 0.0))
    return h


DIV_R0, DIV_R1 = HUB_R + 0.15, RIM_R - RIM_T - 0.3     # 28.15 .. 195.7
DIV_HOLE_R = 190.0
DIV_HOLE_Z = (ROTOR_Z0 + 10.0, ROTOR_Z1 - 10.0)        # 466, 486


def divider(k):
    a = DIV_ANGLES[k]
    t = DIV_T / 2.0
    d = radial_box(DIV_R0, DIV_R1, -t, t, ROTOR_Z0, ROTOR_Z1, a)
    d = d.union(radial_box(SLOT_R0 + 0.3, DIV_R0 + 0.5, -t, t, SLOT_Z0 + 0.3,
                           ROTOR_Z1, a))
    for z in DIV_HOLE_Z:
        p0 = polar(DIV_HOLE_R, a)
        nx, ny = -math.sin(math.radians(a)), math.cos(math.radians(a))
        d = d.cut(hhole(P.M3_CLEAR, (p0[0] - 5 * nx, p0[1] - 5 * ny, z),
                        (p0[0] + 5 * nx, p0[1] + 5 * ny, z)))
    return d


EAR_R0 = 184.0
EAR_GAP = 0.15


def rim_arc(k):
    c = COMP_ANGLES[k]
    a0, a1 = c - PITCH_DEG / 2.0, c + PITCH_DEG / 2.0
    r = sector(RIM_R - RIM_T, RIM_R, a0, a1, ROTOR_Z0, ROTOR_Z1)
    t = DIV_T / 2.0
    for e, side in ((a0, +1.0), (a1, -1.0)):
        w0, w1 = side * (t + EAR_GAP), side * (t + EAR_GAP + 4.0)
        ear = radial_box(EAR_R0, RIM_R - RIM_T + 0.5, min(w0, w1), max(w0, w1),
                         ROTOR_Z0, ROTOR_Z1, e)
        r = r.union(ear)
        for z in DIV_HOLE_Z:
            p0 = polar(DIV_HOLE_R, e)
            nx, ny = -math.sin(math.radians(e)), math.cos(math.radians(e))
            r = r.cut(hhole(P.M3_CLEAR, (p0[0] - 9 * nx, p0[1] - 9 * ny, z),
                            (p0[0] + 9 * nx, p0[1] + 9 * ny, z)))
    if k == 0:
        # home magnet: a boss OUTSIDE the rim (no strip can touch it), magnet
        # face down, 1 mm above the plate; a hall sensor under the plate
        # sees it when C1 is under the funnel.
        boss = sector(RIM_R - 0.5, RIM_R + 6.5, c - 3.5, c + 3.5, ROTOR_Z0,
                      ROTOR_Z0 + 10.0)
        r = r.union(boss)
        mx, my = polar(RIM_R + 3.25, c)
        r = r.cut(cyl(P.MAGNET["d"] / 2 + 0.15, ROTOR_Z0 - 1,
                      ROTOR_Z0 + P.MAGNET["h"] + 0.3, mx, my))
    return r


# ═══════════════════════════════════════════════════════════════════════
#  FUNNEL (one piece) + two arms that hang it from the rear legs
# ═══════════════════════════════════════════════════════════════════════

F_RIM = C.FUNNEL_RIM_Y * MM                    # 595
F_SLOT = C.FUNNEL_SLOT_TOP_Y * MM              # 512
F_NECK = C.FUNNEL_NECK_BOTTOM_Y * MM           # 502
F_R = C.FUNNEL_MOUTH_R * MM                    # 85
F_T = C.FUNNEL_WALL_T * MM                     # 2.4
F_L, F_W = C.FUNNEL_SLOT_L * MM, C.FUNNEL_SLOT_W * MM
F_RC = C.FUNNEL_SLOT_CORNER_R * MM
LUG_Z0, LUG_Z1 = 556.0, 560.0
LUG_Y_HOLE = 73.0
IR_Z = (F_NECK + F_SLOT) / 2.0                 # 507: a break-beam across the
IR_HOLE_D = 5.2                                # outlet sees every strip that
                                               # drops (5 mm IR LED + receiver)


def _loft(r_top, a, b, rc, z_bot, z_top):
    """Rounded-rectangle slot (half sizes a x b) at z_bot lofted up to a
    circle at z_top. Smooth OCC loft: one closed, valid solid (a polygon
    loft made a solid that meshed with holes)."""
    sb = cq.Sketch().rect(2 * a, 2 * b).vertices().fillet(rc)
    st = cq.Sketch().circle(r_top)
    return (cq.Workplane("XY").workplane(offset=z_bot).center(FX, FY)
            .placeSketch(sb, st.moved(cq.Location(cq.Vector(0, 0,
                                                            z_top - z_bot))))
            .loft())


def _slot_prism(a, b, rc, z0, z1):
    sk = cq.Sketch().rect(2 * a, 2 * b).vertices().fillet(rc)
    return (cq.Workplane("XY").workplane(offset=z0).center(FX, FY)
            .placeSketch(sk).extrude(z1 - z0))


def funnel():
    a, b = F_L / 2.0, F_W / 2.0
    outer = _loft(F_R + F_T, a + F_T, b + F_T, F_RC + F_T, F_SLOT, F_RIM)
    outer = outer.union(_slot_prism(a + F_T, b + F_T, F_RC + F_T, F_NECK,
                                    F_SLOT + 0.01))
    for s in (+1, -1):
        lug = box(FX - 8, FX + 8, min(s * 56, s * 82), max(s * 56, s * 82),
                  LUG_Z0, LUG_Z1)
        wedge = (cq.Workplane("YZ").polyline(
            [(s * 82, LUG_Z1), (s * 56, LUG_Z1), (s * 56, LUG_Z1 + 26)])
            .close().extrude(16).translate((FX - 8, 0, 0)))
        outer = outer.union(lug).union(wedge)
        outer = outer.cut(vhole(P.M3_CLEAR, LUG_Z0 - 1, LUG_Z1 + 1, FX,
                                s * LUG_Y_HOLE))
        outer = outer.cut(vhole(8.5, LUG_Z1, LUG_Z1 + 7, FX, s * LUG_Y_HOLE))
    # the cavity runs 1 mm past the rim (radius extrapolated) so the cut
    # leaves a clean top face -- a cylinder started 0.01 mm below the rim
    # left a sliver that meshed with 2,500 open edges
    # bosses for the IR break-beam: LED on one long side of the outlet,
    # receiver on the other. Their tops run up into the flare, so the funnel
    # still prints upside down with nothing overhanging.
    for s in (+1, -1):
        y0, y1 = s * (b + F_T - 0.5), s * (b + F_T + 6.0)
        outer = outer.union(box(FX - 6.0, FX + 6.0, min(y0, y1), max(y0, y1),
                                F_NECK, F_SLOT + 10.0))
    grow = (F_R - b) / (F_RIM - F_SLOT)
    inner = _loft(F_R + grow, a, b, F_RC, F_SLOT, F_RIM + 1.0)
    inner = inner.union(_slot_prism(a, b, F_RC, F_NECK - 1, F_SLOT + 0.02))
    f = outer.cut(inner)
    return f.cut(hhole(IR_HOLE_D, (FX, -(b + 20.0), IR_Z), (FX, b + 20.0, IR_Z)))


REAR_TOP = C.REAR_LEG_TOP_Y * MM               # 566 (leg top)
CAP_Z0, CAP_Z1 = REAR_TOP - 26.0, REAR_TOP + 4.0
ARM_Z0, ARM_Z1 = CAP_Z0, LUG_Z0                # 540..556: prints standing


def funnel_arm(side):
    """side +1: the rear leg at +135 deg (+Y), -1: the one at -135 deg."""
    lx, ly = LEG_CENTRES[135 if side > 0 else -135]
    s2 = P.LEG_SOCKET / 2.0
    o = s2 + P.WALL
    cap = box(lx - o, lx + o, ly - o, ly + o, CAP_Z0, CAP_Z1)
    tx, ty = FX, side * LUG_Y_HOLE
    dx, dy = tx - lx, ty - ly
    length = math.hypot(dx, dy) + 8.0
    ang = math.degrees(math.atan2(dy, dx))
    arm = rot_about_axis(box(lx, lx + length, ly - 8, ly + 8, ARM_Z0, ARM_Z1),
                         ang, lx, ly)
    part = cap.union(arm)
    # the leg's top seats on a 45-degree lip (that sets the arm's height);
    # open above it, so there is no roof to bridge
    part = part.cut(lipped_socket(lx, ly, CAP_Z0 - 1, REAR_TOP,
                                  CAP_Z1 - REAR_TOP))
    part = part.cut(vhole(P.M3_CLEAR, ARM_Z0 - 1, ARM_Z1 + 1, tx, ty))
    # wood screw into the leg, through the outward face of the cap
    part = part.cut(hhole(P.WOOD_SCREW_CLEAR, (lx, ly + side * (s2 - 1), 553.0),
                          (lx, ly + side * (o + 1), 553.0)))
    return part


# ═══════════════════════════════════════════════════════════════════════
#  UNDER THE PLATE: motor mount (boss + cage), servo cradle, gears, shutter
# ═══════════════════════════════════════════════════════════════════════

M4_BOLT_R = 17.0
M4_ANGLES = (0.0, 135.0, 225.0)     # nuts stay 2.7 mm clear of the cage walls


def motor_boss():
    p = cyl(BOSS_R, BOSS_Z0, PLATE_BOT, AX, AY)
    p = p.union(cyl(FLANGE_R, FLANGE_Z0, BOSS_Z0, AX, AY))
    p = p.cut(cyl(P.BEARING_POCKET / 2.0, PLATE_BOT - P.BEARING_608["w"] - 0.2,
                  PLATE_BOT + 1, AX, AY))
    p = p.cut(cyl(5.0, FLANGE_Z0 - 1, PLATE_BOT + 1, AX, AY))
    for a in M4_ANGLES:
        x, y = polar(M4_BOLT_R, a)
        p = p.cut(vhole(P.M4_CLEAR, FLANGE_Z0 - 1, PLATE_BOT + 1, x, y))
    return p


SERVO_BOLT_X = (-12.0, 12.0)
SERVO_BOLT_Z = 412.0


def motor_cage():
    h, wi = CAGE_HALF, CAGE_WALL_IN
    p = box(AX - h, AX + h, AY - h, AY + h, CAGE_TOP - 4.0, CAGE_TOP)   # top
    p = p.union(box(AX - h, AX + h, AY + wi, AY + h, CAGE_PLATE_TOP,
                    CAGE_TOP - 4.0))
    p = p.union(box(AX - h, AX + h, AY - h, AY - wi, CAGE_PLATE_TOP,
                    CAGE_TOP - 4.0))
    p = p.union(box(AX - h, AX + h, AY - h, AY + h, MOTOR_FACE, CAGE_PLATE_TOP))
    p = p.cut(cyl(5.5, CAGE_TOP - 5, CAGE_TOP + 1, AX, AY))
    for a in M4_ANGLES:
        x, y = polar(M4_BOLT_R, a)
        p = p.cut(vhole(P.M4_CLEAR, CAGE_TOP - 5, CAGE_TOP + 1, x, y))
        p = p.cut(hexprism(P.M4_NUT_AF, CAGE_TOP - 4.1, CAGE_TOP - 2.0,
                           x, y, rot=a))
    nema = P.NEMA17
    p = p.cut(cyl(nema["boss_d"] / 2 + 0.3, MOTOR_FACE - 1,
                  MOTOR_FACE + nema["boss_h"] + 0.5, AX, AY))
    p = p.cut(cyl(6.0, MOTOR_FACE - 1, CAGE_PLATE_TOP + 1, AX, AY))
    hp = nema["bolt_pitch"] / 2.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(vhole(P.M3_CLEAR, MOTOR_FACE - 1, CAGE_PLATE_TOP + 1,
                            AX + sx * hp, AY + sy * hp))
    for dx in SERVO_BOLT_X:
        p = p.cut(hhole(P.M3_CLEAR, (AX + dx, AY - h - 1, SERVO_BOLT_Z),
                        (AX + dx, AY - wi + 1, SERVO_BOLT_Z)))
    return p


def _servo_frame_box(l0, l1, w0, w1, z0, z1):
    """Box in the servo's frame: l along the servo (away from the rotor
    axis), w across it, origin at the servo's output shaft."""
    sx, sy = SERVO_AXIS
    b = box(sx + l0, sx + l1, sy + w0, sy + w1, z0, z1)
    return rot_about_axis(b, SERVO_DEG, sx, sy)


SV = P.SERVO
SERVO_HORN_TOP = RING_Z0 - 2.0                  # 435: under the pinion's lip
SERVO_BOTTOM = SERVO_HORN_TOP - SV["horn_top"]  # 391
SERVO_TAB_TOP = SERVO_BOTTOM + SV["tab_top"]    # 420
CRADLE_Z1 = SERVO_TAB_TOP - SV["tab_t"]          # the tabs rest ON the frame
CRADLE_Z0 = CRADLE_Z1 - 4.0
BODY_L0 = -SV["shaft_from_end"]                 # body from l = -10.2
BODY_L1 = BODY_L0 + SV["body_l"]                # to l = 30.5
BODY_MID = (BODY_L0 + BODY_L1) / 2.0


def servo_cradle():
    half_w = SV["body_w"] / 2.0
    frame = _servo_frame_box(BODY_MID - 29.0, BODY_MID + 29.0, -13.0, 13.0,
                             CRADLE_Z0, CRADLE_Z1)
    frame = frame.cut(_servo_frame_box(BODY_L0 - 0.3, BODY_L1 + 0.3,
                                       -half_w - 0.3, half_w + 0.3,
                                       CRADLE_Z0 - 1, CRADLE_Z1 + 1))
    # mounting plate against the cage's -Y wall, and a web out to the frame
    h = CAGE_HALF
    plate = box(AX - 20.0, AX + 20.0, AY - h - 4.0, AY - h, SERVO_BOLT_Z - 8.0,
                CRADLE_Z1)
    near = _servo_frame_box(BODY_MID - 29.0, BODY_L0 - 0.3, -13.0, 13.0,
                            SERVO_BOLT_Z - 8.0, CRADLE_Z1)
    web = box(AX - 13.0, AX + 3.0, AY - 38.0, AY - h, SERVO_BOLT_Z - 8.0,
              CRADLE_Z1)
    part = frame.union(plate).union(near).union(web)
    # keep the servo's body clear
    part = part.cut(_servo_frame_box(BODY_L0 - 0.3, BODY_L1 + 0.3,
                                     -half_w - 0.3, half_w + 0.3,
                                     SERVO_BOTTOM - 1, CRADLE_Z1 + 1))
    sx, sy = SERVO_AXIS
    for l in (BODY_MID - SV["hole_l"] / 2.0, BODY_MID + SV["hole_l"] / 2.0):
        for w in (-SV["hole_w"] / 2.0, SV["hole_w"] / 2.0):
            a = math.radians(SERVO_DEG)
            x = sx + l * math.cos(a) - w * math.sin(a)
            y = sy + l * math.sin(a) + w * math.cos(a)
            part = part.cut(vhole(SV["hole_d"], SERVO_BOLT_Z - 9.0,
                                  CRADLE_Z1 + 1, x, y))
    for dx in SERVO_BOLT_X:
        part = part.cut(hhole(P.M3_CLEAR, (AX + dx, AY - h - 5, SERVO_BOLT_Z),
                              (AX + dx, AY - h + 1, SERVO_BOLT_Z)))
    return part


RING_BOLT_R = 31.0
# put one of the ring's teeth exactly on the line to the pinion, so the
# pinion (which presents a gap on that line) meshes in the assembly
_RING_PITCH = 360.0 / C.RING_TEETH
RING_PHASE = SERVO_DEG - round(SERVO_DEG / _RING_PITCH) * _RING_PITCH
RING_BOLT_ANGLES = (-24.0, -8.0, 8.0, 24.0)


def gear_ring():
    pts, _ = involute_outline(MOD, C.RING_TEETH, backlash=0.20)
    g = (cq.Workplane("XY").workplane(offset=RING_Z0)
         .polyline(pts).close().extrude(RING_Z1 - RING_Z0)
         .rotate((0, 0, 0), (0, 0, 1), RING_PHASE).translate((AX, AY, 0)))
    g = g.cut(cyl(C.RING_BORE_R * MM, RING_Z0 - 1, RING_Z1 + 1, AX, AY))
    for a in RING_BOLT_ANGLES:
        x, y = polar(RING_BOLT_R, a)
        g = g.cut(vhole(P.M3_CLEAR, RING_Z0 - 1, RING_Z1 + 1, x, y))
        g = g.cut(hexprism(P.M3_NUT_AF, RING_Z0 - 0.1, RING_Z0 + P.M3_NUT_H,
                           x, y, rot=a + 30.0))
    return g


PINION_SKIRT_R = 13.25


def pinion():
    sx, sy = SERVO_AXIS
    pts, _ = involute_outline(MOD, C.PINION_TEETH, backlash=0.20)
    # mesh phase: a tooth of the pinion faces a gap of the ring
    rot = SERVO_DEG + 180.0 + (180.0 / C.PINION_TEETH)
    g = (cq.Workplane("XY").workplane(offset=RING_Z0)
         .polyline(pts).close().extrude(RING_Z1 - RING_Z0)
         .rotate((0, 0, 0), (0, 0, 1), rot).translate((sx, sy, 0)))
    g = g.union(cyl(PINION_SKIRT_R, SERVO_HORN_TOP - 3.0, RING_Z0, sx, sy))
    g = g.cut(cyl(SV["horn_d"] / 2 + 0.3, SERVO_HORN_TOP - 3.1,
                  SERVO_HORN_TOP, sx, sy))
    g = g.cut(cyl(4.0, SERVO_HORN_TOP - 4, RING_Z1 + 1, sx, sy))
    for a in (45, 135, 225, 315):
        x, y = polar(8.5, a, sx, sy)
        g = g.cut(vhole(P.M2_PILOT, SERVO_HORN_TOP - 4, RING_Z1 + 1, x, y))
    return g


SPLICE_R = (60.0, 110.0, 160.0)


def shutter_half(side):
    """side +1: the 0..+30 deg half; -1: the -30..0 deg half."""
    h = math.degrees(C.SHUTTER_HALF_ANGLE)
    a0, a1 = (0.0, h) if side > 0 else (-h, 0.0)
    b = sector(C.SHUTTER_R_IN * MM, C.SHUTTER_R_OUT * MM, a0, a1, SH_Z0, SH_Z1)
    for a in RING_BOLT_ANGLES:
        if a * side > 0:
            x, y = polar(RING_BOLT_R, a)
            b = b.cut(csk_down(P.M3_CLEAR, P.M3_CSK_D, SH_Z1, 10, x, y))
    for r in SPLICE_R:
        b = b.cut(csk_down(P.M3_CLEAR, P.M3_CSK_D, SH_Z1, 10, AX + r,
                           AY + side * 6.0))
    return b


SPLICE_Z0 = SH_Z0 - 4.0


def shutter_splice():
    s = box(AX + 45.0, AX + 185.0, AY - 12.0, AY + 12.0, SPLICE_Z0, SH_Z0)
    for r in SPLICE_R:
        for w in (-6.0, 6.0):
            s = s.cut(vhole(P.M3_CLEAR, SPLICE_Z0 - 1, SH_Z0 + 1, AX + r,
                            AY + w))
            s = s.cut(hexprism(P.M3_NUT_AF, SPLICE_Z0 - 0.1,
                               SPLICE_Z0 + P.M3_NUT_H, AX + r, AY + w))
    return s


# ═══════════════════════════════════════════════════════════════════════
#  FRAME: plate collars, feet, hall-sensor holder
# ═══════════════════════════════════════════════════════════════════════

COLLAR_Z0, COLLAR_Z1 = PLATE_BOT - 30.0, PLATE_BOT       # 419..449
ARM_IN_R = 199.0
SCREW_R = 205.0


def plate_collar(leg_deg):
    lx, ly = LEG_CENTRES[leg_deg]
    s2, o = P.LEG_SOCKET / 2.0, P.LEG_SOCKET / 2.0 + P.WALL
    sleeve = box(lx - o, lx + o, ly - o, ly + o, COLLAR_Z0, COLLAR_Z1)
    inward = leg_deg + 180.0
    reach = C.LEG_R * MM - ARM_IN_R
    arm = rot_about_axis(box(lx, lx + reach, ly - 13.0, ly + 13.0,
                             COLLAR_Z1 - 6.0, COLLAR_Z1), inward, lx, ly)
    part = sleeve.union(arm)
    part = part.cut(box(lx - s2, lx + s2, ly - s2, ly + s2, COLLAR_Z0 - 1,
                        COLLAR_Z1 + 1))
    for t in (-7.0, 7.0):
        a = math.radians(leg_deg)
        x = AX + SCREW_R * math.cos(a) - t * math.sin(a)
        y = AY + SCREW_R * math.sin(a) + t * math.cos(a)
        part = part.cut(csk_up(P.WOOD_SCREW_CLEAR, P.WOOD_SCREW_CSK,
                               COLLAR_Z1 - 6.0, 10, x, y))
    # wood screw into the leg through the outer face
    a = math.radians(leg_deg)
    ox, oy = math.copysign(1, math.cos(a)), math.copysign(1, math.sin(a))
    part = part.cut(hhole(P.WOOD_SCREW_CLEAR,
                          (lx + ox * (s2 - 1), ly, COLLAR_Z0 + 12.0),
                          (lx + ox * (o + 1), ly, COLLAR_Z0 + 12.0)))
    return part


FLOOR_BOARD = dict(x0=C.FLOOR_BOARD_X[0] * MM, x1=C.FLOOR_BOARD_X[1] * MM,
                   y=2 * C.FLOOR_BOARD_HALF_W * MM, t=C.FLOOR_BOARD_T * MM)
FOOT_Z0 = FLOOR_BOARD["t"]                      # 12
FOOT_FLOOR = FOOT_Z0 + 4.0                       # 16: leg bottoms
FOOT_Z1 = FOOT_FLOOR + 20.0


def foot(x, y):
    s2, o = P.LEG_SOCKET / 2.0, P.LEG_SOCKET / 2.0 + P.WALL
    f = box(x - 26, x + 26, y - 26, y + 26, FOOT_Z0, FOOT_FLOOR)
    f = f.union(box(x - o, x + o, y - o, y + o, FOOT_FLOOR, FOOT_Z1))
    f = f.cut(box(x - s2, x + s2, y - s2, y + s2, FOOT_FLOOR, FOOT_Z1 + 1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            f = f.cut(csk_down(P.WOOD_SCREW_CLEAR, P.WOOD_SCREW_CSK,
                               FOOT_FLOOR, 10, x + sx * 21.5, y + sy * 21.5))
    f = f.cut(hhole(P.WOOD_SCREW_CLEAR, (x + s2 - 1, y, FOOT_FLOOR + 10),
                    (x + o + 1, y, FOOT_FLOOR + 10)))
    return f


HALL_R = C.RIM_R * MM + 3.25                    # under the magnet on rim C1
HALL_XY = polar(HALL_R, FILL_DEG)
HALL_HOLE_R = P.HALL_HOLE_D / 2.0
HALL_FACE_Z = PLATE_TOP - 1.0                   # sensor face 1 mm under the
HALL_SEAT_Z = HALL_FACE_Z - P.HALL_SENSOR["t"]  # plate top, 2 mm under the magnet


def hall_holder():
    """A block screwed under the plate, with a boss that rises into a 6.5 mm
    hole drilled through the plate. The A3144 lies FLAT on the boss, face
    up, 2 mm under the C1 magnet: through 6 mm of MDF it would see ~17 mT,
    too little to switch reliably; here it sees ~140 mT. Its legs bend down
    through a slot and leave by the block's outer face."""
    a = FILL_DEG
    x, y = HALL_XY
    tx, ty = -math.sin(math.radians(a)), math.cos(math.radians(a))
    b = radial_box(HALL_R - 8, HALL_R + 8, -14, 14, PLATE_BOT - 9.0, PLATE_BOT,
                   a)
    b = b.union(cyl(HALL_HOLE_R - 0.25, PLATE_BOT - 0.5, HALL_SEAT_Z, x, y))
    # leg slot: down from the sensor's lead edge, out through the outer face
    b = b.cut(radial_box(HALL_R + 0.8, HALL_R + 9.0, -2.4, 2.4,
                         PLATE_BOT - 6.0, HALL_SEAT_Z + 1.0, a))
    for t in (-9.5, 9.5):
        b = b.cut(csk_up(P.WOOD_SCREW_CLEAR, P.WOOD_SCREW_CSK, PLATE_BOT - 9.0,
                         10, x + t * tx, y + t * ty))
    return b


# ═══════════════════════════════════════════════════════════════════════
#  DISCHARGE CHUTE: a 3 mm board + printed rails, back wall, supports
# ═══════════════════════════════════════════════════════════════════════

RAIL_W = P.RAIL_W


def rail_bounds(i):
    seg = CH_LEN / RAIL_SEGMENTS
    s0 = -CH_BACK if i == 0 else i * seg
    return s0, (i + 1) * seg


def chute_rail(i, side):
    s0, s1 = rail_bounds(i)
    w0, w1 = (CH_HALF, CH_HALF + RAIL_W) if side > 0 else \
        (-CH_HALF - RAIL_W, -CH_HALF)
    r = chute_box(s0, s1, w0, w1, 0.0, CH_WALL_H)
    wc = (w0 + w1) / 2.0
    for s in (s0 + 22.0, s1 - 22.0):
        p0 = chute_pt(s, wc, -0.5)
        p1 = chute_pt(s, wc, 14.0)
        r = r.cut(hhole(P.M3_PILOT, p0, p1))
    # pilot for the front-leg hanger screw, where the hanger meets this rail
    hx, hz = HANGER_PAD
    p = _chute_sh_at(hx, hz)
    if s0 + 5 < p[0] < s1 - 5:
        outer = w1 if side > 0 else w0
        a = (hx, outer + side * 0.5, hz)
        b = (hx, outer - side * 6.0, hz)
        r = r.cut(hhole(P.M3_PILOT, a, b))
    return r


def _chute_sh_at(x, z):
    """(s, h) in the chute frame of a point (x, ., z)."""
    dx, dz = x - CH_O[0], z - CH_O[2]
    s = dx * CH_D[0] + dz * CH_D[2]
    h = dx * CH_N[0] + dz * CH_N[2]
    return s, h


def chute_back_wall():
    x1 = CH_O[0]
    x0 = x1 - CH_BACK
    top = board_top_z(x0) + CH_WALL_H * math.cos(SLOPE) - 1.0
    w = box(x0, x1, -CH_HALF + 0.2, CH_HALF - 0.2, CH_O[2] - 10.0, top)
    # sits ON the sloping board: remove everything below its top surface
    below = chute_box(-50, 60, -200, 200, -40.0, 0.0)
    w = w.cut(below)
    # glued in (board + both rail ends): it only stops strips sliding back,
    # and a screw in a 4 mm wall would split it
    return w


FRONT_LEGS = (45, -45)
HANGER_X = LEG_CENTRES[45][0]
HANGER_PAD = (HANGER_X, board_top_z(HANGER_X) + 17.0)


def chute_hanger(side):
    leg = 45 if side > 0 else -45
    lx, ly = LEG_CENTRES[leg]
    s2, o = P.LEG_SOCKET / 2.0, P.LEG_SOCKET / 2.0 + P.WALL
    hx, hz = HANGER_PAD
    sleeve = box(lx - o, lx + o, ly - o, ly + o, hz - 15.0, hz + 15.0)
    rail_out = CH_HALF + RAIL_W
    inner_face = abs(ly) - o
    y0, y1 = sorted((side * (rail_out + 4.0), side * inner_face))
    arm = box(hx - 7, hx + 7, y0, y1, hz - 15, hz + 7)
    py0, py1 = sorted((side * rail_out, side * (rail_out + 4.0)))
    pad = box(hx - 10, hx + 10, py0, py1, hz - 15, hz + 10)
    part = sleeve.union(arm).union(pad)
    part = part.cut(box(lx - s2, lx + s2, ly - s2, ly + s2, hz - 16, hz + 16))
    part = part.cut(hhole(P.M3_CLEAR, (hx, side * (rail_out - 1), hz),
                          (hx, side * (rail_out + 30), hz)))
    part = part.cut(hhole(P.WOOD_SCREW_CLEAR, (lx + s2 - 1, ly, hz),
                          (lx + o + 1, ly, hz)))
    return part


POST_XY = (CH_O[0] + 9.0, 0.0)          # under the back of the chute


def chute_saddle():
    px, py = POST_XY
    s2, o = P.LEG_SOCKET / 2.0, P.LEG_SOCKET / 2.0 + P.WALL
    x0, x1 = px - 15.0, px + 15.0
    z_low = board_top_z(x1) - P.CHUTE_BOARD_T          # board bottom, low end
    sock_top = z_low - 6.0
    sock_bot = sock_top - 20.0
    sad = box(x0, x1, py - 27, py + 27, sock_top, board_top_z(x0) + 1)
    sad = sad.cut(chute_box(-60, 80, -300, 300, -P.CHUTE_BOARD_T, 60.0))
    # the socket's walls run out to the seat's full width, so the seat
    # never overhangs them (it prints socket-down without supports)
    sad = sad.union(box(px - o, px + o, py - 27, py + 27, sock_bot, sock_top))
    # the post seats on a 45-degree lip; above it the hole runs out under
    # the board (which rests on the ring of saddle round it): no bridge
    sad = sad.cut(lipped_socket(px, py, sock_bot - 1, sock_top))
    # the board just rests on it (a strip of double-sided tape stops it
    # rattling): bolts up through the board would put heads where strips
    # land. The hangers at the front legs hold the chute in place.
    sad = sad.cut(hhole(P.WOOD_SCREW_CLEAR, (px + s2 - 1, py, sock_bot + 8),
                        (px + o + 1, py, sock_bot + 8)))
    return sad, sock_top


# ═══════════════════════════════════════════════════════════════════════
#  the parts list
# ═══════════════════════════════════════════════════════════════════════

def all_parts():
    """[(name, qty_note, colour, solid)] -- every printed part, assembled."""
    parts = [("rotor_hub", "", "white", hub())]
    for k in range(C.N_COMPARTMENTS):
        parts.append(("rotor_divider_%d" % (k + 1), "", "white", divider(k)))
    for k in range(C.N_COMPARTMENTS):
        parts.append(("rotor_rim_C%d" % (k + 1), P.RIM_COLOURS[k],
                      P.RIM_COLOURS[k], rim_arc(k)))
    parts.append(("funnel", "", "grey", funnel()))
    parts.append(("funnel_arm_left", "", "grey", funnel_arm(+1)))
    parts.append(("funnel_arm_right", "", "grey", funnel_arm(-1)))
    parts.append(("motor_boss", "", "black", motor_boss()))
    parts.append(("motor_cage", "", "black", motor_cage()))
    parts.append(("servo_cradle", "", "black", servo_cradle()))
    parts.append(("gear_ring", "", "orange", gear_ring()))
    parts.append(("servo_pinion", "", "orange", pinion()))
    parts.append(("shutter_half_A", "", "orange", shutter_half(+1)))
    parts.append(("shutter_half_B", "", "orange", shutter_half(-1)))
    parts.append(("shutter_splice", "", "orange", shutter_splice()))
    for d in (45, -45, 135, -135):
        parts.append(("plate_collar_%+d" % d, "", "grey", plate_collar(d)))
    for d in (45, -45, 135, -135):
        x, y = LEG_CENTRES[d]
        parts.append(("foot_leg_%+d" % d, "", "grey", foot(x, y)))
    parts.append(("foot_chute_post", "", "grey", foot(*POST_XY)))
    parts.append(("hall_holder", "", "black", hall_holder()))
    for i in range(RAIL_SEGMENTS):
        for side, nm in ((+1, "L"), (-1, "R")):
            parts.append(("chute_rail_%d%s" % (i + 1, nm), "", "grey",
                          chute_rail(i, side)))
    parts.append(("chute_back_wall", "", "grey", chute_back_wall()))
    parts.append(("chute_hanger_left", "", "grey", chute_hanger(+1)))
    parts.append(("chute_hanger_right", "", "grey", chute_hanger(-1)))
    sad, _ = chute_saddle()
    parts.append(("chute_post_saddle", "", "grey", sad))
    return parts
