#!/usr/bin/env python3
"""
gen_r2_carousel.py -- write protos/R2Carousel.proto from carousel_config.py.
============================================================================

    python3 tools/gen_r2_carousel.py

The carousel exists as numbers (carousel_config.py), as a picture and a joint
chain (this PROTO), as the positions the controller writes strips to
(carousel_geometry.py) and as the parts you print (tools/r2_print). All of
them read the first, so moving the funnel or resizing the rotor is one edit
and a few re-runs -- never edits that have to agree.

WHAT R2 LOOKS LIKE IN WEBOTS
  The printed machine itself. tools/r2_print/build.py exports every part --
  printed, wooden and bought -- in its assembled position, stamped with
  carousel_config.geometry_stamp(). This script copies those meshes to
  protos/meshes/r2_carousel/ and hangs them on the robot: the frame and
  everything bolted to it on the Robot, the rotor's parts on the rotor joint,
  the shutter's on the shutter joint, the servo's pinion on its own joint.
  So the simulation shows exactly the parts on the bench.

  If the meshes are missing, or were made from different numbers (stamp
  mismatch), R2 is drawn from simple shapes computed here instead, and this
  script says so. Re-run tools/r2_print/build.py (needs CadQuery) to bring
  the meshes back in step.

MODELLING RULES (each learned the hard way on the gantry R2)
  * No boundingObject and no physics on anything a strip travels through:
    the funnel, the rotor, the plate, the shutter, the discharge chute. R2
    moves strips itself; a collision shell there only ejects them.
  * Round parts are meshes, not Cylinders. In R2025a a Cylinder's axis is
    its local +Z, which is what stood the old disc on its edge.
  * Appearances are DEF'd on the first Shape that uses them, never as bare
    children (Webots rejects that and silently greys every USE).
  * The only collision geometry is the legs, the chute post and the floor
    board, so R3 cannot drive into the frame.
"""

import math
import os
import shutil
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_carousel"))

import carousel_config as C          # noqa: E402
import carousel_geometry as G        # noqa: E402

OUT = os.path.join(ROOT, "protos", "R2Carousel.proto")
MESH_DIR = os.path.join(ROOT, "protos", "meshes", "r2_carousel")
MESH_URL = "meshes/r2_carousel"      # relative to the PROTO file
CAD_DIR = os.path.join(HERE, "r2_print", "out", "render")

# CAD (mm, Z up) -> station (m, Y up): X = x, Y = z, Z = -y
CAD_ROT = "1 0 0 -1.5707963"


# ═══════════════════════════════════════════════════════════════════════
#  appearances
# ═══════════════════════════════════════════════════════════════════════

_defined = set()


def app(name, rgb, rough=0.45, metal=0.3):
    """First use DEFs the appearance, later uses USE it."""
    if name in _defined:
        return "USE %s" % name
    _defined.add(name)
    return ("DEF %s PBRAppearance { baseColor %.3f %.3f %.3f roughness %.2f "
            "metalness %.2f }" % (name, rgb[0], rgb[1], rgb[2], rough, metal))


# name prefix -> (appearance DEF, colour, roughness, metalness)
LOOK = [
    ("rotor_rim_C", None, None, 0.5, 0.05),       # compartment colours
    ("rotor_", "R2_WHITE", (0.93, 0.93, 0.95), 0.45, 0.05),
    ("gear_ring", "R2_ORANGE", (0.95, 0.45, 0.10), 0.5, 0.05),
    ("shutter_", "R2_ORANGE", (0.95, 0.45, 0.10), 0.5, 0.05),
    ("servo_pinion", "R2_ORANGE", (0.95, 0.45, 0.10), 0.5, 0.05),
    ("servo_horn", "R2_WHITE", (0.93, 0.93, 0.95), 0.45, 0.05),
    ("servo_mg996r", "R2_SERVO", (0.12, 0.22, 0.65), 0.4, 0.1),
    ("motor_", "R2_BLACK", (0.16, 0.16, 0.18), 0.55, 0.05),
    ("servo_cradle", "R2_BLACK", (0.16, 0.16, 0.18), 0.55, 0.05),
    ("hall_", "R2_BLACK", (0.16, 0.16, 0.18), 0.55, 0.05),
    ("nema17", "R2_MOTOR", (0.20, 0.20, 0.22), 0.4, 0.6),
    ("base_plate", "R2_PLATE", (0.86, 0.85, 0.81), 0.6, 0.0),
    ("floor_board", "R2_WOOD", (0.78, 0.62, 0.42), 0.7, 0.0),
    ("chute_board", "R2_WOOD", (0.78, 0.62, 0.42), 0.7, 0.0),
    ("chute_post_saddle", "R2_GREY", (0.62, 0.64, 0.68), 0.5, 0.05),
    ("chute_post", "R2_WOOD", (0.78, 0.62, 0.42), 0.7, 0.0),
    ("leg_", "R2_WOOD", (0.78, 0.62, 0.42), 0.7, 0.0),
    ("coupler", "R2_METAL", (0.72, 0.72, 0.75), 0.3, 0.8),
    ("shaft", "R2_METAL", (0.72, 0.72, 0.75), 0.3, 0.8),
    ("bearing", "R2_METAL", (0.72, 0.72, 0.75), 0.3, 0.8),
    ("magnet", "R2_METAL", (0.72, 0.72, 0.75), 0.3, 0.8),
    ("", "R2_GREY", (0.62, 0.64, 0.68), 0.5, 0.05),  # everything else printed
]


def look_of(name):
    for prefix, def_, rgb, rough, metal in LOOK:
        if name.startswith(prefix):
            if def_ is None:
                k = int(name[len(prefix):]) - 1
                return app("C%d_APP" % (k + 1), C.COMPARTMENT_COLOURS[k],
                           rough, metal)
            return app(def_, rgb, rough, metal)
    raise ValueError(name)


# which joint each part rides on
ROTOR_PARTS = ("rotor_", "magnet", "shaft_8mm", "coupler_5_8")
SHUTTER_PARTS = ("gear_ring", "shutter_half_A", "shutter_half_B",
                 "shutter_splice")
PINION_PARTS = ("servo_pinion", "servo_horn")
def is_collider(name):
    return name.startswith("leg_") or name in ("chute_post", "floor_board")


def group_of(name):
    if name.startswith(ROTOR_PARTS):
        return "rotor"
    if name in SHUTTER_PARTS:
        return "shutter"
    if name in PINION_PARTS:
        return "pinion"
    return "fixed"


# ═══════════════════════════════════════════════════════════════════════
#  the CAD meshes
# ═══════════════════════════════════════════════════════════════════════

def _read_stamp(folder):
    try:
        with open(os.path.join(folder, "STAMP")) as fh:
            return fh.read().strip()
    except OSError:
        return None


def sync_meshes():
    """Copy fresh meshes from tools/r2_print/out/render if they match the
    config. Returns (ok, message)."""
    want = C.geometry_stamp()
    src = _read_stamp(CAD_DIR)
    if src == want:
        os.makedirs(MESH_DIR, exist_ok=True)
        names = sorted(f for f in os.listdir(CAD_DIR) if f.endswith(".stl"))
        for f in os.listdir(MESH_DIR):
            if f.endswith(".stl") and f not in names:
                os.remove(os.path.join(MESH_DIR, f))
        for f in names:
            shutil.copyfile(os.path.join(CAD_DIR, f), os.path.join(MESH_DIR, f))
        shutil.copyfile(os.path.join(CAD_DIR, "STAMP"),
                        os.path.join(MESH_DIR, "STAMP"))
        return True, "meshes copied from tools/r2_print/out/render"
    have = _read_stamp(MESH_DIR)
    if have == want:
        return True, "meshes in protos/meshes/r2_carousel are current"
    why = ("no meshes yet" if have is None and src is None else
           "the meshes were made from other numbers (stamp %s, config %s)"
           % (have or src, want))
    return False, why


def stl_bbox(path):
    """(min, max) corners of a binary or ASCII STL, in its own units."""
    with open(path, "rb") as fh:
        data = fh.read()
    lo, hi = [1e18] * 3, [-1e18] * 3

    def take(x, y, z):
        for i, v in enumerate((x, y, z)):
            lo[i] = min(lo[i], v)
            hi[i] = max(hi[i], v)
    n = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        for i in range(n):
            off = 84 + 50 * i + 12
            for j in range(3):
                take(*struct.unpack("<3f", data[off + 12 * j: off + 12 * j + 12]))
    else:
        for line in data.decode("ascii", "ignore").splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[0] == "vertex":
                take(*(float(v) for v in parts[1:]))
    return lo, hi


def mesh_shape(name, indent):
    pad = " " * indent
    return ("%sShape { appearance %s geometry Mesh { url [ \"%s/%s.stl\" ] } }"
            % (pad, look_of(name), MESH_URL, name))


def cad_transform(children, indent, origin=(0.0, 0.0, 0.0)):
    """Meshes in CAD millimetres, placed in a frame whose origin sits at
    station point `origin`."""
    pad = " " * indent
    return ("%sTransform {\n%s  translation %.5f %.5f %.5f\n%s  rotation %s\n"
            "%s  scale 0.001 0.001 0.001\n%s  children [\n%s\n%s  ]\n%s}"
            % (pad, pad, -origin[0], -origin[1], -origin[2], pad, CAD_ROT,
               pad, pad, "\n".join(children), pad, pad))


def mesh_parts():
    names = sorted(f[:-4] for f in os.listdir(MESH_DIR) if f.endswith(".stl"))
    groups = {"fixed": [], "rotor": [], "shutter": [], "pinion": []}
    for n in names:
        groups[group_of(n)].append(n)
    # appearances get DEF'd in the order the PROTO lists the shapes
    fixed = [cad_transform([mesh_shape(n, 10) for n in groups["fixed"]], 6)]
    rotor = [cad_transform([mesh_shape(n, 18) for n in groups["rotor"]], 14,
                           (C.AXIS_X, 0.0, C.AXIS_Z))]
    shutter = [cad_transform([mesh_shape(n, 18) for n in groups["shutter"]],
                             14, (C.AXIS_X, 0.0, C.AXIS_Z))]
    sx, _, sz = _pt(C.SERVO_R, C.SERVO_ANGLE, 0.0, C.AXIS_X, C.AXIS_Z)
    pinion = [cad_transform([mesh_shape(n, 18) for n in groups["pinion"]],
                            14, (sx, 0.0, sz))] if groups["pinion"] else None
    boxes = []
    for n in names:
        if is_collider(n):
            lo, hi = stl_bbox(os.path.join(MESH_DIR, n + ".stl"))
            # CAD mm -> station m: x, z_cad -> y, -y_cad -> z
            size = ((hi[0] - lo[0]) / 1000.0, (hi[2] - lo[2]) / 1000.0,
                    (hi[1] - lo[1]) / 1000.0)
            ctr = ((hi[0] + lo[0]) / 2000.0, (hi[2] + lo[2]) / 2000.0,
                   -(hi[1] + lo[1]) / 2000.0)
            boxes.append((ctr, size))
    return fixed, rotor, shutter, pinion, boxes, len(names)


# ═══════════════════════════════════════════════════════════════════════
#  FALLBACK: simple shapes, when there are no current meshes
# ═══════════════════════════════════════════════════════════════════════

def _fmt(v):
    return "%.5f" % v


class Mesh:
    """Vertices + faces with outward-normal checking on every face."""

    def __init__(self):
        self.pts = []
        self.faces = []

    def v(self, p):
        self.pts.append(p)
        return len(self.pts) - 1

    def face(self, idx, outward):
        """Add a polygon; flip it if its normal does not point `outward`."""
        p0, p1, p2 = (self.pts[i] for i in idx[:3])
        n = G.v_cross(G.v_sub(p1, p0), G.v_sub(p2, p0))
        if G.v_dot(n, outward) < 0.0:
            idx = list(reversed(idx))
        self.faces.append(list(idx))

    def ifs(self, crease=0.6):
        pts = ", ".join("%s %s %s" % tuple(_fmt(c) for c in p)
                        for p in self.pts)
        idx = " ".join(" ".join(str(i) for i in f) + " -1"
                       for f in self.faces)
        return ("IndexedFaceSet {\n  coord Coordinate { point [ %s ] }\n"
                "  coordIndex [ %s ]\n  creaseAngle %.2f\n}" % (pts, idx, crease))


def _pt(r, a, y, cx=0.0, cz=0.0):
    return (cx + r * math.cos(a), y, cz - r * math.sin(a))


def sector_prism(r_in, r_out, a0, a1, y0, y1, n=None, cx=0.0, cz=0.0):
    """Annular sector r_in..r_out, angle a0..a1, between heights y0 < y1.
    A full circle when a1 - a0 >= 2 pi (no end faces then)."""
    full = (a1 - a0) >= 2.0 * math.pi - 1e-9
    n = n or max(2, int(math.ceil(abs(a1 - a0) / math.radians(6.0))))
    m = Mesh()
    rows = []
    for i in range(n + 1):
        a = a0 + (a1 - a0) * i / n
        rows.append((m.v(_pt(r_in, a, y0, cx, cz)), m.v(_pt(r_out, a, y0, cx, cz)),
                     m.v(_pt(r_out, a, y1, cx, cz)), m.v(_pt(r_in, a, y1, cx, cz))))
    for i in range(n):
        a = a0 + (a1 - a0) * (i + 0.5) / n
        radial = (math.cos(a), 0.0, -math.sin(a))
        i0, o0, O0, I0 = rows[i]
        i1, o1, O1, I1 = rows[i + 1]
        m.face([I0, O0, O1, I1], (0, 1, 0))             # top
        m.face([i0, i1, o1, o0], (0, -1, 0))            # bottom
        m.face([o0, o1, O1, O0], radial)                # outer arc
        if r_in > 1e-6:
            m.face([i0, I0, I1, i1], G.v_scale(radial, -1))   # inner arc
    if not full:
        for (row, a, sgn) in ((rows[0], a0, -1.0), (rows[-1], a1, 1.0)):
            tang = (-math.sin(a) * sgn, 0.0, -math.cos(a) * sgn)
            i_, o_, O_, I_ = row
            m.face([i_, o_, O_, I_], tang)
    return m


def rrect_radius(a, b, rc, t):
    """Distance from the centre to a rounded rectangle (half sizes a, b,
    corner radius rc) along direction t."""
    c, s = math.cos(t), math.sin(t)

    def inside(r):
        x, y = abs(r * c), abs(r * s)
        if x > a or y > b:
            return False
        dx, dy = max(0.0, x - (a - rc)), max(0.0, y - (b - rc))
        return dx * dx + dy * dy <= rc * rc
    lo, hi = 0.0, a + b
    for _ in range(40):
        mid = (lo + hi) / 2.0
        lo, hi = (mid, hi) if inside(mid) else (lo, mid)
    return lo


def profile_shell(r_bot, y_bot, r_top, y_top, wall, cx, cz):
    """Thin shell between two star-shaped outlines (radius lists over the
    same angles): the funnel's slot-to-round loft, or a straight slot."""
    n = len(r_bot)
    m = Mesh()
    rows = []
    for i in range(n + 1):
        a = 2.0 * math.pi * (i % n) / n
        rows.append((m.v(_pt(r_top[i % n], a, y_top, cx, cz)),
                     m.v(_pt(r_top[i % n] + wall, a, y_top, cx, cz)),
                     m.v(_pt(r_bot[i % n] + wall, a, y_bot, cx, cz)),
                     m.v(_pt(r_bot[i % n], a, y_bot, cx, cz))))
    for i in range(n):
        a = 2.0 * math.pi * (i + 0.5) / n
        radial = (math.cos(a), 0.0, -math.sin(a))
        ti0, to0, bo0, bi0 = rows[i]
        ti1, to1, bo1, bi1 = rows[i + 1]
        m.face([to0, to1, bo1, bo0], radial)
        m.face([ti0, bi0, bi1, ti1], G.v_scale(radial, -1))
        m.face([ti0, ti1, to1, to0], (0, 1, 0))
        m.face([bi0, bo0, bo1, bi1], (0, -1, 0))
    return m


def shape(appearance, geometry, indent):
    pad = " " * indent
    geo = geometry.replace("\n", "\n" + pad + "  ")
    return "%sShape {\n%s  appearance %s\n%s  geometry %s\n%s}" % (
        pad, pad, appearance, pad, geo, pad)


def box(size, pos, appearance, indent, rot=None):
    pad = " " * indent
    r = "" if rot is None else ("%s  rotation %.6f %.6f %.6f %.6f\n"
                                % ((pad,) + tuple(rot)))
    return ("%sPose {\n%s  translation %.5f %.5f %.5f\n%s%s  children [\n%s\n"
            "%s  ]\n%s}" % (pad, pad, pos[0], pos[1], pos[2], r, pad,
                            shape(appearance, "Box { size %.5f %.5f %.5f }"
                                  % tuple(size), indent + 4), pad, pad))


def ifs_shape(mesh, appearance, indent):
    return shape(appearance, mesh.ifs(), indent)


WOOD = (0.78, 0.62, 0.42)
GREY = (0.62, 0.64, 0.68)
BLACK = (0.16, 0.16, 0.18)
ORANGE = (0.95, 0.45, 0.10)
WHITE = (0.93, 0.93, 0.95)


def simple_parts():
    """The machine from boxes and computed meshes (no CAD needed)."""
    ind = 6
    out, legs = [], []
    for a in C.LEG_ANGLES:
        x, _, z = _pt(C.LEG_R, a, 0.0, C.AXIS_X, C.AXIS_Z)
        top = C.REAR_LEG_TOP_Y if math.cos(a) < 0.0 else C.FRONT_LEG_TOP_Y
        legs.append(((x, top / 2.0, z), (C.LEG_SIZE, top, C.LEG_SIZE)))
        out.append(box(legs[-1][1], legs[-1][0], app("R2_WOOD", WOOD, 0.7, 0.0),
                       ind))
    # funnel arms: rear legs -> the funnel's two lugs
    for (x, _, z), _ in legs:
        if x > C.AXIS_X:
            continue
        tz = math.copysign(0.073, z)
        dx, dz = C.FUNNEL_X - x, tz - z
        length = math.hypot(dx, dz)
        out.append(box((length, 0.016, 0.016),
                       (x + dx / 2.0, C.FUNNEL_ARM_Y, z + dz / 2.0),
                       app("R2_GREY", GREY, 0.5, 0.05), ind,
                       rot=(0, 1, 0, math.atan2(-dz, dx))))
    # plate with its hole
    y0, y1 = C.PLATE_TOP_Y - C.PLATE_T, C.PLATE_TOP_Y
    h, a = C.HOLE_HALF_ANGLE, C.DISCHARGE_ANGLE
    for i, p in enumerate((
            sector_prism(C.PLATE_INNER_R, C.PLATE_R, a + h, a + 2 * math.pi - h,
                         y0, y1, cx=C.AXIS_X, cz=C.AXIS_Z),
            sector_prism(C.PLATE_INNER_R, C.HOLE_R_IN, a - h, a + h, y0, y1,
                         cx=C.AXIS_X, cz=C.AXIS_Z),
            sector_prism(C.HOLE_R_OUT, C.PLATE_R, a - h, a + h, y0, y1,
                         cx=C.AXIS_X, cz=C.AXIS_Z))):
        out.append(ifs_shape(p, app("R2_PLATE", (0.86, 0.85, 0.81), 0.6, 0.0),
                             ind))
    # funnel: round mouth lofted to the slot, then a short straight slot
    n = 72
    ts = [2.0 * math.pi * i / n for i in range(n)]
    slot = [rrect_radius(C.FUNNEL_SLOT_L / 2.0, C.FUNNEL_SLOT_W / 2.0,
                         C.FUNNEL_SLOT_CORNER_R, t) for t in ts]
    mouth = [C.FUNNEL_MOUTH_R] * n
    for m in (profile_shell(slot, C.FUNNEL_SLOT_TOP_Y, mouth, C.FUNNEL_RIM_Y,
                            C.FUNNEL_WALL_T, C.FUNNEL_X, C.FUNNEL_Z),
              profile_shell(slot, C.FUNNEL_NECK_BOTTOM_Y, slot,
                            C.FUNNEL_SLOT_TOP_Y, C.FUNNEL_WALL_T,
                            C.FUNNEL_X, C.FUNNEL_Z)):
        out.append(ifs_shape(m, app("R2_GREY", GREY, 0.5, 0.05), ind))
    # under the plate: motor mount, stepper, servo, pinion (static here)
    out.append(ifs_shape(sector_prism(0.0, C.FLANGE_R, 0.0, 2 * math.pi,
                                      C.FLANGE_BOTTOM_Y, C.BOSS_BOTTOM_Y, n=36,
                                      cx=C.AXIS_X, cz=C.AXIS_Z),
                         app("R2_BLACK", BLACK, 0.55, 0.05), ind))
    out.append(ifs_shape(sector_prism(0.0, C.BOSS_R, 0.0, 2 * math.pi,
                                      C.BOSS_BOTTOM_Y, y0, n=36,
                                      cx=C.AXIS_X, cz=C.AXIS_Z),
                         "USE R2_BLACK", ind))
    sx, sy, sz = C.STEPPER_BOX
    out.append(box((0.046, C.FLANGE_BOTTOM_Y - C.MOTOR_FACE_Y, 0.046),
                   (C.AXIS_X, (C.FLANGE_BOTTOM_Y + C.MOTOR_FACE_Y) / 2.0,
                    C.AXIS_Z), "USE R2_BLACK", ind))
    out.append(box((sx, sy, sz), (C.AXIS_X, C.MOTOR_FACE_Y - sy / 2.0,
                                  C.AXIS_Z),
                   app("R2_MOTOR", (0.2, 0.2, 0.22), 0.4, 0.6), ind))
    px, _, pz = _pt(C.SERVO_R, C.SERVO_ANGLE, 0.0, C.AXIS_X, C.AXIS_Z)
    vx, vy, vz = C.SERVO_BOX
    ox, oz = 0.010 * math.cos(C.SERVO_ANGLE), -0.010 * math.sin(C.SERVO_ANGLE)
    out.append(box((vx, vy, vz), (px + ox, C.RING_BOTTOM_Y - 0.009 - vy / 2.0,
                                  pz + oz),
                   app("R2_SERVO", (0.12, 0.22, 0.65), 0.4, 0.1), ind,
                   rot=(0, 1, 0, C.SERVO_ANGLE)))
    rp = C.GEAR_MODULE * C.PINION_TEETH / 2.0
    out.append(ifs_shape(sector_prism(0.004, rp + C.GEAR_MODULE, 0.0,
                                      2 * math.pi, C.RING_BOTTOM_Y,
                                      C.RING_TOP_Y, n=24, cx=px, cz=pz),
                         app("R2_ORANGE", ORANGE, 0.5, 0.05), ind))
    # discharge chute: board + two walls + back stop
    s = G.SLOPE
    x0, x1 = C.CHUTE_START_X, C.CHUTE_EXIT_X
    length = (x1 - x0) / math.cos(s)
    xm = (x0 + x1) / 2.0
    ym = G.chute_floor_y(xm)
    nrm = (math.sin(s), math.cos(s), 0.0)
    rot = (0.0, 0.0, 1.0, -s)
    floor_c = G.v_sub((xm, ym, 0.0), G.v_scale(nrm, C.CHUTE_FLOOR_T / 2.0))
    half = C.CHUTE_HALF_W + C.CHUTE_WALL_T
    out.append(box((length, C.CHUTE_FLOOR_T, 2 * half), floor_c,
                   "USE R2_WOOD", ind, rot=rot))
    for sgn in (-1.0, 1.0):
        c = G.v_add((xm, ym, sgn * (C.CHUTE_HALF_W + C.CHUTE_WALL_T / 2.0)),
                    G.v_scale(nrm, C.CHUTE_WALL_H / 2.0))
        out.append(box((length, C.CHUTE_WALL_H, C.CHUTE_WALL_T), c,
                       "USE R2_GREY", ind, rot=rot))
    yb = G.chute_floor_y(x0)
    out.append(box((0.004, C.CHUTE_WALL_H, 2 * C.CHUTE_HALF_W),
                   (x0 - 0.002, yb + C.CHUTE_WALL_H / 2.0, 0.0),
                   "USE R2_GREY", ind))

    # rotor (its own frame: origin on the axis)
    ry0, ry1 = C.ROTOR_BOTTOM_Y, C.ROTOR_TOP_Y
    rotor = [ifs_shape(sector_prism(0.004, C.HUB_R, 0.0, 2 * math.pi, ry0,
                                    ry1 + 0.004, n=36),
                       app("R2_WHITE", WHITE, 0.45, 0.05), 14)]
    half_p = C.PITCH_ANGLE / 2.0
    for k in range(C.N_COMPARTMENTS):
        centre = C.FILL_ANGLE + k * C.PITCH_ANGLE
        a = centre - half_p
        r0, r1 = C.HUB_R, C.RIM_R - C.RIM_T
        rotor.append(box((r1 - r0, ry1 - ry0, C.DIVIDER_T),
                         _pt((r0 + r1) / 2.0, a, (ry0 + ry1) / 2.0),
                         "USE R2_WHITE", 14, rot=(0, 1, 0, a)))
        rim = sector_prism(C.RIM_R - C.RIM_T, C.RIM_R, centre - half_p,
                           centre + half_p, ry0, ry1)
        rotor.append(ifs_shape(rim, app("C%d_APP" % (k + 1),
                                        C.COMPARTMENT_COLOURS[k], 0.5, 0.05),
                               14))
    # shutter blade + the gear ring under it
    sy1 = C.SHUTTER_TOP_Y
    shutter = [
        ifs_shape(sector_prism(C.SHUTTER_R_IN, C.SHUTTER_R_OUT,
                               C.DISCHARGE_ANGLE - C.SHUTTER_HALF_ANGLE,
                               C.DISCHARGE_ANGLE + C.SHUTTER_HALF_ANGLE,
                               sy1 - C.SHUTTER_T, sy1), "USE R2_ORANGE", 14),
        ifs_shape(sector_prism(C.RING_BORE_R, C.GEAR_MODULE *
                               (C.RING_TEETH / 2.0 + 1.0), 0.0, 2 * math.pi,
                               C.RING_BOTTOM_Y, C.RING_TOP_Y, n=40),
                  "USE R2_ORANGE", 14)]
    boxes = list(legs)
    return out, rotor, shutter, None, boxes


# ═══════════════════════════════════════════════════════════════════════
#  the PROTO
# ═══════════════════════════════════════════════════════════════════════

HEADER = '''#VRML_SIM R2025a utf8
# R2Carousel -- GENERATED by tools/gen_r2_carousel.py from
#               controllers/r2_carousel/carousel_config.py. Do not hand-edit.
#               Drawn from: %s
#
# The carousel R2: two actuators, no rails.
#
#   carousel_motor  (stepper)  turns the 6-compartment rotor, 60 deg a step
#   shutter_servo   (servo)    swings the shutter off the discharge hole,
#                              through a 50:20 gear pair (shutter_pinion is
#                              the servo's pinion, turned to match -- drawing
#                              only)
#
#   funnel (fill station, -X, under R1's chute)
#      |
#      v   compartment under the funnel receives the strip
#   [ rotor: hub + 6 dividers + coloured rim, over a FIXED base plate ]
#      |   stepper brings a full compartment round to +X
#      v
#   hole in the base plate -> shutter opens -> discharge chute -> R3
#
# Station frame: +X toward R3, +Y up. Rotor axis at (%.3f, *, %.3f);
# compartment k is under the funnel when carousel_sensor reads -k*60 deg.
#
# No boundingObject anywhere a strip travels: the controller (a supervisor)
# moves the strips itself. Only the legs, the chute post and the floor board
# collide, to keep R3 out of the frame.

PROTO R2Carousel [
  field SFVec3f    translation     0 0 0
  field SFRotation rotation        0 1 0 0
  field SFString   name            "R2"
  field SFString   controller      "r2_carousel"
  field MFString   controllerArgs  []
  field SFString   customData      ""
  field SFBool     supervisor      TRUE
]
{
  Robot {
    translation    IS translation
    rotation       IS rotation
    name           IS name
    controller     IS controller
    controllerArgs IS controllerArgs
    customData     IS customData
    supervisor     IS supervisor
    children [
'''

ROTOR_JOINT = '''
      # -- ROTOR: stepper ----------------------------------------------
      DEF ROTOR_JOINT HingeJoint {
        jointParameters HingeJointParameters {
          axis 0 1 0
          anchor %.5f 0 %.5f
        }
        device [
          RotationalMotor {
            name "%s"
            maxVelocity %.3f
            maxTorque 12
            controlPID 60 0 0
            sound ""
          }
          PositionSensor { name "%s" }
        ]
        endPoint DEF ROTOR Solid {
          translation %.5f 0 %.5f
          name "rotor"
          children [
%s
          ]
        }
      }'''

SHUTTER_JOINT = '''
      # -- SHUTTER: servo, through the gear ring -----------------------
      DEF SHUTTER_JOINT HingeJoint {
        jointParameters HingeJointParameters {
          axis 0 1 0
          anchor %.5f 0 %.5f
        }
        device [
          RotationalMotor {
            name "%s"
            maxVelocity %.3f
            minPosition %.4f
            maxPosition %.4f
            maxTorque 40
            controlPID 60 0 0
            sound ""
          }
          PositionSensor { name "%s" }
        ]
        endPoint DEF SHUTTER Solid {
          translation %.5f 0 %.5f
          name "shutter"
          children [
%s
          ]
        }
      }'''

PINION_JOINT = '''
      # -- the servo's pinion: turns -%.1fx the shutter (drawing only) --
      DEF PINION_JOINT HingeJoint {
        jointParameters HingeJointParameters {
          axis 0 1 0
          anchor %.5f 0 %.5f
        }
        device [
          RotationalMotor {
            name "%s"
            maxVelocity %.3f
            minPosition %.4f
            maxPosition %.4f
            maxTorque %.0f
            controlPID 60 0 0
            sound ""
          }
        ]
        endPoint DEF PINION Solid {
          translation %.5f 0 %.5f
          name "pinion"
          children [
%s
          ]
        }
      }'''


def generate():
    _defined.clear()
    ok, why = sync_meshes()
    if ok:
        fixed, rotor, shutter, pinion, boxes, n = mesh_parts()
        source = "the printed parts' meshes (stamp %s, %d parts)" % (
            C.geometry_stamp(), n)
    else:
        fixed, rotor, shutter, pinion, boxes = simple_parts()
        source = "simple shapes (%s)" % why
    text = HEADER % (source, C.AXIS_X, C.AXIS_Z)
    text += "\n".join(fixed)
    text += ROTOR_JOINT % (C.AXIS_X, C.AXIS_Z, C.MOTOR_ROTOR, C.ROTOR_SPEED,
                           C.SENSOR_ROTOR, C.AXIS_X, C.AXIS_Z,
                           "\n".join(rotor))
    text += SHUTTER_JOINT % (C.AXIS_X, C.AXIS_Z, C.MOTOR_SHUTTER,
                             C.SHUTTER_SPEED, C.SHUTTER_CLOSED - 0.01,
                             C.SHUTTER_OPEN + 0.01, C.SENSOR_SHUTTER,
                             C.AXIS_X, C.AXIS_Z, "\n".join(shutter))
    if pinion:
        px, _, pz = _pt(C.SERVO_R, C.SERVO_ANGLE, 0.0, C.AXIS_X, C.AXIS_Z)
        g = C.GEAR_RATIO
        text += PINION_JOINT % (g, px, pz, C.MOTOR_PINION,
                                C.SHUTTER_SPEED * g + 0.5,
                                -g * (C.SHUTTER_OPEN + 0.01), g * 0.01 + 0.01,
                                40 * g, px, pz, "\n".join(pinion))
    bo = "\n".join(
        "        Pose { translation %.5f %.5f %.5f children [ Box { size %.4f "
        "%.4f %.4f } ] }" % (c + s) for c, s in boxes)
    text += '''
    ]
    boundingObject Group {
      children [
%s
      ]
    }
  }
}
''' % bo
    return text, source


def main():
    text, source = generate()
    with open(OUT, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    print("wrote %s  (%d bytes)" % (os.path.relpath(OUT, ROOT), len(text)))
    print("  drawn from      %s" % source)
    if "simple shapes" in source:
        print("  NOTE: run tools/r2_print/build.py (CadQuery) to draw R2 with "
              "the real printed parts")
    print("  rotor axis      (%.3f, %.3f)  pitch r %.3f" % (C.AXIS_X, C.AXIS_Z,
                                                             C.PITCH_R))
    print("  funnel          (%.3f, %.3f)  rim %.3f  slot %.0f x %.0f mm"
          % (C.FUNNEL_X, C.FUNNEL_Z, C.FUNNEL_RIM_Y, C.FUNNEL_SLOT_L * 1000,
             C.FUNNEL_SLOT_W * 1000))
    print("  plate top       %.3f   rotor %.3f..%.3f" % (C.PLATE_TOP_Y,
                                                        C.ROTOR_BOTTOM_Y,
                                                        C.ROTOR_TOP_Y))
    print("  chute           x %.3f -> %.3f   y %.3f -> %.3f"
          % (C.CHUTE_START_X, C.CHUTE_EXIT_X, C.CHUTE_START_Y, C.CHUTE_EXIT_Y))
    print("  R3 dock centre  x %.3f  (container at %.3f, rim %.3f)"
          % (C.DOCK_R3_X, C.DOCK_CONT_X, C.R3_CONT_RIM_Y))


if __name__ == "__main__":
    main()
