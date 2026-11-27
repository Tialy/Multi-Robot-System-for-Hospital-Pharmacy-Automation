#!/usr/bin/env python3
"""
build.py -- make the printable R2 and prove it fits together.
==============================================================

    python3 tools/r2_print/build.py            # everything
    python3 tools/r2_print/build.py --quick    # skip the slow sweep checks

Writes tools/r2_print/out/:

    stl/<part>.stl          one file per printed part, already lying in the
                            orientation it prints in (no supports needed)
    R2_assembly.step        the whole machine, printed + wood + bought parts,
                            for Fusion 360 / FreeCAD / Onshape
    render/<part>.stl       the same parts in their assembled positions
    report.txt              every check below, PASS/FAIL
    parts.json              part table for the guide

CHECKS (each one is something that would otherwise be found with a hacksaw)
    1. every part fits the A1 mini's 180 mm bed, with margin
    2. every STL is a closed, valid solid
    3. nothing in the assembly overlaps anything else
    4. the rotor turns a full compartment without touching anything
    5. the shutter swings open without touching anything
    6. the gears mesh: pinion and ring turn together without clashing
    7. the biggest strip goes through the funnel, lies in one compartment,
       and falls through the hole onto the chute
"""

import json
import math
import os
import sys
import time

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parts as PT                      # noqa: E402
import print_config as P                # noqa: E402
from parts import C                     # noqa: E402

OUT = os.path.join(HERE, "out")
QUICK = "--quick" in sys.argv

_report = []


def check(name, ok, detail=""):
    _report.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name
          + (("   [" + detail + "]") if detail else ""), flush=True)
    return ok


# ═══════════════════════════════════════════════════════════════════════
#  wood and bought parts (for the assembly, the checks and the renders)
# ═══════════════════════════════════════════════════════════════════════

def plate_solid():
    p = PT.cyl(C.PLATE_R * 1000, PT.PLATE_BOT, PT.PLATE_TOP, PT.AX, PT.AY)
    p = p.cut(PT.cyl(5.0, PT.PLATE_BOT - 1, PT.PLATE_TOP + 1, PT.AX, PT.AY))
    h = math.degrees(C.HOLE_HALF_ANGLE)
    p = p.cut(PT.sector(C.HOLE_R_IN * 1000, C.HOLE_R_OUT * 1000, -h, h,
                        PT.PLATE_BOT - 1, PT.PLATE_TOP + 1))
    for a in PT.M4_ANGLES:
        x, y = PT.polar(PT.M4_BOLT_R, a)
        p = p.cut(PT.csk_down(P.M4_CLEAR, P.M4_CSK_D, PT.PLATE_TOP, 10, x, y))
    hx, hy = PT.HALL_XY
    p = p.cut(PT.cyl(PT.HALL_HOLE_R, PT.PLATE_BOT - 1, PT.PLATE_TOP + 1, hx, hy))
    return p


def leg(x, y, z0, z1):
    s = P.LEG / 2.0
    return PT.box(x - s, x + s, y - s, y + s, z0, z1)


def servo_body():
    sv = P.SERVO
    hw = sv["body_w"] / 2.0
    b = PT._servo_frame_box(PT.BODY_L0, PT.BODY_L1, -hw, hw, PT.SERVO_BOTTOM,
                            PT.SERVO_BOTTOM + sv["case_h"])
    tab_l0 = PT.BODY_MID - sv["tab_span"] / 2.0
    tab_l1 = PT.BODY_MID + sv["tab_span"] / 2.0
    b = b.union(PT._servo_frame_box(tab_l0, tab_l1, -hw, hw,
                                    PT.SERVO_TAB_TOP - sv["tab_t"],
                                    PT.SERVO_TAB_TOP))
    sx, sy = PT.SERVO_AXIS
    b = b.union(PT.cyl(6.5, PT.SERVO_BOTTOM + sv["case_h"],
                       PT.SERVO_HORN_TOP - sv["horn_t"], sx, sy))
    return b


def others():
    """[(name, kind, colour, solid)] -- the parts you do not print."""
    fb = PT.FLOOR_BOARD
    out = [("floor_board", "wood", "wood",
            PT.box(fb["x0"], fb["x1"], -fb["y"] / 2, fb["y"] / 2, 0, fb["t"]))]
    out.append(("base_plate", "wood", "plate", plate_solid()))
    out.append(("chute_board", "wood", "wood",
                PT.chute_box(-PT.CH_BACK, PT.CH_LEN, -P.CHUTE_BOARD_W / 2,
                             P.CHUTE_BOARD_W / 2, -P.CHUTE_BOARD_T, 0.0)))
    for d in (45, -45):
        x, y = PT.LEG_CENTRES[d]
        out.append(("leg_front_%+d" % d, "wood", "wood",
                    leg(x, y, PT.FOOT_FLOOR, PT.PLATE_BOT)))
    for d in (135, -135):
        x, y = PT.LEG_CENTRES[d]
        out.append(("leg_rear_%+d" % d, "wood", "wood",
                    leg(x, y, PT.FOOT_FLOOR, PT.REAR_TOP)))
    _, sock_top = PT.chute_saddle()
    out.append(("chute_post", "wood", "wood",
                leg(PT.POST_XY[0], PT.POST_XY[1], PT.FOOT_FLOOR, sock_top)))
    nema = P.NEMA17
    s = nema["side"] / 2.0
    m = PT.box(PT.AX - s, PT.AX + s, PT.AY - s, PT.AY + s,
               PT.MOTOR_FACE - nema["body_len"], PT.MOTOR_FACE)
    m = m.union(PT.cyl(nema["boss_d"] / 2, PT.MOTOR_FACE,
                       PT.MOTOR_FACE + nema["boss_h"], PT.AX, PT.AY))
    m = m.union(PT.cyl(nema["shaft_d"] / 2, PT.MOTOR_FACE + nema["boss_h"],
                       PT.MOTOR_FACE + nema["shaft_len"], PT.AX, PT.AY))
    out.append(("nema17", "bought", "metal", m))
    cz0 = PT.CAGE_TOP - 4.0 - 0.5 - P.COUPLER["length"]
    out.append(("coupler_5_8", "bought", "metal",
                PT.cyl(P.COUPLER["od"] / 2, cz0, cz0 + P.COUPLER["length"],
                       PT.AX, PT.AY)
                .cut(PT.cyl(2.5, cz0 - 1, cz0 + 12.5, PT.AX, PT.AY))
                .cut(PT.cyl(4.0, cz0 + 12.5, cz0 + 30, PT.AX, PT.AY))))
    out.append(("shaft_8mm", "bought", "metal",
                PT.cyl(P.SHAFT_D / 2, cz0 + 12.5, PT.HUB_Z1 - 2.0,
                       PT.AX, PT.AY)))
    b = P.BEARING_608
    out.append(("bearing_608", "bought", "metal",
                PT.ring(b["id"] / 2, b["od"] / 2, PT.PLATE_BOT - b["w"],
                        PT.PLATE_BOT)))
    out.append(("servo_mg996r", "bought", "servo", servo_body()))
    sx, sy = PT.SERVO_AXIS
    out.append(("servo_horn", "bought", "white",
                PT.cyl(P.SERVO["horn_d"] / 2, PT.SERVO_HORN_TOP -
                       P.SERVO["horn_t"], PT.SERVO_HORN_TOP, sx, sy)))
    mx, my = PT.polar(C.RIM_R * 1000 + 3.25, PT.FILL_DEG)
    out.append(("magnet", "bought", "metal",
                PT.cyl(P.MAGNET["d"] / 2, PT.ROTOR_Z0,
                       PT.ROTOR_Z0 + P.MAGNET["h"], mx, my)))
    hs = P.HALL_SENSOR
    out.append(("hall_a3144", "bought", "black",
                PT.radial_box(PT.HALL_R - hs["h"] / 2, PT.HALL_R + hs["h"] / 2,
                              -hs["w"] / 2, hs["w"] / 2, PT.HALL_SEAT_Z,
                              PT.HALL_FACE_Z, PT.FILL_DEG)))
    return out


# ═══════════════════════════════════════════════════════════════════════
#  laying parts on the bed
# ═══════════════════════════════════════════════════════════════════════

def _to_bed(wp):
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2,
                         -bb.zmin))


def _best_spin(wp):
    """Turn a part about Z until its footprint is smallest."""
    best = None
    for a in range(0, 180, 3):
        t = wp.rotate((0, 0, 0), (0, 0, 1), a)
        bb = t.val().BoundingBox()
        key = max(bb.xlen, bb.ylen)
        if best is None or key < best[0] - 1e-6:
            best = (key, a, t)
    return best[2], best[1]


def print_aids(name, wp):
    """Print-only additions, not part of the assembled machine.

    motor_cage prints top-plate down, so its motor plate is a 38 mm bridge;
    one 0.2 mm skin across the plate's holes (the Ø12 shaft hole and the
    four M3 holes) lets every bridge strand run wall to wall. Drill or
    knife the skin out after printing."""
    if name == "motor_cage":
        h = PT.CAGE_HALF - 0.01
        skin = PT.box(PT.AX - h, PT.AX + h, PT.AY - h, PT.AY + h,
                      PT.CAGE_PLATE_TOP - 0.2, PT.CAGE_PLATE_TOP)
        wp = wp.union(skin)
    return wp


def orient(name, wp):
    """Print orientation for each part (all chosen to need no supports)."""
    wp = print_aids(name, wp)
    if name.startswith("rotor_divider"):
        k = int(name.rsplit("_", 1)[1]) - 1
        a = PT.DIV_ANGLES[k]
        wp = wp.rotate((PT.AX, PT.AY, 0), (PT.AX, PT.AY, 1), -a)
        wp = wp.rotate((0, 0, 0), (1, 0, 0), 90)            # flat on its side
    elif name.startswith("chute_rail"):
        wp = wp.translate(tuple(-v for v in PT.CH_O))
        wp = wp.rotate((0, 0, 0), (0, 1, 0), -C.CHUTE_SLOPE_DEG)
        wp = wp.rotate((0, 0, 0), (1, 0, 0), 90)            # on its side
    elif name == "chute_back_wall":
        wp = wp.rotate((0, 0, 0), (0, 1, 0), 90)            # face down
    elif name in ("funnel", "servo_cradle", "servo_pinion",
                  "motor_cage") or name.startswith("plate_collar"):
        wp = wp.rotate((0, 0, 0), (1, 0, 0), 180)           # upside down
    wp = _to_bed(wp)
    wp, spin = _best_spin(wp)
    return _to_bed(wp), spin


ORIENT_NOTE = {
    "rotor_hub": "upright, slots up",
    "rotor_divider": "flat on its side, diagonal on the bed",
    "rotor_rim": "standing on its bottom edge, diagonal on the bed",
    "funnel": "upside down, wide rim on the bed",
    "funnel_arm": "upright, cap opening down",
    "motor_boss": "flange down",
    "motor_cage": "top plate down; then drill out the thin skin over "
                  "the motor-plate holes",
    "servo_cradle": "upside down, frame on the bed",
    "gear_ring": "flat, nut pockets down",
    "servo_pinion": "teeth down, horn recess up",
    "shutter_half": "flat, countersinks up",
    "shutter_splice": "flat, nut pockets down",
    "plate_collar": "upside down, arm on the bed",
    "foot": "flange down",
    "hall_holder": "as installed, screw heads down",
    "chute_rail": "on its side",
    "chute_back_wall": "face down",
    "chute_hanger": "upright, sleeve opening down",
    "chute_post_saddle": "socket opening down",
}


def note_for(name):
    for k in sorted(ORIENT_NOTE, key=len, reverse=True):
        if name.startswith(k):
            return ORIENT_NOTE[k]
    return ""


# ═══════════════════════════════════════════════════════════════════════
#  checks
# ═══════════════════════════════════════════════════════════════════════

def vol(wp):
    try:
        return sum(s.Volume() for s in wp.solids().vals())
    except Exception:
        return 0.0


def overlap(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or
            bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin):
        return 0.0
    try:
        return vol(a.intersect(b))
    except Exception:
        return -1.0


def union_all(wps):
    u = wps[0]
    for w in wps[1:]:
        u = u.union(w)
    return u


def rotate_group(wps, deg, cx, cy):
    return [w.rotate((cx, cy, 0), (cx, cy, 1), deg) for w in wps]


def main():
    t0 = time.time()
    os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "render"), exist_ok=True)

    print("building parts ...", flush=True)
    printed = PT.all_parts()
    extra = others()
    print("  %d printed parts, %d other parts (%.0f s)"
          % (len(printed), len(extra), time.time() - t0), flush=True)

    print("\n1-2. Print bed and solids")
    import trimesh
    table = []
    usable = P.BED[0] - 2 * P.BED_MARGIN
    for name, _, colour, wp in printed:
        o, spin = orient(name, wp)
        bb = o.val().BoundingBox()
        fits = bb.xlen <= usable and bb.ylen <= usable and bb.zlen <= P.BED[2] - 5
        path = os.path.join(OUT, "stl", name + ".stl")
        cq.exporters.export(o, path, tolerance=0.03, angularTolerance=0.08)
        cq.exporters.export(wp, os.path.join(OUT, "render", name + ".stl"),
                            tolerance=0.08, angularTolerance=0.2)
        mesh = trimesh.load(path)
        v_cm3 = vol(wp) / 1000.0
        grams = v_cm3 * 1.24 * 0.65             # PLA, walls + 25 % infill
        table.append(dict(name=name, colour=colour, x=round(bb.xlen, 1),
                          y=round(bb.ylen, 1), z=round(bb.zlen, 1),
                          spin=spin, volume_cm3=round(v_cm3, 1),
                          grams=round(grams), orientation=note_for(name),
                          watertight=bool(mesh.is_watertight)))
        check("%-22s fits the bed" % name, fits,
              "%.0f x %.0f x %.0f mm%s" % (bb.xlen, bb.ylen, bb.zlen,
                                           ", turned %d deg" % spin
                                           if spin else ""))
        check("%-22s is one closed solid" % name,
              mesh.is_watertight and len(wp.solids().vals()) == 1 and
              wp.val().isValid(), "%.1f cm3" % v_cm3)
    for name, kind, colour, wp in extra:
        cq.exporters.export(wp, os.path.join(OUT, "render", name + ".stl"),
                            tolerance=0.1, angularTolerance=0.3)

    print("\n3. Nothing overlaps (all %d parts assembled)" % (len(printed) +
                                                            len(extra)))
    allp = [(n, w) for n, _, _, w in printed] + [(n, w) for n, _, _, w in extra]
    bad = []
    for i in range(len(allp)):
        for j in range(i + 1, len(allp)):
            v = overlap(allp[i][1], allp[j][1])
            if v > 1.0 or v < 0:
                bad.append("%s / %s: %.1f mm3" % (allp[i][0], allp[j][0], v))
    check("no two parts occupy the same space", not bad, "; ".join(bad[:12]))
    for b in bad:
        print("        " + b)

    rotor = [w for n, _, _, w in printed if n.startswith("rotor_")]
    shutter = [w for n, _, _, w in printed
               if n in ("gear_ring", "shutter_half_A", "shutter_half_B",
                        "shutter_splice")]
    moving = set(n for n, _, _, _ in printed
                 if n.startswith("rotor_") or n in (
                     "gear_ring", "shutter_half_A", "shutter_half_B",
                     "shutter_splice", "servo_pinion"))
    moving |= {"magnet"}
    static = [(n, w) for n, w in allp if n not in moving]

    if not QUICK:
        print("\n4. The rotor turns a full compartment")
        hits = []
        for deg in [7.5 * i for i in range(1, 8)]:
            g = rotate_group(rotor, deg, PT.AX, PT.AY)
            for n, w in static:
                for r in g:
                    v = overlap(r, w)
                    if v > 0.5:
                        hits.append("%.1f deg vs %s: %.1f mm3" % (deg, n, v))
        check("rotor clears everything from 0 to 60 deg", not hits,
              "; ".join(hits[:6]))

        print("\n5. The shutter swings open")
        hits = []
        open_deg = math.degrees(C.SHUTTER_OPEN)
        for deg in [open_deg * i / 8.0 for i in range(1, 9)]:
            g = rotate_group(shutter, deg, PT.AX, PT.AY)
            for n, w in static:
                for r in g:
                    v = overlap(r, w)
                    if v > 0.5:
                        hits.append("%.1f deg vs %s: %.1f mm3" % (deg, n, v))
        check("shutter clears everything from closed to %.0f deg open"
              % open_deg, not hits, "; ".join(hits[:6]))

    print("\n6. The gears mesh")
    ring = [w for n, _, _, w in printed if n == "gear_ring"][0]
    pin = [w for n, _, _, w in printed if n == "servo_pinion"][0]
    ratio = C.RING_TEETH / float(C.PINION_TEETH)
    sx, sy = PT.SERVO_AXIS
    clash = []
    for deg in (0.0, 1.8, 3.6, 5.4, 7.2, 20.0, 41.0, 62.0):
        r = ring.rotate((PT.AX, PT.AY, 0), (PT.AX, PT.AY, 1), deg)
        p = pin.rotate((sx, sy, 0), (sx, sy, 1), -deg * ratio)
        v = overlap(r, p)
        if v > 0.05:
            clash.append("%.1f deg: %.2f mm3" % (deg, v))
    check("pinion and ring turn together without clashing", not clash,
          "; ".join(clash))
    cd = math.hypot(sx - PT.AX, sy - PT.AY)
    check("centre distance is exactly the pitch radii summed",
          abs(cd - PT.MOD * (C.RING_TEETH + C.PINION_TEETH) / 2.0) < 1e-6,
          "%.2f mm" % cd)
    check("servo turn for a full shutter opening is within its range",
          math.degrees(C.SHUTTER_OPEN) * ratio < 170,
          "%.0f deg of servo for %.0f deg of shutter"
          % (math.degrees(C.SHUTTER_OPEN) * ratio,
             math.degrees(C.SHUTTER_OPEN)))

    print("\n7. A %.0f x %.0f x %.0f mm strip goes through"
          % tuple(v * 1000 for v in C.STRIP_MAX))
    L, W, T = (v * 1000 for v in C.STRIP_MAX)
    fun = [w for n, _, _, w in printed if n == "funnel"][0]
    z0 = PT.F_NECK + 0.5
    strip = PT.box(PT.FX - L / 2, PT.FX + L / 2, PT.FY - W / 2, PT.FY + W / 2,
                   z0, z0 + T)
    check("it passes the funnel's slot outlet lying flat",
          overlap(strip, fun) < 0.01)
    for tilt in (-2.0, 2.0):
        s2 = strip.rotate((PT.FX, PT.FY, 0), (PT.FX, PT.FY, 1), tilt)
        check("...even turned %+.0f deg" % tilt, overlap(s2, fun) < 0.01)
    tl, tw, tt = P.TYPICAL_STRIP
    typ = PT.box(PT.FX - tl / 2, PT.FX + tl / 2, PT.FY - tw / 2, PT.FY + tw / 2,
                 z0, z0 + tt)
    worst_ok = 0
    for tilt in range(0, 46, 1):
        s2 = typ.rotate((PT.FX, PT.FY, 0), (PT.FX, PT.FY, 1), tilt)
        if overlap(s2, fun) > 0.01:
            break
        worst_ok = tilt
    check("a typical %.0f x %.0f strip passes turned up to 10 deg"
          % (tl, tw), worst_ok >= 10, "passes up to %d deg" % worst_ok)
    on_plate = strip.translate((0, 0, PT.PLATE_TOP + 0.1 - z0))
    rotor_at_0 = union_all(rotor)
    check("it lies in compartment C1 without touching the rotor",
          overlap(on_plate, rotor_at_0) < 0.01)
    # pushed against a divider at the discharge station: how much hangs over
    # the hole?
    h = math.degrees(C.HOLE_HALF_ANGLE)
    hole = PT.sector(C.HOLE_R_IN * 1000, C.HOLE_R_OUT * 1000, -h, h,
                     PT.PLATE_BOT, PT.PLATE_TOP + 20)
    worst = 1.0
    for shift in (0.0, 1.0, -1.0):
        # strip at the discharge station, shifted sideways until it touches a
        # divider (the dividers there are at +-30 deg)
        cx = PT.AX + C.PITCH_R * 1000
        s3 = PT.box(cx - L / 2, cx + L / 2, -W / 2, W / 2, PT.PLATE_TOP,
                    PT.PLATE_TOP + T)
        if shift:
            # largest lateral offset that still clears the divider at r_in
            r_in = C.PITCH_R * 1000 - L / 2
            room = (r_in * math.tan(math.radians(30))
                    - PT.DIV_T / 2.0 / math.cos(math.radians(30)) - W / 2)
            s3 = s3.translate((0, shift * room, 0))
        frac = overlap(s3, hole) / (L * W * T)
        worst = min(worst, frac)
    check("at the hole, at least 2/3 of the strip is over the opening "
          "(it tips and falls)", worst > 0.66, "worst case %.0f %%"
          % (worst * 100))
    hole_w = 2 * C.HOLE_R_OUT * math.sin(C.HOLE_HALF_ANGLE) * 1000
    check("the chute is wider than the hole", 2 * PT.CH_HALF >= hole_w,
          "%.0f mm vs %.0f mm" % (2 * PT.CH_HALF, hole_w))

    print("\n8. The homing sensor sees the magnet")
    mag = [w for n, _, _, w in extra if n == "magnet"][0].val().BoundingBox()
    sen = [w for n, _, _, w in extra if n == "hall_a3144"][0].val().BoundingBox()
    off = math.hypot((mag.xmin + mag.xmax - sen.xmin - sen.xmax) / 2.0,
                     (mag.ymin + mag.ymax - sen.ymin - sen.ymax) / 2.0)
    gap = mag.zmin - sen.zmax
    # on-axis field of a disc magnet (N35, Br 1.2 T) at the Hall element,
    # which sits ~0.5 mm under the sensor's face
    R, Lm, z = P.MAGNET["d"] / 2.0, P.MAGNET["h"], gap + 0.5
    tesla = 0.6 * ((z + Lm) / math.hypot(R, z + Lm) - z / math.hypot(R, z))
    check("with C1 under the funnel the A3144 is right under the magnet",
          off < 0.5 and 0.5 <= gap <= 3.0,
          "%.1f mm off centre, %.1f mm gap" % (off, gap))
    check("...close enough to switch (A3144 needs 35 mT at most)",
          tesla > 0.07, "about %.0f mT" % (tesla * 1000))

    # ── write the tables ──────────────────────────────────────────────
    stamp = C.geometry_stamp()
    with open(os.path.join(OUT, "parts.json"), "w") as fh:
        json.dump(dict(stamp=stamp, printed=table,
                       others=[dict(name=n, kind=k) for n, k, _, _ in extra]),
                  fh, indent=1)
    with open(os.path.join(OUT, "render", "STAMP"), "w") as fh:
        fh.write(stamp + "\n")
    print("\nwriting the assembly STEP ...", flush=True)
    asm = cq.Assembly(name="R2_carousel")
    colours = dict(white=(0.95, 0.95, 0.95), grey=(0.6, 0.62, 0.66),
                   black=(0.15, 0.15, 0.17), orange=(0.95, 0.45, 0.1),
                   wood=(0.76, 0.6, 0.42), plate=(0.85, 0.85, 0.8),
                   metal=(0.7, 0.7, 0.72), servo=(0.1, 0.2, 0.6))
    rim_rgb = [tuple(c) for c in C.COMPARTMENT_COLOURS]
    for name, _, colour, wp in printed:
        rgb = colours.get(colour)
        if name.startswith("rotor_rim_C"):
            rgb = rim_rgb[int(name[-1]) - 1]
        asm.add(wp, name=name, color=cq.Color(*(rgb or (0.6, 0.6, 0.6))))
    for name, _, colour, wp in extra:
        asm.add(wp, name=name, color=cq.Color(*colours.get(colour,
                                                           (0.6, 0.6, 0.6))))
    asm.save(os.path.join(OUT, "R2_assembly.step"))

    bad = [r for r in _report if not r[1]]
    lines = ["%s  %s%s" % ("PASS" if ok else "FAIL", n,
                            ("   [" + d + "]") if d else "")
             for n, ok, d in _report]
    lines.append("")
    lines.append("RESULT: %s (%d/%d checks)" % ("PASS" if not bad else "FAIL",
                                               len(_report) - len(bad),
                                               len(_report)))
    with open(os.path.join(OUT, "report.txt"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n" + lines[-1])
    print("done in %.0f s" % (time.time() - t0))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
