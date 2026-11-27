#!/usr/bin/env python3
"""
templates.py -- cutting and drilling templates for R2's three boards.
=====================================================================

    python3 tools/r2_print/templates.py

Writes tools/r2_print/out/wood/:

    R2_base_plate.dxf      1:1, mm -- for a laser cutter / CNC / CAD
    R2_floor_board.dxf
    R2_chute_board.dxf
    R2_wood_templates.pdf  the same three boards at ACTUAL SIZE, tiled over
                           A4 pages: print at 100 %, tape the pages together
                           on the + marks, glue onto the board, cut and drill
                           through the paper

Every hole comes from the same numbers the printed parts are built from
(carousel_config.py, print_config.py, parts.py), so the holes line up with
the parts that bolt to them.

LAYERS (DXF) / line styles (PDF)
    CUT     red      saw along this line
    DRILL   blue     drill through (size written beside it)
    CSK     blue --  countersink on THIS face
    PILOT   magenta  pilot hole for a screw coming from BELOW: 2 mm, 4 mm
                     deep, do not go through
    MARK    green -- reference only (legs, rotor, rails, where parts sit)
    TEXT    black
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parts as PT                      # noqa: E402
import print_config as P                # noqa: E402
from parts import C                     # noqa: E402

OUT = os.path.join(HERE, "out", "wood")

LAYERS = {   # name: (DXF colour index, PDF rgb, dash, line width mm)
    "CUT": (1, (0.85, 0.05, 0.05), None, 0.45),
    "DRILL": (5, (0.05, 0.2, 0.85), None, 0.3),
    "CSK": (5, (0.05, 0.2, 0.85), (2.0, 1.2), 0.2),
    "PILOT": (6, (0.75, 0.0, 0.65), None, 0.3),
    "MARK": (3, (0.1, 0.55, 0.15), (3.0, 2.0), 0.2),
    "TEXT": (7, (0.0, 0.0, 0.0), None, 0.2),
}


# ═══════════════════════════════════════════════════════════════════════
#  entity helpers (all mm, board-local, Y up as seen from ABOVE)
# ═══════════════════════════════════════════════════════════════════════

def circle(c, r, layer):
    return dict(t="circle", c=tuple(c), r=r, layer=layer)


def arc(c, r, a0, a1, layer):
    return dict(t="arc", c=tuple(c), r=r, a0=a0, a1=a1, layer=layer)


def line(p0, p1, layer):
    return dict(t="line", p0=tuple(p0), p1=tuple(p1), layer=layer)


def poly(pts, layer, closed=True):
    return dict(t="poly", pts=[tuple(p) for p in pts], closed=closed,
                layer=layer)


def text(p, s, h=4.0, layer="TEXT", align="l", rot=0.0):
    return dict(t="text", p=tuple(p), s=s, h=h, layer=layer, align=align,
                rot=rot)


def rect(x0, y0, x1, y1, layer):
    return poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], layer)


def hole(c, d, layer="DRILL", label=None, label_dx=None, csk=None):
    """A hole with a centre cross (for the centre punch) and a label."""
    r = d / 2.0
    k = max(2.5, r + 1.5)
    out = [circle(c, r, layer),
           line((c[0] - k, c[1]), (c[0] + k, c[1]), layer),
           line((c[0], c[1] - k), (c[0], c[1] + k), layer)]
    if csk:
        out.append(circle(c, csk / 2.0, "CSK"))
    if label:
        dx = label_dx if label_dx is not None else k + 1.5
        out.append(text((c[0] + dx, c[1] - 1.4), label, 3.0, "TEXT",
                        "r" if dx < 0 else "l"))
    return out


def polar(r, a_deg, c=(0.0, 0.0)):
    a = math.radians(a_deg)
    return (c[0] + r * math.cos(a), c[1] + r * math.sin(a))


def arrow(p0, p1, layer="TEXT", head=6.0):
    a = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    l1 = (p1[0] - head * math.cos(a - 0.4), p1[1] - head * math.sin(a - 0.4))
    l2 = (p1[0] - head * math.cos(a + 0.4), p1[1] - head * math.sin(a + 0.4))
    return [line(p0, p1, layer), line(p1, l1, layer), line(p1, l2, layer)]


# ═══════════════════════════════════════════════════════════════════════
#  the three boards
# ═══════════════════════════════════════════════════════════════════════

def base_plate():
    """Seen from ABOVE (the face strips slide on). Origin: the rotor axis.
    +X points to the FRONT (discharge hole, chute, R3)."""
    R = C.PLATE_R * 1000
    r0, r1 = C.HOLE_R_IN * 1000, C.HOLE_R_OUT * 1000
    h = math.degrees(C.HOLE_HALF_ANGLE)
    e = [circle((0, 0), R, "CUT"),
         arc((0, 0), r1, -h, h, "CUT"), arc((0, 0), r0, -h, h, "CUT"),
         line(polar(r0, h), polar(r1, h), "CUT"),
         line(polar(r0, -h), polar(r1, -h), "CUT")]
    # jigsaw start / turning holes, tangent to the hole's edges, inside it
    for rr, sgn_r in ((r1, -1), (r0, +1)):
        rc = rr + sgn_r * 4.0
        for s in (-1, 1):
            a = s * (h - math.degrees(math.asin(4.0 / rc)))
            e.append(circle(polar(rc, a), 4.0, "MARK"))
    e.append(text(polar((r0 + r1) / 2, 0.0), "DISCHARGE HOLE", 4.5, align="c"))
    e.append(text((polar((r0 + r1) / 2, 0.0)[0], -7.0),
                  "cut out  (drill the 4 dashed 8 mm", 3.0, align="c"))
    e.append(text((polar((r0 + r1) / 2, 0.0)[0], -12.0),
                  "holes first to turn the jigsaw)", 3.0, align="c"))
    # centre: shaft clearance
    e += hole((0, 0), 10.0, label="10 thru", label_dx=-8.0)
    # plate bolts into the motor boss: M4 countersunk from the top
    for a in PT.M4_ANGLES:
        e += hole(polar(PT.M4_BOLT_R, a), P.M4_CLEAR, csk=P.M4_CSK_D)
    e.append(text((-34.0, 22.0), "3 x 4.5 thru,", 3.0))
    e.append(text((-34.0, 18.0), "countersink 8.4 on top (M4)", 3.0))
    # homing sensor: drilled through, under the C1 magnet
    hx, hy = polar(PT.HALL_R, PT.FILL_DEG)
    e += hole((hx, hy), P.HALL_HOLE_D, label="6.5 thru (hall sensor)",
              label_dx=6.0)
    # pilots for screws coming up from below
    pil = []
    for d in (45, -45, 135, -135):
        a = math.radians(d)
        for t in (-7.0, 7.0):
            pil.append((PT.SCREW_R * math.cos(a) - t * math.sin(a),
                        PT.SCREW_R * math.sin(a) + t * math.cos(a)))
    for t in (-9.5, 9.5):
        pil.append((hx, hy + t))
    for p in pil:
        e += hole(p, 2.0, "PILOT")
    for d in (45, -45, 135, -135):
        lx, ly = polar(R - 16.0, d)
        e.append(text((lx, ly), "collar", 3.0, align="c"))
        e += arrow(polar(R - 10.0, d), polar(R + 12.0, d), "MARK", 4.0)
        e.append(text(polar(R + 16.0, d), "leg", 3.5, align="c"))
    # reference marks
    e.append(circle((0, 0), C.RIM_R * 1000, "MARK"))
    e.append(text(polar(C.RIM_R * 1000 - 8, 112.0), "rotor rim", 3.0,
                  align="c"))
    fx = -C.PITCH_R * 1000
    e.append(circle((fx, 0), 8.0, "MARK"))
    e += [line((fx - 12, 0), (fx + 12, 0), "MARK"),
          line((fx, -12), (fx, 12), "MARK")]
    e.append(text((fx, 16.0), "funnel axis (C1 home)", 3.5, align="c"))
    e += arrow((60.0, 120.0), (130.0, 120.0), "TEXT", 6.0)
    e.append(text((95.0, 126.0), "FRONT: chute, R3", 4.0, align="c"))
    e.append(text((-150.0, -60.0), "BASE PLATE  -  seen from ABOVE", 5.0))
    e.append(text((-150.0, -67.0), "6 mm MDF or plywood, %.0f mm across"
                  % (2 * R), 3.5))
    e.append(text((-150.0, -73.0), "magenta = pilot from BELOW, 4 mm deep",
                  3.0))
    return e


def floor_board():
    """Seen from ABOVE. Same X/Y as the plate: origin on the rotor axis."""
    fb = PT.FLOOR_BOARD
    ax = PT.AX
    x0, x1 = fb["x0"] - ax, fb["x1"] - ax
    y = fb["y"] / 2.0
    e = [rect(x0, -y, x1, y, "CUT")]
    feet = [(PT.LEG_CENTRES[d][0] - ax, PT.LEG_CENTRES[d][1])
            for d in (45, -45, 135, -135)]
    feet.append((PT.POST_XY[0] - ax, PT.POST_XY[1]))
    for i, (fx, fy) in enumerate(feet):
        e.append(rect(fx - 26, fy - 26, fx + 26, fy + 26, "MARK"))
        e.append(rect(fx - P.LEG / 2, fy - P.LEG / 2, fx + P.LEG / 2,
                      fy + P.LEG / 2, "MARK"))
        for sx in (-1, 1):
            for sy in (-1, 1):
                e += hole((fx + sx * 21.5, fy + sy * 21.5), 2.0, "PILOT")
        e.append(text((fx, fy - 2.0), "chute post" if i == 4 else "leg",
                      3.5, align="c"))
    e.append(circle((0, 0), C.PLATE_R * 1000, "MARK"))
    e += [line((-15, 0), (15, 0), "MARK"), line((0, -15), (0, 15), "MARK")]
    e.append(text((0, 18.0), "rotor axis (plate above)", 3.5, align="c"))
    e += arrow((x1 - 100, 0.0), (x1 - 20, 0.0), "TEXT", 6.0)
    e.append(text((x1 - 60, 6.0), "FRONT: chute, R3", 4.0, align="c"))
    e.append(text((x0 + 20, 70.0), "FLOOR BOARD  -  seen from ABOVE", 5.0))
    e.append(text((x0 + 20, 63.0), "%.0f x %.0f mm, 12 mm plywood"
                  % (x1 - x0, 2 * y), 3.5))
    e.append(text((x0 + 20, 57.0), "magenta: 2 mm pilots for the feet's "
                  "screws (3.5 x 12 mm)", 3.0))
    return e


def chute_board():
    """The 3 mm board, seen from ABOVE (the face strips slide on). X runs
    down the slope from the back end (under the hole) to the lip."""
    L = PT.CH_LEN + PT.CH_BACK
    w = P.CHUTE_BOARD_W / 2.0
    e = [rect(0, -w, L, w, "CUT")]
    rail_w = PT.CH_HALF + P.RAIL_W / 2.0
    for i in range(PT.RAIL_SEGMENTS):
        s0, s1 = PT.rail_bounds(i)
        for side in (-1, 1):
            e.append(rect(s0 + PT.CH_BACK, side * PT.CH_HALF,
                          s1 + PT.CH_BACK, side * (PT.CH_HALF + P.RAIL_W),
                          "MARK"))
            for s in (s0 + 22.0, s1 - 22.0):
                e += hole((s + PT.CH_BACK, side * rail_w), P.M3_CLEAR)
        e.append(text(((s0 + s1) / 2 + PT.CH_BACK, w - 14.0),
                      "rail %dL" % (i + 1), 3.0, align="c"))
        e.append(text(((s0 + s1) / 2 + PT.CH_BACK, -w + 11.0),
                      "rail %dR" % (i + 1), 3.0, align="c"))
    e.append(rect(0, -PT.CH_HALF, PT.CH_BACK, PT.CH_HALF, "MARK"))
    e.append(text((PT.CH_BACK + 3.0, 50.0), "back wall (glued)", 3.0))
    # where the hangers and the post saddle meet it
    sh, _ = PT._chute_sh_at(*PT.HANGER_PAD)
    e.append(line((sh + PT.CH_BACK, -w - 6), (sh + PT.CH_BACK, w + 6),
                  "MARK"))
    e.append(text((sh + PT.CH_BACK, w + 9), "front legs / hangers", 3.0,
                  align="c"))
    sp = (PT.POST_XY[0] - PT.CH_O[0]) / math.cos(PT.SLOPE)
    e.append(rect(sp + PT.CH_BACK - 15 / math.cos(PT.SLOPE), -27,
                  sp + PT.CH_BACK + 15 / math.cos(PT.SLOPE), 27, "MARK"))
    e.append(text((sp + PT.CH_BACK + 22, -3.0), "post saddle (below)", 3.0))
    e.append(text((L / 2, 18.0), "CHUTE BOARD  -  seen from ABOVE", 5.0,
                  align="c"))
    e.append(text((L / 2, 10.0), "%.0f x %.0f mm, 3 mm hardboard / MDF / "
                  "acrylic" % (L, 2 * w), 3.5, align="c"))
    e.append(text((L / 2, 3.0), "12 x 3.4 mm thru for the rail screws "
                  "(M3 x 12 from below)", 3.0, align="c"))
    e += arrow((L / 2 - 50, -20.0), (L / 2 + 50, -20.0), "TEXT", 6.0)
    e.append(text((L / 2, -29.0), "DOWNHILL: lip over R3's box", 3.5,
                  align="c"))
    e.append(text((6.0, -w + 22), "TOP END", 3.5))
    e.append(text((6.0, -w + 16), "(under the hole)", 3.0))
    return e


BOARDS = [
    ("base_plate", "Base plate", base_plate),
    ("floor_board", "Floor board", floor_board),
    ("chute_board", "Chute board", chute_board),
]


# ═══════════════════════════════════════════════════════════════════════
#  DXF
# ═══════════════════════════════════════════════════════════════════════

def write_dxf(path, ents):
    import ezdxf
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 4                     # millimetres
    for name, (aci, _, dash, _) in LAYERS.items():
        doc.layers.add(name, color=aci,
                       linetype="DASHED" if dash else "CONTINUOUS")
    msp = doc.modelspace()
    for e in ents:
        a = {"layer": e["layer"]}
        if e["t"] == "circle":
            msp.add_circle(e["c"], e["r"], dxfattribs=a)
        elif e["t"] == "arc":
            msp.add_arc(e["c"], e["r"], e["a0"], e["a1"], dxfattribs=a)
        elif e["t"] == "line":
            msp.add_line(e["p0"], e["p1"], dxfattribs=a)
        elif e["t"] == "poly":
            msp.add_lwpolyline(e["pts"], close=e["closed"], dxfattribs=a)
        elif e["t"] == "text":
            t = msp.add_text(e["s"], height=e["h"], dxfattribs=a)
            align = {"l": "BOTTOM_LEFT", "c": "BOTTOM_CENTER",
                     "r": "BOTTOM_RIGHT"}[e["align"]]
            from ezdxf.enums import TextEntityAlignment
            t.set_placement(e["p"], align=getattr(TextEntityAlignment, align))
    doc.saveas(path)


# ═══════════════════════════════════════════════════════════════════════
#  PDF: actual size, tiled over A4
# ═══════════════════════════════════════════════════════════════════════

MM = 72.0 / 25.4
PAGE_W, PAGE_H = 210.0, 297.0
MARGIN = 10.0
OVERLAP = 10.0
TILE_W, TILE_H = PAGE_W - 2 * MARGIN, PAGE_H - 2 * MARGIN    # 190 x 277


def bbox(ents):
    xs, ys = [], []
    for e in ents:
        if e["t"] in ("circle", "arc"):
            xs += [e["c"][0] - e["r"], e["c"][0] + e["r"]]
            ys += [e["c"][1] - e["r"], e["c"][1] + e["r"]]
        elif e["t"] == "line":
            xs += [e["p0"][0], e["p1"][0]]
            ys += [e["p0"][1], e["p1"][1]]
        elif e["t"] == "poly":
            xs += [p[0] for p in e["pts"]]
            ys += [p[1] for p in e["pts"]]
        elif e["t"] == "text":
            xs.append(e["p"][0])
            ys.append(e["p"][1])
    return min(xs), min(ys), max(xs), max(ys)


def draw(c, ents, s=1.0):
    """Draw entities on a reportlab canvas; 1 mm -> s mm."""
    from reportlab.lib.colors import Color
    for e in ents:
        _, rgb, dash, lw = LAYERS[e["layer"]]
        c.setStrokeColor(Color(*rgb))
        c.setFillColor(Color(*rgb))
        c.setLineWidth(max(0.1, lw * (s if s < 1 else 1)) * MM)
        c.setDash([v * MM for v in dash] if dash else [])
        k = s * MM
        if e["t"] == "circle":
            c.circle(e["c"][0] * k, e["c"][1] * k, e["r"] * k, stroke=1,
                     fill=0)
        elif e["t"] == "arc":
            r = e["r"] * k
            x, y = e["c"][0] * k, e["c"][1] * k
            extent = (e["a1"] - e["a0"]) % 360.0 or 360.0
            p = c.beginPath()
            p.arc(x - r, y - r, x + r, y + r, startAng=e["a0"],
                  extent=extent)
            c.drawPath(p, stroke=1, fill=0)
        elif e["t"] == "line":
            c.line(e["p0"][0] * k, e["p0"][1] * k, e["p1"][0] * k,
                   e["p1"][1] * k)
        elif e["t"] == "poly":
            p = c.beginPath()
            p.moveTo(e["pts"][0][0] * k, e["pts"][0][1] * k)
            for q in e["pts"][1:]:
                p.lineTo(q[0] * k, q[1] * k)
            if e["closed"]:
                p.close()
            c.drawPath(p, stroke=1, fill=0)
        elif e["t"] == "text":
            if s < 0.45 and e["h"] < 4.5:
                continue                   # unreadable on the overview
            c.setFont("Helvetica", e["h"] * 1.25 * k)
            x, y = e["p"][0] * k, e["p"][1] * k
            {"l": c.drawString, "c": c.drawCentredString,
             "r": c.drawRightString}[e["align"]](x, y, e["s"])
    c.setDash([])


def tiles_for(ents):
    x0, y0, x1, y1 = bbox(ents)
    x0, y0, x1, y1 = x0 - 6, y0 - 6, x1 + 6, y1 + 6
    step_x, step_y = TILE_W - OVERLAP, TILE_H - OVERLAP
    nx = max(1, math.ceil((x1 - x0 - OVERLAP) / step_x))
    ny = max(1, math.ceil((y1 - y0 - OVERLAP) / step_y))
    # slide the tile grid (within its slack) so that no hole sits on a seam:
    # a hole on a taped seam is a hole drilled off by however badly the
    # pages were lined up
    holes = [e["c"] for e in ents
             if e["t"] == "circle" and e["layer"] in ("DRILL", "PILOT")]
    slack_x = nx * step_x + OVERLAP - (x1 - x0)
    slack_y = ny * step_y + OVERLAP - (y1 - y0)

    def seam_dist(v, g, step, n):
        if n < 2:
            return 1e9
        return min(abs(v - (g + k * step + OVERLAP / 2.0))
                   for k in range(1, n))
    best = None
    for i in range(21):
        gx = x0 - slack_x * i / 20.0
        for j in range(21):
            gy = y0 - slack_y * j / 20.0
            score = min([seam_dist(hx, gx, step_x, nx) for hx, _ in holes] +
                        [seam_dist(hy, gy, step_y, ny) for _, hy in holes] +
                        [1e9])
            # ties: prefer the centred grid
            key = (round(score, 1), -abs(i - 10) - abs(j - 10))
            if best is None or key > best[0]:
                best = (key, gx, gy)
    _, gx, gy = best
    out = []
    for j in range(ny - 1, -1, -1):              # rows from the top: A, B...
        for i in range(nx):
            out.append(("%s%d" % (chr(ord("A") + (ny - 1 - j)), i + 1),
                        gx + i * step_x, gy + j * step_y))
    return out, (nx, ny), (gx, gy, step_x, step_y)


def cross(c, x, y, k=4.0):
    c.line((x - k) * MM, y * MM, (x + k) * MM, y * MM)
    c.line(x * MM, (y - k) * MM, x * MM, (y + k) * MM)


def overview_page(c, title, ents, tiles, grid, info):
    from reportlab.lib.colors import Color, black
    nx, ny = grid[0], grid[1]
    gx, gy, sx, sy = grid[2]
    x0, y0 = gx, gy
    w_all = nx * sx + OVERLAP
    h_all = ny * sy + OVERLAP
    scale = min(170.0 / w_all, 150.0 / h_all)
    c.setFont("Helvetica-Bold", 16)
    c.drawString(MARGIN * MM, (PAGE_H - 22) * MM, "R2 carousel - " + title)
    c.setFont("Helvetica", 9.5)
    yy = PAGE_H - 30
    for line_ in info:
        c.drawString(MARGIN * MM, yy * MM, line_)
        yy -= 5
    c.saveState()
    ox = (PAGE_W - w_all * scale) / 2.0
    oy = 22.0
    c.translate(ox * MM, oy * MM)
    c.saveState()
    c.translate(-x0 * scale * MM, -y0 * scale * MM)
    draw(c, ents, scale)
    c.restoreState()
    c.setStrokeColor(Color(0.55, 0.55, 0.55))
    c.setDash([2 * MM, 1.5 * MM])
    c.setLineWidth(0.3)
    for name, tx, ty in tiles:
        c.rect((tx - x0) * scale * MM, (ty - y0) * scale * MM,
               TILE_W * scale * MM, TILE_H * scale * MM)
        c.setFillColor(Color(0.45, 0.45, 0.45))
        c.setFont("Helvetica-Bold", 11)
        c.drawCentredString((tx - x0 + TILE_W / 2) * scale * MM,
                            (ty - y0 + TILE_H / 2) * scale * MM, name)
    c.restoreState()
    c.setDash([])
    c.setFillColor(black)
    c.setFont("Helvetica", 8)
    c.drawString(MARGIN * MM, 12 * MM, "Overview (not to scale). Grey boxes "
                 "= the A4 pages that follow; they overlap by 10 mm.")


def tile_page(c, title, ents, name, tx, ty, n_of, grid_xy):
    from reportlab.lib.colors import Color, black
    c.saveState()
    p = c.beginPath()
    p.rect(MARGIN * MM, MARGIN * MM, TILE_W * MM, TILE_H * MM)
    c.clipPath(p, stroke=0, fill=0)
    c.translate((MARGIN - tx) * MM, (MARGIN - ty) * MM)
    # alignment crosses on a 50 mm grid: the same ones appear on every page
    # that covers that spot, so overlapping pages line up on them
    c.setStrokeColor(Color(0.35, 0.35, 0.35))
    c.setLineWidth(0.25)
    gx0 = math.floor(tx / 50.0) * 50.0
    gy0 = math.floor(ty / 50.0) * 50.0
    xg = gx0
    while xg <= tx + TILE_W:
        yg = gy0
        while yg <= ty + TILE_H:
            cross(c, xg, yg, 3.0)
            yg += 50.0
        xg += 50.0
    draw(c, ents, 1.0)
    c.restoreState()
    # page frame and labels (outside the drawing)
    c.setStrokeColor(Color(0.6, 0.6, 0.6))
    c.setLineWidth(0.3)
    c.setDash([1.5 * MM, 1.5 * MM])
    c.rect(MARGIN * MM, MARGIN * MM, TILE_W * MM, TILE_H * MM)
    c.setDash([])
    c.setFillColor(black)
    c.setFont("Helvetica-Bold", 10)
    c.drawString(MARGIN * MM, (PAGE_H - 7) * MM,
                 "R2 %s  -  page %s  (%d of %d)" % (title, name, n_of[0],
                                                    n_of[1]))
    c.setFont("Helvetica", 7.5)
    c.drawRightString((PAGE_W - MARGIN) * MM, (PAGE_H - 7) * MM,
                      "PRINT AT 100 %% / ACTUAL SIZE.  Overlap pages 10 mm, "
                      "match the + marks.")
    # 50 mm check bar in the bottom margin
    c.setLineWidth(0.6)
    y = 5.0
    c.line(MARGIN * MM, y * MM, (MARGIN + 50) * MM, y * MM)
    for xb in (MARGIN, MARGIN + 50):
        c.line(xb * MM, (y - 1.5) * MM, xb * MM, (y + 1.5) * MM)
    c.drawString((MARGIN + 53) * MM, (y - 1) * MM,
                 "this bar must measure 50 mm")
    c.drawRightString((PAGE_W - MARGIN) * MM, (y - 1) * MM,
                      "rows A, B... top to bottom; columns 1, 2... left "
                      "to right")


def write_pdf(path, boards):
    from reportlab.pdfgen import canvas
    c = canvas.Canvas(path, pagesize=(PAGE_W * MM, PAGE_H * MM))
    c.setTitle("R2 carousel - wood templates (actual size)")
    c.setAuthor("R2 carousel build pack")
    for key, title, ents, info in boards:
        tiles, (nx, ny), g = tiles_for(ents)
        overview_page(c, title, ents, tiles, (nx, ny, g), info)
        c.showPage()
        for k, (name, tx, ty) in enumerate(tiles):
            tile_page(c, title, ents, name, tx, ty, (k + 1, len(tiles)), g)
            c.showPage()
    c.save()


INFO = {
    "base_plate": [
        "Material: 6 mm MDF or plywood (smooth face up: strips slide on it).",
        "1. Print the pages at 100 % (\"Actual size\", no \"fit to page\"). "
        "Check the 50 mm bar.",
        "2. Overlap the pages by their 10 mm border, matching the + marks, "
        "tape, glue on the board.",
        "3. Centre-punch every hole through the paper. Drill: 10 mm centre, "
        "3 x 4.5 mm (countersink",
        "    8.4 mm on top for M4 flat heads), 6.5 mm hall-sensor hole "
        "(use a backing board: it is near the edge).",
        "4. Drill the four 8 mm holes inside the discharge hole's corners, "
        "then jigsaw the hole and the disc.",
        "5. Magenta marks: 2 mm pilots from BELOW, 4 mm deep (collars and "
        "sensor holder screw up into them).",
        "Sand the hole's top edges lightly (a sharp edge catches strips).",
    ],
    "floor_board": [
        "Material: 12 mm plywood.",
        "Print at 100 %, tape on the + marks, glue on, cut the rectangle.",
        "Each foot: place the printed foot on its square, check it, then "
        "drill the four 2 mm pilots",
        "(magenta) and screw it down with 3.5 x 12 mm countersunk wood "
        "screws.",
        "The four legs go on the corner feet; the short post under the "
        "chute goes on the middle foot.",
    ],
    "chute_board": [
        "Material: 3 mm hardboard, MDF or acrylic, smooth face up.",
        "Print at 100 %, tape, glue on, cut the rectangle.",
        "Drill the twelve 3.4 mm holes. The rails screw on from BELOW with "
        "M3 x 12 (or #4 x 1/2\") screws.",
        "Glue the back wall at the TOP END between the rails. The board "
        "rests on the post saddle.",
        "Sand the lip (DOWNHILL end) smooth.",
    ],
}


def main():
    os.makedirs(OUT, exist_ok=True)
    boards = []
    for key, title, fn in BOARDS:
        ents = fn()
        write_dxf(os.path.join(OUT, "R2_%s.dxf" % key), ents)
        boards.append((key, title, ents, INFO[key]))
        x0, y0, x1, y1 = bbox(ents)
        print("  %-12s %3d entities, drawing %.0f x %.0f mm"
              % (key, len(ents), x1 - x0, y1 - y0))
    pdf = os.path.join(OUT, "R2_wood_templates.pdf")
    write_pdf(pdf, boards)
    print("wrote %s" % os.path.relpath(pdf, HERE))


if __name__ == "__main__":
    main()
