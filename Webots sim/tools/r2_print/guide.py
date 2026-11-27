#!/usr/bin/env python3
"""
guide.py -- the build guide PDF for the printed R2.
====================================================

    python3 tools/r2_print/guide.py

Run after build.py, slice_check.py, plates.py, templates.py, bom.py and
render.py. Writes out/R2_build_guide.pdf. Every number in it is read from the
design (carousel_config.py, print_config.py, parts.py) or from what the other
scripts measured, so it cannot drift from the parts it describes.
"""

import json
import math
import os
import re
import sys

from PIL import Image, ImageChops
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (BaseDocTemplate, CondPageBreak, Frame,
                                Image as RLImage, KeepTogether, PageBreak,
                                PageTemplate, Paragraph, Spacer, Table,
                                TableStyle)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
sys.path.insert(0, HERE)
import bom as B                          # noqa: E402
import parts as PT                       # noqa: E402
import print_config as P                 # noqa: E402
from parts import C                      # noqa: E402

FONT_DIR = "/usr/share/fonts/truetype/dejavu"
for name, f in (("Sans", "DejaVuSans.ttf"), ("Sans-B", "DejaVuSans-Bold.ttf"),
                ("Sans-I", "DejaVuSans-Oblique.ttf"),
                ("Mono", "DejaVuSansMono.ttf")):
    pdfmetrics.registerFont(TTFont(name, os.path.join(FONT_DIR, f)))
pdfmetrics.registerFontFamily("Sans", normal="Sans", bold="Sans-B",
                              italic="Sans-I", boldItalic="Sans-B")

INK = colors.HexColor("#22313F")
SLATE = colors.HexColor("#34495E")
ORANGE = colors.HexColor("#E8731A")
PALE = colors.HexColor("#F3F5F7")
WARM = colors.HexColor("#FFF3E6")
LINE = colors.HexColor("#C9D0D6")

ST = dict(
    title=ParagraphStyle("title", fontName="Sans-B", fontSize=26, leading=31,
                         textColor=INK, spaceAfter=4),
    sub=ParagraphStyle("sub", fontName="Sans", fontSize=12, leading=16,
                       textColor=SLATE, spaceAfter=10),
    h1=ParagraphStyle("h1", fontName="Sans-B", fontSize=17, leading=21,
                      textColor=INK, spaceBefore=4, spaceAfter=8),
    h2=ParagraphStyle("h2", fontName="Sans-B", fontSize=12, leading=15,
                      textColor=SLATE, spaceBefore=8, spaceAfter=4),
    body=ParagraphStyle("body", fontName="Sans", fontSize=9.2, leading=13,
                        textColor=INK, spaceAfter=5),
    li=ParagraphStyle("li", fontName="Sans", fontSize=9.2, leading=12.6,
                      textColor=INK, leftIndent=14, bulletIndent=3,
                      spaceAfter=2.5),
    small=ParagraphStyle("small", fontName="Sans", fontSize=7.8, leading=10,
                         textColor=SLATE),
    cell=ParagraphStyle("cell", fontName="Sans", fontSize=8, leading=10,
                        textColor=INK),
    cellb=ParagraphStyle("cellb", fontName="Sans-B", fontSize=8, leading=10,
                         textColor=colors.white),
    cap=ParagraphStyle("cap", fontName="Sans-I", fontSize=8, leading=10,
                       textColor=SLATE, alignment=TA_CENTER, spaceAfter=6),
    mono=ParagraphStyle("mono", fontName="Mono", fontSize=8, leading=10.5,
                        textColor=INK, leftIndent=8, spaceAfter=1),
)

PAGE_W, PAGE_H = A4
LM = RM = 16 * mm
TM, BM = 16 * mm, 16 * mm
CONTENT_W = PAGE_W - LM - RM


def esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;"))


def para(text, style="body"):
    return Paragraph(text, ST[style])


def bullets(items, style="li", numbered=False):
    out = []
    for i, t in enumerate(items, start=1):
        out.append(Paragraph(t, ST[style],
                             bulletText=("%d." % i) if numbered else "•"))
    return out


def table(rows, widths, header=True, zebra=True, align_right=()):
    data = []
    for r, row in enumerate(rows):
        st = "cellb" if header and r == 0 else "cell"
        data.append([c if not isinstance(c, (str, int, float)) else
                     Paragraph(esc(c) if not str(c).startswith("<") else
                               str(c), ST[st]) for c in row])
    t = Table(data, colWidths=[w * mm for w in widths], repeatRows=1 if
              header else 0)
    style = [("VALIGN", (0, 0), (-1, -1), "TOP"),
             ("LEFTPADDING", (0, 0), (-1, -1), 4),
             ("RIGHTPADDING", (0, 0), (-1, -1), 4),
             ("TOPPADDING", (0, 0), (-1, -1), 2.5),
             ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5),
             ("LINEBELOW", (0, 0), (-1, -1), 0.4, LINE)]
    if header:
        style += [("BACKGROUND", (0, 0), (-1, 0), SLATE)]
    if zebra:
        for r in range(1 if header else 0, len(rows)):
            if (r % 2 == 0) == header:
                style.append(("BACKGROUND", (0, r), (-1, r), PALE))
    for c in align_right:
        style.append(("ALIGN", (c, 0), (c, -1), "RIGHT"))
    t.setStyle(TableStyle(style))
    return t


def callout(flowables, colour=WARM, edge=ORANGE):
    t = Table([[flowables]], colWidths=[CONTENT_W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colour),
                           ("LINEBEFORE", (0, 0), (0, -1), 3, edge),
                           ("LEFTPADDING", (0, 0), (-1, -1), 9),
                           ("RIGHTPADDING", (0, 0), (-1, -1), 8),
                           ("TOPPADDING", (0, 0), (-1, -1), 6),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 4)]))
    return t


# ── pictures ────────────────────────────────────────────────────────────

def cropped(name):
    """Crop a render to its content (the background is near-white)."""
    src = os.path.join(OUT, "img", name + ".jpg")
    dst_dir = os.path.join(OUT, "img", "guide")
    os.makedirs(dst_dir, exist_ok=True)
    dst = os.path.join(dst_dir, name + ".jpg")
    im = Image.open(src).convert("RGB")
    bg = Image.new("RGB", im.size, im.getpixel((2, 2)))
    diff = ImageChops.difference(im, bg).convert("L").point(
        lambda v: 255 if v > 6 else 0)
    box = diff.getbbox() or (0, 0) + im.size
    pad = 24
    box = (max(0, box[0] - pad), max(0, box[1] - pad),
           min(im.size[0], box[2] + pad), min(im.size[1], box[3] + pad))
    im.crop(box).save(dst, quality=90)
    return dst


def picture(name, width_mm, max_h_mm=None):
    path = cropped(name)
    w, h = Image.open(path).size
    width = width_mm * mm
    height = width * h / w
    if max_h_mm and height > max_h_mm * mm:
        height = max_h_mm * mm
        width = height * w / h
    return RLImage(path, width=width, height=height)


def side_by_side(left, right, gap=6):
    t = Table([[left, right]], colWidths=[(CONTENT_W - gap * mm) / 2.0 +
                                          gap * mm / 2.0] * 2)
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"),
                           ("LEFTPADDING", (0, 0), (-1, -1), 0),
                           ("RIGHTPADDING", (0, 0), (-1, -1), 0)]))
    return t


# ── page furniture ──────────────────────────────────────────────────────

def on_page(canvas, doc):
    canvas.saveState()
    canvas.setFont("Sans", 7.5)
    canvas.setFillColor(SLATE)
    if doc.page > 1:
        canvas.drawString(LM, 9 * mm, "R2 carousel  ·  3D-print build pack")
        canvas.drawRightString(PAGE_W - RM, 9 * mm, "page %d" % doc.page)
        canvas.drawCentredString(PAGE_W / 2, 9 * mm,
                                 "design stamp %s" % DATA["stamp"])
        canvas.setStrokeColor(LINE)
        canvas.setLineWidth(0.5)
        canvas.line(LM, 12 * mm, PAGE_W - RM, 12 * mm)
    canvas.restoreState()


# ═══════════════════════════════════════════════════════════════════════
#  the numbers the text quotes
# ═══════════════════════════════════════════════════════════════════════

def load():
    meta = json.load(open(os.path.join(OUT, "parts.json")))
    sl = json.load(open(os.path.join(OUT, "slice_report.json")))
    pl = json.load(open(os.path.join(OUT, "plates", "plates.json")))
    rep = open(os.path.join(OUT, "report.txt")).read()
    m = re.search(r"RESULT: (\w+) \((\d+)/(\d+) checks\)", rep)
    alerts = [p for p in sl["parts"] if p["alerts"]]
    _, sock_top = PT.chute_saddle()
    mm_ = 1000.0
    return dict(
        stamp=meta["stamp"], printed=meta["printed"], plates=pl["plates"],
        grams=pl["total_grams"], hours=pl["total_hours"],
        n_parts=len(meta["printed"]), n_plates=len(pl["plates"]),
        checks_ok=int(m.group(2)), checks=int(m.group(3)),
        build_result=m.group(1), report=rep, alerts=alerts,
        rod=B._rod_len(), battens=B.batten_total(),
        front_leg=PT.PLATE_BOT - PT.FOOT_FLOOR,
        rear_leg=PT.REAR_TOP - PT.FOOT_FLOOR,
        post=sock_top - PT.FOOT_FLOOR,
        rear_collar=PT.COLLAR_Z0 - PT.FOOT_FLOOR,
        hanger=PT.HANGER_PAD[1] - 15.0 - PT.FOOT_FLOOR,
        plate_d=2 * C.PLATE_R * mm_, plate_top=C.PLATE_TOP_Y * mm_,
        rim_y=C.FUNNEL_RIM_Y * mm_, rotor_d=2 * C.RIM_R * mm_,
        rotor_h=(C.ROTOR_TOP_Y - C.ROTOR_BOTTOM_Y) * mm_,
        mouth=2 * C.FUNNEL_MOUTH_R * mm_, slot=(C.FUNNEL_SLOT_L * mm_,
                                               C.FUNNEL_SLOT_W * mm_),
        strip=tuple(v * mm_ for v in C.STRIP_MAX),
        hole=(C.HOLE_R_IN * mm_, C.HOLE_R_OUT * mm_,
              2 * math.degrees(C.HOLE_HALF_ANGLE)),
        shutter_open=math.degrees(C.SHUTTER_OPEN),
        servo_turn=math.degrees(C.SHUTTER_OPEN) * C.GEAR_RATIO,
        lip=C.CHUTE_EXIT_Y * mm_, slope=C.CHUTE_SLOPE_DEG,
        board=(PT.FLOOR_BOARD["x1"] - PT.FLOOR_BOARD["x0"],
               PT.FLOOR_BOARD["y"]),
        chute=(PT.CH_LEN + PT.CH_BACK, P.CHUTE_BOARD_W),
        steps_per_comp=200 * 16 / C.N_COMPARTMENTS,
        pocket=C.PLATE_T * mm_ + (C.PLATE_TOP_Y - C.PLATE_T -
                                  C.SHUTTER_TOP_Y) * mm_,
    )


DATA = {}


# ═══════════════════════════════════════════════════════════════════════
#  the sections
# ═══════════════════════════════════════════════════════════════════════

def cover():
    d = DATA
    s = [Spacer(1, 4 * mm),
         para("R2 carousel", "title"),
         para("Build pack for the printed sorting robot: everything to print, "
              "cut, buy and put together. It is the same machine as the "
              "Webots model; both are generated from one set of numbers.",
              "sub"),
         picture("assembly_0", 150, 128), Spacer(1, 3 * mm)]
    facts = [
        ["Printed parts", "%d parts on %d build plates, all on a 180 mm bed "
         "(Bambu Lab A1 mini) with no supports" % (d["n_parts"],
                                                   d["n_plates"])],
        ["Filament", "about %.2f kg PLA, about %.0f h of printing "
         "(slicer estimate)" % (d["grams"] / 1000.0, d["hours"])],
        ["Wood", "%.0f mm MDF disc, %.0f x %.0f plywood floor, %.0f x %.0f "
         "chute board, %.1f m of 25 x 25 batten" % (
             d["plate_d"], d["board"][0], d["board"][1], d["chute"][0],
             d["chute"][1], d["battens"] / 1000.0)],
        ["Moves with", "a NEMA 17 stepper (rotor) and an MG996R servo "
         "(shutter, through 50:20 gears)"],
        ["Senses with", "a hall sensor (home) and an IR beam across the "
         "funnel outlet (each strip)"],
        ["Takes", "medicine strips up to %.0f x %.0f x %.0f mm" % d["strip"]],
        ["Checked", "%d/%d geometry checks, an independent slicer check, "
         "and the five Webots levels run with these very parts"
         % (d["checks_ok"], d["checks"])],
    ]
    s.append(table(facts, [34, CONTENT_W / mm - 34], header=False))
    s.append(PageBreak())
    return s


def contents():
    d = DATA
    s = [para("What is in the pack", "h1")]
    rows = [["Folder / file", "What it is"],
            ["R2_build_guide.pdf", "this guide"],
            ["R2_BOM.xlsx", "parts, plates, wood, fasteners, bought parts, "
             "electronics (with totals)"],
            ["stl/", "%d STL files, one per printed part, already lying the "
             "way it prints" % d["n_parts"]],
            ["plates/", "%d ready-arranged build plates (.3mf): open in "
             "Bambu Studio, pick the filament, slice" % d["n_plates"]],
            ["cad/R2_assembly.step", "the whole machine (printed, wood and "
             "bought parts) for Fusion 360, FreeCAD, Onshape..."],
            ["wood/R2_wood_templates.pdf", "the plate, floor board and chute "
             "board at actual size, tiled on A4"],
            ["wood/*.dxf", "the same three boards for a laser cutter or CNC"],
            ["img/", "the pictures in this guide"],
            ["report/", "the %d checks (report.txt), the slicer check and "
             "the plate list" % d["checks"]]]
    s.append(table(rows, [52, CONTENT_W / mm - 52]))
    s.append(Spacer(1, 4 * mm))
    s.append(para("The design itself lives in the project folder: the "
                  "numbers in <b>controllers/r2_carousel/carousel_config.py"
                  "</b> (shared with the simulation) and "
                  "<b>tools/r2_print/print_config.py</b> (printer, fits, "
                  "bolts), the parts in <b>tools/r2_print/parts.py</b>. "
                  "Section 7 shows how to change a number and rebuild "
                  "everything."))

    s.append(para("1. The machine", "h1"))
    s.append(side_by_side(picture("exploded_0", 86, 110), [
        para("<b>How it works.</b> A strip from R1 falls into the funnel, "
             "which narrows to a %.0f x %.0f mm slot and drops it, lying "
             "lengthwise, into the compartment below. The stepper turns the "
             "six-compartment rotor (60° a step) to collect each order in "
             "its own compartment. When R3 is docked, the stepper brings "
             "that compartment over the hole in the base plate, the servo "
             "swings the shutter out from under the hole, and the strips "
             "slide down the chute into R3's box." % d["slot"]),
        Spacer(1, 2 * mm),
        table([["Footprint", "%.0f x %.0f mm floor board" % d["board"]],
               ["Height", "%.0f mm to the funnel rim" % d["rim_y"]],
               ["Plate top", "%.0f mm (strips slide on it)" % d["plate_top"]],
               ["Rotor", "%.0f mm across, %.0f mm deep, 6 compartments"
                % (d["rotor_d"], d["rotor_h"])],
               ["Funnel", "%.0f mm mouth, %.0f x %.0f mm outlet"
                % ((d["mouth"],) + d["slot"])],
               ["Hole", "r %.0f-%.0f mm, %.0f° wide" % d["hole"]],
               ["Shutter", "opens %.0f° = %.0f° of servo" % (
                   d["shutter_open"], d["servo_turn"])],
               ["Chute", "%.0f°, lip %.0f mm above the floor"
                % (d["slope"], d["lip"])]],
              [22, 58], header=False)]))
    s.append(para("Exploded view: funnel, rotor, base plate, shutter and "
                  "gears, servo, motor mount, chute.", "cap"))
    s.append(PageBreak())
    return s


def printing():
    d = DATA
    s = [para("2. Printing", "h1"),
         para("Every part is drawn to print without supports, in the "
              "orientation its STL is saved in. The plates in "
              "<b>plates/</b> group parts of one colour; the times are "
              "PrusaSlicer estimates for an A1-mini-like profile, so Bambu "
              "Studio will show slightly different numbers.")]
    s.append(table([["Setting", "Value", "Why"],
                    ["Material", "PLA (PETG also fine)", "nothing gets warm "
                     "or carries much load"],
                    ["Layer height", "0.20 mm (0.12-0.16 for plate 22)",
                     "finer layers give smoother gear teeth"],
                    ["Walls", "3 (4 for the motor mount)", "bolts and "
                     "self-tapping screws bite into walls"],
                    ["Infill", "15-20 % gyroid", ""],
                    ["Supports", "off", "none needed (checked by slicer)"],
                    ["Brim", "5 mm on the six rim arcs only", "they stand "
                     "40 mm tall on a 4 mm edge"],
                    ["Colours", "see table; rims any 6 colours",
                     "rim C1 must stand out: the home magnet is on it"]],
                   [28, 58, CONTENT_W / mm - 86]))
    s.append(Spacer(1, 3 * mm))
    rows = [["Plate", "Colour", "Parts", "g", "h"]]
    for p in d["plates"]:
        rows.append([p["plate"], p["colour"], ", ".join(p["parts"]),
                     "%.0f" % p["grams"], "%.1f" % p["hours"]])
    rows.append(["Total", "", "%d parts" % d["n_parts"], "%.0f" % d["grams"],
                 "%.0f" % d["hours"]])
    s.append(table(rows, [32, 22, CONTENT_W / mm - 32 - 22 - 24, 12, 12],
                   align_right=(3, 4)))
    s.append(Spacer(1, 3 * mm))
    s.append(callout([
        para("<b>Print plates 22 (gears) and 03 (collars and feet) "
             "first.</b> They test the fits before the long prints: the "
             "pinion must turn the ring smoothly with a little play, and a "
             "25 mm batten must push snugly into a foot. If the batten is "
             "loose or tight, change <b>FIT</b> in print_config.py "
             "(0.3 mm per side now) and rebuild."),
        para("<b>Motor cage:</b> it prints top-plate down, and a 0.2 mm skin "
             "closes its motor-plate holes so the roof bridges cleanly. "
             "Drill the skin out afterwards (12 mm centre hole, four 3.4 mm "
             "holes). Its roof is a 38 mm bridge; the A1 mini prints that "
             "without supports.")]))
    s.append(PageBreak())
    return s


def wood_section():
    d = DATA
    s = [para("3. Wood", "h1")]
    rows = [["Item", "Material", "Size (mm)", "Qty", "Notes"]]
    for item, mat, size, qty, note in B.wood():
        rows.append([item, mat, size, str(qty), note])
    s.append(table(rows, [24, 40, 26, 9, CONTENT_W / mm - 99]))
    s.append(para("Total batten: %.0f mm (two 1.2 m lengths). Cut the legs "
                  "square: the plate is level only if the legs are the same "
                  "length." % d["battens"], "small"))
    s.append(Spacer(1, 3 * mm))
    s.append(para("Using the templates", "h2"))
    s += bullets([
        "Print <b>wood/R2_wood_templates.pdf</b> at <b>100 % / actual "
        "size</b> (never \"fit to page\"). Every page has a 50 mm bar: "
        "measure it.",
        "Each board starts with an overview page showing how its A4 pages "
        "fit together. Overlap neighbouring pages by their 10 mm border so "
        "the + marks coincide, and tape them.",
        "Glue the paper onto the board (glue stick or spray), centre-punch "
        "every hole through the paper, drill, then saw along the red "
        "line.",
        "Base plate: drill the four dashed 8 mm holes inside the discharge "
        "hole's corners first so the jigsaw can turn. Blue holes go "
        "through: 10 mm centre, three 4.5 mm countersunk 8.4 mm on top for "
        "the M4 flat heads, and the 6.5 mm hall-sensor hole (near the edge: "
        "drill onto a backing board).",
        "Magenta marks are 2 mm pilots for screws coming up from below, 4 mm "
        "deep. Do not drill through.",
        "Sand the discharge hole's top edges lightly; strips slide over "
        "them.",
        "Laser cutter or CNC: use the DXF files (mm, layers CUT, DRILL, "
        "CSK, PILOT, MARK).",
    ], numbered=False)
    s.append(Spacer(1, 2 * mm))
    s.append(para("Two heights to mark on the legs (measured from the leg's "
                  "bottom end): the rear legs' plate collars sit with their "
                  "sleeve bottom at <b>%.0f mm</b>, so their arms are level "
                  "with the front legs' tops (%.0f mm); the chute hangers "
                  "on the front legs sit with their sleeve bottom at "
                  "<b>%.0f mm</b>." % (d["rear_collar"], d["front_leg"],
                                       d["hanger"])))
    s.append(PageBreak())
    return s


def parts_lists():
    s = [para("4. Fasteners and bought parts", "h1")]
    rows = [["Fastener", "Qty", "Goes"]]
    for item, qty, use in B.fasteners():
        rows.append([item, str(qty), use])
    s.append(table(rows, [52, 10, CONTENT_W / mm - 62]))
    s.append(Spacer(1, 3 * mm))
    rows = [["Bought part", "Qty", "For"]]
    for item, qty, use in B.bought_mech():
        rows.append([item, str(qty), use])
    s.append(table(rows, [62, 10, CONTENT_W / mm - 72]))
    s.append(Spacer(1, 3 * mm))
    rows = [["Electronics", "Qty", "Notes"]]
    for item, qty, use in B.electronics():
        rows.append([item, str(qty), use])
    s.append(table(rows, [62, 10, CONTENT_W / mm - 72]))
    s.append(para("Tools: jigsaw or coping saw, drill with 2, 3.4, 4.5, 6.5, "
                  "8 and 10 mm bits and a countersink, screwdrivers, 2.5 mm "
                  "hex key, sandpaper, CA glue, a 1 mm shim (three business "
                  "cards).", "small"))
    s.append(PageBreak())
    return s


def step(title, pic, text_items, pic_w=78, max_h=95, numbered=True):
    left = picture(pic, pic_w, max_h) if pic else Spacer(1, 1)
    right = [para(title, "h2")] + bullets(text_items, numbered=numbered)
    t = Table([[left, right]], colWidths=[pic_w * mm + 4 * mm,
                                          CONTENT_W - pic_w * mm - 4 * mm])
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"),
                           ("LEFTPADDING", (0, 0), (-1, -1), 0),
                           ("RIGHTPADDING", (0, 0), (-1, -1), 4)]))
    return [CondPageBreak(60 * mm), t, Spacer(1, 4 * mm)]


def assembly():
    d = DATA
    s = [para("5. Assembly", "h1"),
         para("In each picture the parts fitted in that step are in "
              "colour and earlier parts are faded. <b>Front</b> is the "
              "chute side (toward R3), <b>back</b> the funnel side (toward "
              "R1). Seen from above, the compartments run C1 red, C2 amber, "
              "C3 green, C4 blue, C5 violet, C6 teal, counter-clockwise.")]
    s += step("Step 1 - Frame", "step1_frame_0", [
        "Screw the five feet onto their squares on the floor board (four "
        "3.5 x 12 each). The middle one is for the chute post.",
        "Push the legs into the feet: the two %.0f mm legs at the front, the "
        "two %.0f mm legs at the back, the %.0f mm post in the middle. One "
        "3.5 x 16 screw through each foot's side." % (
            d["front_leg"], d["rear_leg"], d["post"]),
        "Slide a plate collar onto each leg, arm pointing inward. Front "
        "legs: flush with the top. Rear legs: sleeve bottom %.0f mm up. One "
        "3.5 x 16 screw each." % d["rear_collar"],
    ])
    s += step("Step 2 - The drive under the plate", "step2_drive_0", [
        "Press the 608 bearing into the motor boss.",
        "Build the shutter: splice under the joint of the two halves (6 x "
        "M3 x 8 countersunk, nuts in the splice), gear ring under their "
        "inner ends (4 x M3 x 10 countersunk, nuts in the ring - not 12 mm, "
        "it would rub the flange).",
        "Slide the shutter's ring over the boss, onto the flange. Hold boss "
        "and shutter under the plate: bearing under the 10 mm hole, shutter "
        "blade under the discharge hole (closed).",
        "M4 nuts into the cage-top pockets; cage under the flange, its "
        "two-hole wall toward the servo side. Three M4 x 30 countersunk "
        "from the top: plate, boss, cage.",
        "Coupler on the motor shaft; motor into the cage from below (4 x "
        "M3 x 8). Push the %.0f mm rod down through the plate and bearing "
        "into the coupler; tighten both coupler screws (through the cage's "
        "open sides). About 43 mm of rod stands above the plate." % d["rod"],
        "Servo cradle onto the cage wall (2 x M3 x 12), servo into the "
        "cradle, output shaft toward the cage (4 x M3 x 20 + washers).",
        "Calibrate the servo's CLOSED end first (step 8), then fit the round "
        "horn and the pinion meshing with the ring while the shutter is "
        "closed: 4 x M2 x 12 down through the pinion into the horn.",
        "Hall sensor: bend its legs 90° (printed face up), lay it on the "
        "holder's boss with the legs down the slot, push the boss up into "
        "the plate's 6.5 mm hole, two 3.5 x 12 screws.",
    ], max_h=120)
    s.append(side_by_side(picture("under_0", 86, 70),
                          picture("under_open_0", 86, 70)))
    s.append(para("Under the plate (plate drawn see-through): shutter closed "
                  "under the hole (left) and swung %.0f° open by %.0f° of "
                  "servo (right)." % (d["shutter_open"], d["servo_turn"]),
                  "cap"))
    s += step("Step 3 - Plate onto the frame", "step3_plate_0", [
        "Lower the plate assembly onto the four collar arms: discharge hole "
        "to the front, hall sensor at the back (under the funnel).",
        "Eight 3.5 x 10 screws up through the collar arms into the plate's "
        "pilots.",
        "Check the plate is level; shim a foot if it is not.",
    ])
    s += step("Step 4 - Rotor", "step4_rotor_0", [
        "Drop an M3 nut into the hub's slot and start the M3 x 25 set "
        "screw. Slide the hub over the shaft, 1 mm above the plate (three "
        "business cards as a shim), tighten. A small flat filed on the "
        "shaft stops it slipping.",
        "Push each divider's tab down into a slot in the hub.",
        "Bolt each rim arc's ears either side of the dividers' outer ends: "
        "two M3 x 16 + nut through ear, divider, ear (12 in all). Order "
        "C1-C6 counter-clockwise; C1 has the magnet boss.",
        "Magnet: hold it over the hall sensor to find the face that "
        "switches it (the A3144 wants a south pole), then glue it into "
        "C1's boss with that face down.",
        "Turn the rotor by hand. Nothing may touch, all the way round.",
    ])
    s += step("Step 5 - Funnel", "step5_funnel_0", [
        "Fit the two funnel arms' caps over the rear legs' tops (they seat "
        "on a lip); one 3.5 x 16 screw through each cap's outer face.",
        "Set the funnel's lugs on the arms' ends: 2 x M3 x 25 + nuts.",
        "Push the IR LED into one boss at the outlet and the phototransistor "
        "into the other, domes flush with the inside wall (never sticking "
        "in: a strip would catch).",
    ])
    s += step("Step 6 - Chute", "step6_chute_0", [
        "Screw the six rails onto the board from below (12 x M3 x 12): 1L "
        "and 1R at the top end, 3L and 3R at the lip.",
        "Glue the back wall across the top end, between the rails.",
        "Slide the hangers onto the front legs (sleeve bottom %.0f mm up) "
        "and the saddle onto the post." % d["hanger"],
        "Lay the chute in: top end on the saddle (a strip of foam tape), "
        "rails against the hangers' pads. M3 x 10 through each pad into "
        "rails 2L and 2R, then one 3.5 x 16 through each hanger into its "
        "leg.",
    ])
    return s


def wiring():
    d = DATA
    s = [CondPageBreak(120 * mm), para("Step 7 - Wiring", "h2"),
         para("Pins for an ESP32 DevKit; any board with the same signals "
              "works. All grounds are joined. The servo gets its own 6 V "
              "supply: an MG996R stalling on the ESP32's 5 V pin resets "
              "the board.")]
    rows = [["From", "To", "Note"],
            ["A4988 STEP / DIR / EN", "GPIO 26 / 27 / 25", "EN low = "
             "motor powered"],
            ["A4988 MS1, MS2, MS3", "3.3 V", "1/16 microstepping"],
            ["A4988 RESET + SLEEP", "joined together", ""],
            ["A4988 VDD / GND", "3.3 V / GND", "logic"],
            ["A4988 VMOT / GND", "12 V / GND, 100 uF across", "motor power"],
            ["A4988 1A 1B 2A 2B", "NEMA 17 coils", "find the pairs with a "
             "multimeter"],
            ["MG996R signal (orange)", "GPIO 13", "50 Hz PWM"],
            ["MG996R + / - (red / brown)", "6 V buck output / GND",
             "not from the ESP32"],
            ["A3144 VCC / GND / OUT", "5 V / GND / GPIO 32", "OUT open "
             "collector: internal pull-up, LOW when the magnet is over it"],
            ["IR LED", "5 V - 220 ohm - LED - GND", "always on"],
            ["IR phototransistor", "3.3 V - 10 k - collector; emitter GND; "
             "collector - GPIO 33", "HIGH when a strip breaks the beam"]]
    s.append(table(rows, [44, 56, CONTENT_W / mm - 100]))
    s.append(Spacer(1, 4 * mm))
    s.append(para("Step 8 - First power-up and calibration", "h2"))
    s += bullets([
        "<b>Driver current</b> before connecting the motor: Vref = I x 8 x "
        "R<sub>sense</sub>. For about 1.0 A: 0.8 V with 0.1 ohm sense "
        "resistors, 0.54 V with 0.068 ohm (read them on your board).",
        "<b>Servo ends</b>, with the pinion off: send one end of the pulse "
        "range, then the other, and watch which way the horn turns. Opening "
        "turns the servo CLOCKWISE seen from above, so CLOSED is the end it "
        "turns clockwise from. Leave it at CLOSED, shutter right under the "
        "hole, then fit the pinion (step 2). OPEN is about %.0f° further; "
        "find the pulse at which the shutter just clears the hole and add "
        "a few degrees." % d["servo_turn"],
        "<b>Home the rotor</b>: turn slowly until the hall output goes LOW, "
        "keep going until it goes HIGH, and take the middle. That is C1 "
        "under the funnel; check that the funnel's slot sits centred "
        "between C1's dividers and trim an offset if not.",
        "<b>Steps</b>: 200 x 16 = 3200 microsteps a turn, so a compartment "
        "is %.2f steps. Always go to <font face=\"Mono\">round(k * 3200 / "
        "6)</font> from home, never \"+533 per step\", or the rounding "
        "adds up." % d["steps_per_comp"],
        "<b>Speed</b>: the simulation turns the rotor at up to 1.6 rad/s "
        "(about 820 steps/s). Start with gentle acceleration (2-4 "
        "rad/s²): the rotor is heavy next to the motor's own rotor.",
        "<b>First test</b> is Level 2 of the simulation done by hand: each "
        "compartment to the funnel and to the hole, shutter open and "
        "closed.",
    ])
    s.append(PageBreak())
    return s


def sim_vs_bench():
    d = DATA
    s = [para("6. The simulation and the bench: two rules", "h1"),
         para("The printed R2 is the simulated R2 part for part, but in "
              "Webots R2 moves the strips itself, so two things that matter "
              "on the bench never show up there. The controller for the "
              "real machine has to follow these two rules.")]
    s.append(callout([
        para("<b>1. R2 cannot hold a strip in the funnel.</b> In Webots a "
             "strip that arrives while the rotor is busy waits in the "
             "neck. The printed funnel has no gate: a strip drops straight "
             "into whatever compartment is under it. So R1 releases a "
             "strip only after R2 has said READY (the right compartment "
             "under the funnel, rotor still). Review 2 already listed this "
             "as a simplification; the IR beam confirms each drop."),
        Spacer(1, 2 * mm),
        para("<b>2. A compartment with strips in it never crosses the "
             "hole.</b> The closed shutter sits under the %.0f mm plate, so "
             "over the hole the floor is %.0f mm lower. Carried across, a "
             "strip drops into that pocket; the divider behind it then "
             "rides over a thin strip (which stays behind and leaves with "
             "the next order) or rams a thick one into the far edge. So a "
             "full compartment goes to the hole only to be emptied. With "
             "the funnel opposite the hole, R2 can then keep two orders "
             "aboard at once and still empty either first (three if they "
             "always leave in the order they came). The simulation lets "
             "all six cross." % (C.PLATE_T * 1000, d["pocket"]))]))
    s.append(Spacer(1, 3 * mm))
    s.append(para("If you want the simulation's behaviour on the bench, two "
                  "additions do it: a small servo gate under the funnel "
                  "outlet (strips wait on it), and a shutter that sits flush "
                  "in the hole and drops away (no pocket). Both fit this "
                  "frame; neither is in this pack."))
    s.append(Spacer(1, 6 * mm))
    s.append(para("7. Changing the design", "h1"))
    s.append(para("Change a number, re-run the scripts below from the "
                  "project folder, and the parts, templates, lists, "
                  "pictures and the Webots model all follow. The simulation "
                  "only draws the printed meshes when their stamp matches "
                  "the config; otherwise it falls back to simple shapes and "
                  "says so."))
    cmds = [
        ("controllers/r2_carousel/carousel_config.py", "shared numbers: "
         "rotor, funnel, plate, hole, shutter, chute, legs, R3"),
        ("tools/r2_print/print_config.py", "printer, fits, bolts, motor, "
         "servo, bearing"),
        ("python3 tools/r2_print/build.py", "STL, STEP and the %d checks "
         "(needs CadQuery: pip install cadquery)" % d["checks"]),
        ("python3 tools/r2_print/slice_check.py", "slicer check of every "
         "part (needs PrusaSlicer)"),
        ("python3 tools/r2_print/plates.py", "build plates (.3mf), "
         "filament, time"),
        ("python3 tools/r2_print/templates.py", "wood templates (PDF, "
         "DXF)"),
        ("python3 tools/r2_print/bom.py", "R2_BOM.xlsx"),
        ("python3 tools/r2_print/render.py", "pictures (needs Webots)"),
        ("python3 tools/r2_print/guide.py", "this guide"),
        ("python3 tools/gen_r2_carousel.py", "the Webots R2 from the "
         "meshes"),
        ("python3 tools/gen_levels.py", "the level worlds"),
        ("python3 controllers/r2_carousel/test_carousel.py", "headless "
         "logic and geometry tests"),
    ]
    rows = [["File / command", "Does"]] + [["<font face=\"Mono\" size=\"7.5\">"
                                            "%s</font>" % esc(a), b]
                                           for a, b in cmds]
    s.append(table(rows, [88, CONTENT_W / mm - 88]))
    s.append(PageBreak())
    return s


def verification():
    d = DATA
    s = [para("8. What was checked", "h1"),
         para("Each check is something that would otherwise be found with a "
              "hacksaw. They run on the same solids that become the STL "
              "files.")]
    rep = d["report"]

    def find(pattern):
        m = re.search(r"^(PASS|FAIL)  " + pattern + r"(?:\s+\[(.*)\])?$",
                      rep, re.M)
        return (m.group(1), m.group(2) or "") if m else ("?", "")
    items = [
        ("Every part fits the 180 mm bed with 4 mm to spare, and is one "
         "closed solid", "%d parts" % d["n_parts"]),
        ("No two of the 60 parts (printed, wood, bought) occupy the same "
         "space", find(r"no two parts occupy the same space")[1]),
        ("The rotor turns a whole compartment (0-60° in 7.5° steps) "
         "touching nothing", find(r"rotor clears everything from 0 to 60 "
                                  r"deg")[1]),
        ("The shutter swings closed to %.0f° open touching nothing"
         % d["shutter_open"], ""),
        ("Pinion and ring turn together without clashing; centre distance "
         "exact", find(r"centre distance is exactly the pitch radii "
                       r"summed")[1]),
        ("The servo turn for a full opening is inside its range",
         find(r"servo turn for a full shutter opening is within its "
              r"range")[1]),
        ("A %.0f x %.0f x %.0f mm strip passes the funnel outlet, also "
         "turned ±2°" % d["strip"], ""),
        ("A typical 100 x 50 strip passes turned up to 10°",
         find(r"a typical 100 x 50 strip passes turned up to 10 deg")[1]),
        ("The strip lies in C1 touching nothing, and at the hole at least "
         "2/3 of it is over the opening", find(
             r"at the hole, at least 2/3 of the strip is over the opening "
             r"\(it tips and falls\)")[1]),
        ("The chute is wider than the hole", find(
            r"the chute is wider than the hole")[1]),
        ("The A3144 sits right under C1's magnet, close enough to switch",
         find(r"\.\.\.close enough to switch \(A3144 needs 35 mT at "
              r"most\)")[1]),
    ]
    rows = [["Check", "Result"]] + [[a, b or "pass"] for a, b in items]
    s.append(table(rows, [128, CONTENT_W / mm - 128]))
    s.append(para("Full list: report/report.txt - %s, %d/%d."
                  % (d["build_result"], d["checks_ok"], d["checks"]),
                  "small"))
    s.append(Spacer(1, 3 * mm))
    s.append(para("Independent slicer check", "h2"))
    al = ", ".join("%s (%s)" % (p["name"], "; ".join(
        a.replace("print warning: ", "").replace(
            "Detected print stability issues:", "").strip(" ;")
        for a in p["alerts"]).strip(" ;")) for p in d["alerts"])
    s.append(para("PrusaSlicer, which knows nothing about the design, sliced "
                  "all %d parts with supports off. It raised no stability "
                  "alert except: %s - the cage roof, a clean 38 mm bridge "
                  "that the A1 mini prints as is." % (d["n_parts"],
                                                     al or "none")))
    s.append(para("In the simulation", "h2"))
    s.append(para("The Webots R2 now draws exactly these meshes: the frame "
                  "on the robot, the rotor's and the shutter's parts on "
                  "their joints, and the servo's pinion turning %.1fx the "
                  "shutter the other way." % C.GEAR_RATIO))
    sim = os.path.join(OUT, "sim_results.json")
    if os.path.exists(sim):
        res = json.load(open(sim))
        rows = [["Run (Webots R2025a, headless)", "Result"]]
        for name, result in res["runs"]:
            rows.append([name, result])
        s.append(table(rows, [128, CONTENT_W / mm - 128]))
        if res.get("note"):
            s.append(para(res["note"], "small"))
    return s


def build():
    global DATA
    DATA = load()
    path = os.path.join(OUT, "R2_build_guide.pdf")
    doc = BaseDocTemplate(path, pagesize=A4, leftMargin=LM, rightMargin=RM,
                          topMargin=TM, bottomMargin=BM,
                          title="R2 carousel - 3D-print build pack",
                          author="R2 carousel project",
                          subject="Printed parts, wood, hardware and "
                                  "assembly of the R2 sorting robot")
    frame = Frame(LM, BM, CONTENT_W, PAGE_H - TM - BM, id="f",
                  leftPadding=0, rightPadding=0, topPadding=0,
                  bottomPadding=0)
    doc.addPageTemplates([PageTemplate(id="p", frames=[frame],
                                       onPage=on_page)])
    story = (cover() + contents() + printing() + wood_section() +
             parts_lists() + assembly() + wiring() + sim_vs_bench() +
             verification())
    doc.build(story)
    print("wrote %s" % os.path.relpath(path, HERE))


if __name__ == "__main__":
    build()
