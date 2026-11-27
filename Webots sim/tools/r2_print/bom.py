#!/usr/bin/env python3
"""
bom.py -- R2's bill of materials, as data and as a workbook.
=============================================================

    python3 tools/r2_print/bom.py          (after build.py and plates.py)

Writes out/R2_BOM.xlsx: printed parts (with slicer filament and time),
build plates, wood cut list, fasteners, other bought parts, electronics.
guide.py reads the same lists, so the PDF and the workbook never disagree.

Lengths that come from the design are computed here from parts.py, not
typed in: change the design, re-run, and the cut list follows.
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
sys.path.insert(0, HERE)
import parts as PT                      # noqa: E402
import print_config as P                # noqa: E402
from parts import C                     # noqa: E402

N = C.N_COMPARTMENTS


def _rod_len():
    cz0 = PT.CAGE_TOP - 4.0 - 0.5 - P.COUPLER["length"]
    return PT.HUB_Z1 - 2.0 - (cz0 + 12.5)


def wood():
    fb = PT.FLOOR_BOARD
    _, sock_top = PT.chute_saddle()
    return [
        # item, material, size (mm), qty, notes
        ("Base plate", "6 mm MDF or plywood",
         "disc %.0f dia" % (2 * C.PLATE_R * 1000), 1,
         "template: R2_base_plate (PDF/DXF). Smooth face up."),
        ("Floor board", "12 mm plywood",
         "%.0f x %.0f" % (fb["x1"] - fb["x0"], fb["y"]), 1,
         "template: R2_floor_board"),
        ("Chute board", "3 mm hardboard / MDF / acrylic",
         "%.0f x %.0f" % (PT.CH_LEN + PT.CH_BACK, P.CHUTE_BOARD_W), 1,
         "template: R2_chute_board. Smooth face up."),
        ("Front legs", "25 x 25 mm batten",
         "%.0f long" % (PT.PLATE_BOT - PT.FOOT_FLOOR), 2,
         "square ends; the plate sits on their collars"),
        ("Rear legs", "25 x 25 mm batten",
         "%.0f long" % (PT.REAR_TOP - PT.FOOT_FLOOR), 2,
         "carry the funnel arms at the top"),
        ("Chute post", "25 x 25 mm batten",
         "%.0f long" % (sock_top - PT.FOOT_FLOOR), 1,
         "under the top end of the chute"),
    ]


def batten_total():
    return sum(q * float(s.split()[0]) for _, m, s, q, _ in wood()
               if m.startswith("25 x 25"))


def fasteners():
    hanger_rail = "chute hanger -> rail 2L/2R (self-tapping into the rail)"
    return [
        # item, qty, used for
        ("M4 x 30 countersunk bolt + M4 nut", 3,
         "base plate -> motor boss -> motor cage (nuts in the cage pockets)"),
        ("M3 x 8 bolt (pan or socket head)", 4, "NEMA 17 -> motor cage"),
        ("M3 x 10 countersunk bolt", 4,
         "shutter halves -> gear ring (nuts in the ring); NOT 12 mm: "
         "a 12 rubs the flange"),
        ("M3 x 8 countersunk bolt", 6,
         "shutter halves -> splice (nuts in the splice)"),
        ("M3 x 16 bolt", 2 * N,
         "rim arcs -> dividers (2 per divider, through ear/divider/ear)"),
        ("M3 x 25 bolt", 1, "rotor hub set screw onto the 8 mm shaft "
         "(nut dropped into the hub's slot)"),
        ("M3 x 20 bolt + washer", 4, "MG996R tabs -> servo cradle"),
        ("M3 x 12 bolt", 2, "servo cradle -> motor cage wall"),
        ("M3 x 25 bolt", 2, "funnel arms -> funnel lugs"),
        ("M3 x 12 pan-head screw (or #4 x 1/2\")", 12,
         "chute board -> rails, from below (self-tapping into the rails)"),
        ("M3 x 10 pan-head screw", 2, hanger_rail),
        ("M3 nut", 2 * N + 1 + 4 + 6 + 4 + 2 + 2,
         "rotor 12, hub 1, gear ring 4, splice 6, servo 4, cradle 2, "
         "funnel 2"),
        ("M2 x 12 screw (or 2.2 x 13 self-tapping)", 4,
         "pinion -> servo horn (screw down through the pinion into the "
         "horn)"),
        ("3.5 x 12 countersunk wood screw", 5 * 4 + 2,
         "feet -> floor board (20), hall holder -> plate (2)"),
        ("3.5 x 10 countersunk wood screw", 8,
         "plate collars -> base plate, from below"),
        ("3.5 x 16 pan-head wood screw", 5 + 4 + 2 + 2 + 1,
         "sideways into the legs: feet 5, collars 4, funnel arms 2, "
         "hangers 2, saddle 1"),
    ]


def bought_mech():
    return [
        ("608ZZ ball bearing (8 x 22 x 7)", 1,
         "pressed into the motor boss, under the plate"),
        ("Rigid shaft coupler 5 mm -> 8 mm (19 dia x 25)", 1,
         "NEMA 17 shaft to the rotor shaft, inside the cage"),
        ("8 mm steel rod, %.0f mm long" % _rod_len(), 1,
         "rotor shaft (silver steel / linear rod; M8 threaded rod at a "
         "pinch)"),
        ("Neodymium disc magnet %.0f x %.0f mm" % (P.MAGNET["d"],
                                                  P.MAGNET["h"]), 1,
         "homing magnet, glued under rim C1 (south pole down for an A3144)"),
        ("CA glue / epoxy", 1, "chute back wall, magnet"),
        ("Double-sided foam tape", 1, "chute board on the post saddle"),
        ("PLA filament", 1, "about 1.05 kg in total, see 'Plates'"),
    ]


def electronics():
    return [
        # item, qty, spec / notes
        ("Stepper motor NEMA 17 (17HS4401 or similar)", 1,
         "1.8 deg, 40 mm body, 5 mm shaft >= 20 mm long; turns the rotor"),
        ("Stepper driver A4988 (or DRV8825 / TMC2208)", 1,
         "set the current to ~1.0 A; 1/16 microstepping"),
        ("Servo MG996R (metal gear)", 1,
         "must turn >= 160 deg; drives the shutter through the 50:20 gears"),
        ("Hall sensor A3144 (unipolar, open collector)", 1,
         "homing: sees the magnet on C1; 5 V supply, output pulled up to "
         "3.3 V"),
        ("IR LED 5 mm, 940 nm + IR phototransistor 5 mm", 1,
         "break-beam across the funnel outlet: sees each strip drop"),
        ("Resistors: 150 ohm, 10 kohm x 2", 1,
         "IR LED series; phototransistor and hall pull-ups"),
        ("Controller: ESP32 DevKit (or Arduino Uno/Nano)", 1,
         "ESP32 talks to the backend over Wi-Fi"),
        ("12 V 2 A power supply + DC jack", 1, "stepper"),
        ("Buck converter 12 V -> 6 V, >= 3 A", 1,
         "servo ONLY (an MG996R stalls at ~2.5 A); grounds common"),
        ("100 uF 25 V electrolytic capacitor", 1, "across the driver's VMOT"),
        ("Wires, Dupont leads, perfboard, cable ties", 1, ""),
    ]


# ═══════════════════════════════════════════════════════════════════════
#  workbook
# ═══════════════════════════════════════════════════════════════════════

def write_xlsx(path):
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    from openpyxl.utils import get_column_letter

    meta = json.load(open(os.path.join(OUT, "parts.json")))
    sl = {p["name"]: p for p in json.load(open(os.path.join(
        OUT, "slice_report.json")))["parts"]}
    plates = json.load(open(os.path.join(OUT, "plates", "plates.json")))
    plate_of = {n: p["plate"] for p in plates["plates"] for n in p["parts"]}

    wb = Workbook()
    hdr_font = Font(name="Arial", bold=True, color="FFFFFF")
    hdr_fill = PatternFill("solid", fgColor="34495E")
    body = Font(name="Arial", size=10)
    bold = Font(name="Arial", size=10, bold=True)
    title = Font(name="Arial", size=14, bold=True)
    thin = Side(style="thin", color="C8CDD2")
    box = Border(bottom=thin)

    def sheet(ws, headers, rows, widths):
        ws.append(headers)
        for c in range(1, len(headers) + 1):
            cell = ws.cell(row=1, column=c)
            cell.font, cell.fill = hdr_font, hdr_fill
            cell.alignment = Alignment(vertical="center", wrap_text=True)
        for r in rows:
            ws.append(list(r))
        for row in ws.iter_rows(min_row=2, max_row=ws.max_row):
            for cell in row:
                cell.font = body
                cell.border = box
                cell.alignment = Alignment(vertical="top", wrap_text=True)
        for i, w in enumerate(widths, start=1):
            ws.column_dimensions[get_column_letter(i)].width = w
        ws.freeze_panes = "A2"
        return ws.max_row

    # ── Read me ──────────────────────────────────────────────────────
    ws = wb.active
    ws.title = "Read me"
    ws["A1"] = "R2 carousel - bill of materials"
    ws["A1"].font = title
    lines = [
        ("Design stamp", meta.get("stamp", "")),
        ("Generated by", "tools/r2_print/bom.py from the same numbers as the "
         "STL files"),
        ("", ""),
        ("Sheet", "What is in it"),
        ("Printed parts", "every printed part: plate, colour, how it lies on "
         "the bed, filament and time (PrusaSlicer estimate, A1 mini "
         "approximation)"),
        ("Plates", "the parts grouped into %d build plates for a 180 mm bed "
         "(plates/*.3mf)" % len(plates["plates"])),
        ("Wood", "boards and battens to cut"),
        ("Fasteners", "every bolt, nut and screw, and where it goes"),
        ("Bought parts", "bearing, coupler, shaft, magnet, glue"),
        ("Electronics", "motor, driver, servo, sensors, power"),
        ("", ""),
        ("Totals", ""),
        ("Printed parts", "='Printed parts'!B%d" % 0),     # filled below
        ("Filament (g)", ""),
        ("Print time (h)", ""),
        ("Build plates", ""),
        ("25 x 25 batten (mm)", ""),
    ]
    for i, (a, b) in enumerate(lines, start=3):
        ws.cell(row=i, column=1, value=a).font = bold if a in (
            "Sheet", "Totals") else body
        ws.cell(row=i, column=2, value=b).font = body
    ws.column_dimensions["A"].width = 22
    ws.column_dimensions["B"].width = 95

    # ── Printed parts ────────────────────────────────────────────────
    wp = wb.create_sheet("Printed parts")
    rows = []
    for p in meta["printed"]:
        s = sl.get(p["name"], {})
        rows.append((p["name"], 1, p["colour"], plate_of.get(p["name"], ""),
                     p["orientation"], "%.0f x %.0f" % (p["x"], p["y"]),
                     p["z"], s.get("grams"),
                     round((s.get("seconds") or 0) / 3600.0, 2),
                     "stl/%s.stl" % p["name"]))
    last = sheet(wp, ["Part", "Qty", "Colour", "Plate", "Lies on the bed",
                      "Footprint (mm)", "Height (mm)", "Filament (g)",
                      "Time (h)", "File"], rows,
                 [22, 6, 13, 18, 44, 14, 11, 12, 10, 28])
    t = last + 1
    wp.cell(row=t, column=1, value="Total").font = bold
    wp.cell(row=t, column=2, value="=SUM(B2:B%d)" % last).font = bold
    wp.cell(row=t, column=8, value="=SUM(H2:H%d)" % last).font = bold
    wp.cell(row=t, column=9, value="=SUM(I2:I%d)" % last).font = bold
    for c in ("H", "I"):
        for r in range(2, t + 1):
            wp["%s%d" % (c, r)].number_format = "0.0"
    parts_total_row = t

    # ── Plates ───────────────────────────────────────────────────────
    wpl = wb.create_sheet("Plates")
    rows = [(p["plate"], p["colour"], ", ".join(p["parts"]), p["grams"],
             p["hours"], "plates/%s.3mf" % p["plate"])
            for p in plates["plates"]]
    last = sheet(wpl, ["Plate", "Colour", "Parts", "Filament (g)", "Time (h)",
                       "File"], rows, [20, 13, 70, 12, 10, 28])
    t = last + 1
    wpl.cell(row=t, column=1, value="Total").font = bold
    wpl.cell(row=t, column=4, value="=SUM(D2:D%d)" % last).font = bold
    wpl.cell(row=t, column=5, value="=SUM(E2:E%d)" % last).font = bold
    for c in ("D", "E"):
        for r in range(2, t + 1):
            wpl["%s%d" % (c, r)].number_format = "0.0"
    plates_total_row = t
    # filament per colour
    r0 = t + 2
    wpl.cell(row=r0, column=1, value="Filament per colour").font = bold
    wpl.cell(row=r0, column=4, value="Grams").font = bold
    wpl.cell(row=r0, column=5, value="Plates").font = bold
    colours = []
    for p in plates["plates"]:
        if p["colour"] not in colours:
            colours.append(p["colour"])
    for i, col in enumerate(colours, start=1):
        r = r0 + i
        wpl.cell(row=r, column=1, value=col).font = body
        wpl.cell(row=r, column=4, value='=SUMIF($B$2:$B$%d,A%d,$D$2:$D$%d)'
                 % (last, r, last)).font = body
        wpl.cell(row=r, column=4).number_format = "0"
        wpl.cell(row=r, column=5, value='=COUNTIF($B$2:$B$%d,A%d)'
                 % (last, r)).font = body
    wpl.cell(row=r0 + len(colours) + 1, column=1,
             value="Rim colours are only for telling compartments apart: "
                   "any colours will do, but keep C1 distinct (the home "
                   "magnet is on it).").font = Font(name="Arial", size=9,
                                                    italic=True)

    # ── Wood ─────────────────────────────────────────────────────────
    ww = wb.create_sheet("Wood")
    rows = []
    for item, mat, size, qty, note in wood():
        length = float(size.split()[0]) if mat.startswith("25 x 25") else None
        rows.append((item, mat, size, length, qty, note))
    last = sheet(ww, ["Item", "Material", "Size (mm)", "Batten length (mm)",
                      "Qty", "Notes"], rows, [16, 30, 18, 12, 6, 60])
    ww.cell(row=last + 2, column=1, value="25 x 25 batten, total "
            "length (mm)").font = bold
    ww.cell(row=last + 2, column=4, value="=SUMPRODUCT(D2:D%d,E2:E%d)"
            % (last, last)).font = bold
    batten_row = last + 2
    ww.cell(row=last + 3, column=1, value="Add ~10 % for saw cuts; two "
            "1.2 m lengths are enough.").font = Font(name="Arial", size=9,
                                                    italic=True)

    # ── Fasteners / bought / electronics ─────────────────────────────
    wf = wb.create_sheet("Fasteners")
    sheet(wf, ["Item", "Qty", "Used for"], fasteners(), [42, 6, 80])
    wbp = wb.create_sheet("Bought parts")
    sheet(wbp, ["Item", "Qty", "Used for"], bought_mech(), [46, 6, 70])
    we = wb.create_sheet("Electronics")
    sheet(we, ["Item", "Qty", "Notes"], electronics(), [48, 6, 70])

    # totals on the Read me sheet (formulas into the other sheets)
    ws["B15"] = "='Printed parts'!B%d" % parts_total_row
    ws["B16"] = "='Plates'!D%d" % plates_total_row
    ws["B17"] = "='Plates'!E%d" % plates_total_row
    ws["B18"] = "=COUNTA('Plates'!A2:A%d)" % (plates_total_row - 1)
    ws["B19"] = "='Wood'!D%d" % batten_row
    for r in range(15, 20):
        ws["B%d" % r].font = body
        ws["B%d" % r].alignment = Alignment(horizontal="left")
    ws["B16"].number_format = "0"
    ws["B17"].number_format = "0.0"
    wb.save(path)


def main():
    path = os.path.join(OUT, "R2_BOM.xlsx")
    write_xlsx(path)
    print("wrote %s" % os.path.relpath(path, HERE))
    print("  battens: %.0f mm, rod %.0f mm" % (batten_total(), _rod_len()))


if __name__ == "__main__":
    main()
