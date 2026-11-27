#!/usr/bin/env python3
"""
plates.py -- group the parts into build plates for a 180 mm bed.
=================================================================

    python3 tools/r2_print/plates.py

For each plate below, PrusaSlicer's command line arranges the parts on a
180 x 180 bed, proves they fit by slicing them, and saves the arranged plate
as out/plates/<plate>.3mf (opens in Bambu Studio / OrcaSlicer / PrusaSlicer:
pick your filament and slice). Parts on one plate share a colour.

Writes out/plates/plates.json with each plate's parts, filament and an
estimated time (A1 mini approximation; Bambu Studio's estimate will differ).
"""

import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
INI = os.path.join(HERE, "_slice", "a1mini.ini")
sys.path.insert(0, HERE)
from slice_check import parse_time      # noqa: E402

PLATES = [
    ("01_funnel", "grey", ["funnel"]),
    ("02_funnel_arms", "grey", ["funnel_arm_left", "funnel_arm_right",
                                "chute_post_saddle"]),
    ("03_collars_feet", "grey", ["plate_collar_+45", "plate_collar_-45",
                                 "plate_collar_+135", "plate_collar_-135",
                                 "foot_leg_+45", "foot_leg_-45",
                                 "foot_leg_+135", "foot_leg_-135",
                                 "foot_chute_post"]),
    ("04_chute_hangers", "grey", ["chute_hanger_left", "chute_hanger_right",
                                  "chute_back_wall"]),
    ("05_rails_1", "grey", ["chute_rail_1L", "chute_rail_1R"]),
    ("06_rails_2", "grey", ["chute_rail_2L", "chute_rail_2R"]),
    ("07_rails_3", "grey", ["chute_rail_3L", "chute_rail_3R"]),
    ("08_hub_divider_1", "white", ["rotor_hub", "rotor_divider_1"]),
    ("09_divider_2", "white", ["rotor_divider_2"]),
    ("10_divider_3", "white", ["rotor_divider_3"]),
    ("11_divider_4", "white", ["rotor_divider_4"]),
    ("12_divider_5", "white", ["rotor_divider_5"]),
    ("13_divider_6", "white", ["rotor_divider_6"]),
    ("14_rim_C1", "red", ["rotor_rim_C1"]),
    ("15_rim_C2", "amber/orange", ["rotor_rim_C2"]),
    ("16_rim_C3", "green", ["rotor_rim_C3"]),
    ("17_rim_C4", "blue", ["rotor_rim_C4"]),
    ("18_rim_C5", "violet", ["rotor_rim_C5"]),
    ("19_rim_C6", "teal", ["rotor_rim_C6"]),
    ("20_shutter_A", "orange", ["shutter_half_A"]),
    ("21_shutter_B", "orange", ["shutter_half_B"]),
    ("22_gears_splice", "orange", ["gear_ring", "servo_pinion",
                                   "shutter_splice"]),
    ("23_motor_mount", "black", ["motor_boss", "motor_cage", "servo_cradle",
                                 "hall_holder"]),
]


def _label(name):
    """How PrusaSlicer names an object in EXCLUDE_OBJECT_DEFINE."""
    return re.sub(r"[^A-Za-z0-9_+]", "_", name + ".stl")


def write_3mf(path, names, centres):
    """The plate as PrusaSlicer arranged it: each part moved so its
    footprint's centre is where the slicer put it, on a 180 mm bed with the
    origin at the front-left corner."""
    import trimesh
    scene = trimesh.Scene()
    for n in names:
        m = trimesh.load(os.path.join(OUT, "stl", n + ".stl"))
        lo, hi = m.bounds
        cx, cy = centres[n]
        m.apply_translation((cx - (lo[0] + hi[0]) / 2.0,
                             cy - (lo[1] + hi[1]) / 2.0, -lo[2]))
        scene.add_geometry(m, node_name=n, geom_name=n)
    with open(path, "wb") as fh:
        fh.write(trimesh.exchange.threemf.export_3MF(scene))


def slice_plate(tag, names):
    stls = [os.path.join(OUT, "stl", n + ".stl") for n in names]
    pdir = os.path.join(OUT, "plates")
    gcode = os.path.join(HERE, "_slice", tag + ".gcode")
    args = ["--merge"] if len(stls) > 1 else []
    r = subprocess.run(["prusa-slicer", "--export-gcode", "--load", INI] +
                       args + stls + ["--output", gcode],
                       capture_output=True, text=True, timeout=900)
    ok = r.returncode == 0 and os.path.exists(gcode)
    res = dict(plate=tag, parts=names, ok=ok)
    if ok:
        txt = open(gcode, errors="ignore").read()
        m = re.search(r"; total filament used \[g\] = ([\d.]+)", txt)
        t = re.search(r"; estimated printing time \(normal mode\) = (.+)", txt)
        res["grams"] = round(float(m.group(1)), 1) if m else None
        res["hours"] = round(parse_time(t.group(1)) / 3600.0, 2) if t else None
        # where the slicer put each part, and proof that it is on the bed
        centres, inside = {}, True
        for lab, poly in re.findall(
                r"EXCLUDE_OBJECT_DEFINE NAME='([^']+)' CENTER=[^ ]+ "
                r"POLYGON=\[(.*)\]", txt):
            pts = [tuple(float(v) for v in q.split(","))
                   for q in re.findall(r"\[([-\d.]+,[-\d.]+)\]", poly)]
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            inside &= min(xs) >= 1.0 and min(ys) >= 1.0 and \
                max(xs) <= 179.0 and max(ys) <= 179.0
            centres[lab] = ((min(xs) + max(xs)) / 2.0,
                            (min(ys) + max(ys)) / 2.0)
        res["on_bed"] = inside and len(centres) == len(names)
        os.remove(gcode)
        try:
            write_3mf(os.path.join(pdir, tag + ".3mf"), names,
                      {n: centres[_label(n)] for n in names})
            res["3mf"] = True
        except Exception as exc:              # keep going; report it
            res["3mf"] = False
            res["error"] = str(exc)
    else:
        res["error"] = (r.stdout + r.stderr).strip().splitlines()[-3:]
    return res


def main():
    os.makedirs(os.path.join(OUT, "plates"), exist_ok=True)
    meta = json.load(open(os.path.join(OUT, "parts.json")))
    every = set(p["name"] for p in meta["printed"])
    listed = [n for _, _, ns in PLATES for n in ns]
    missing = every - set(listed)
    dup = set(n for n in listed if listed.count(n) > 1)
    if missing or dup:
        print("plate list is wrong: missing %s, twice %s" % (sorted(missing),
                                                            sorted(dup)))
        return 1
    out, bad = [], 0
    for tag, colour, names in PLATES:
        r = slice_plate(tag, names)
        r["colour"] = colour
        out.append(r)
        if not r["ok"] or not r.get("3mf") or not r.get("on_bed"):
            bad += 1
        print("%s %-20s %-13s %5s g %5s h  %s" % (
            "ok  " if r["ok"] and r.get("3mf") and r.get("on_bed") else "FAIL",
            tag, colour,
            r.get("grams"), r.get("hours"),
            ", ".join(names) if r["ok"] else r.get("error")), flush=True)
    tg = sum(r.get("grams") or 0 for r in out)
    th = sum(r.get("hours") or 0 for r in out)
    print("\n%d plates, %.0f g, %.1f h" % (len(out), tg, th))
    with open(os.path.join(OUT, "plates", "plates.json"), "w") as fh:
        json.dump(dict(plates=out, total_grams=round(tg),
                       total_hours=round(th, 1)), fh, indent=1)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
