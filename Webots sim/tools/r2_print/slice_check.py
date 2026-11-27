#!/usr/bin/env python3
"""
slice_check.py -- slice every printed part, as a second opinion.
================================================================

    python3 tools/r2_print/slice_check.py

Runs PrusaSlicer's command line on each STL in out/stl/ with an
approximation of a Bambu A1 mini (0.2 mm layers, 3 walls, 15 % gyroid, NO
supports) and records:

  * whether it slices at all (a broken mesh fails here),
  * PrusaSlicer's own "supports needed / floating part / bridging" alerts
    -- the parts are designed to need no supports, and this checks it with
    a tool that knows nothing about the design,
  * filament (g) and an estimated print time.

Writes out/slice_report.json. The times are estimates; Bambu Studio's
will differ a little.
"""

import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
INI = os.path.join(HERE, "_slice", "a1mini.ini")


def parse_time(s):
    total = 0
    for v, u in re.findall(r"(\d+)([dhms])", s):
        total += int(v) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u]
    return total


def slice_one(name):
    stl = os.path.join(OUT, "stl", name + ".stl")
    gcode = os.path.join(HERE, "_slice", name + ".gcode")
    r = subprocess.run(["prusa-slicer", "--export-gcode", "--load", INI, stl,
                        "--output", gcode], capture_output=True, text=True,
                       timeout=600)
    log = r.stdout + r.stderr
    alerts = [ln.strip() for ln in log.splitlines()
              if re.search(r"(?i)detected|floating|support|stability|"
                           r"bridging|adhesion|error|empty", ln)
              and not re.match(r"^\d+ => ", ln.strip())]
    res = dict(name=name, ok=r.returncode == 0 and os.path.exists(gcode),
               alerts=alerts)
    if res["ok"]:
        txt = open(gcode, errors="ignore").read()
        m = re.search(r"; total filament used \[g\] = ([\d.]+)", txt)
        t = re.search(r"; estimated printing time \(normal mode\) = (.+)", txt)
        res["grams"] = float(m.group(1)) if m else None
        res["seconds"] = parse_time(t.group(1)) if t else None
        os.remove(gcode)
    return res


def main():
    names = sorted(f[:-4] for f in os.listdir(os.path.join(OUT, "stl"))
                   if f.endswith(".stl"))
    with ThreadPoolExecutor(max_workers=2) as ex:
        results = list(ex.map(slice_one, names))
    bad = 0
    tot_g = tot_s = 0
    for r in results:
        flag = "ok  " if r["ok"] and not r["alerts"] else "WARN"
        if flag != "ok  ":
            bad += 1
        g, s = r.get("grams") or 0, r.get("seconds") or 0
        tot_g += g
        tot_s += s
        print("%s %-22s %6.1f g  %5.1f h  %s" % (flag, r["name"], g, s / 3600,
                                                "; ".join(r["alerts"])[:120]))
    print("\n%d parts, %.0f g, %.1f h printing%s" % (
        len(results), tot_g, tot_s / 3600,
        "" if not bad else ", %d with alerts" % bad))
    with open(os.path.join(OUT, "slice_report.json"), "w") as fh:
        json.dump(dict(profile="A1 mini approx: 0.2 mm, 3 walls, 15 % gyroid, "
                       "no supports", parts=results,
                       total_grams=round(tot_g), total_hours=round(
                           tot_s / 3600, 1)), fh, indent=1)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
