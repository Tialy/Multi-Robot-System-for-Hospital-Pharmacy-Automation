#!/usr/bin/env python3
"""
pack.py -- gather the build pack into one folder and one zip.
=============================================================

    python3 tools/r2_print/pack.py

out/R2_print_pack/ and out/R2_print_pack.zip:

    README.md                 what is where, where to start
    R2_build_guide.pdf
    R2_BOM.xlsx
    stl/        one STL per printed part, print orientation
    plates/     arranged build plates (.3mf)
    cad/        R2_assembly.step
    wood/       actual-size templates (PDF) and DXF
    img/        renders
    report/     report.txt (checks), slice_report.json, plates.json,
                parts.json
"""

import json
import os
import shutil
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
PACK = os.path.join(OUT, "R2_print_pack")

README = """# R2 carousel - 3D-print build pack

Design stamp `{stamp}`. Generated from the project's numbers by
`tools/r2_print/` ({checks} checks passed).

**Start with `R2_build_guide.pdf`.** It walks through printing, cutting,
buying, assembly, wiring and the first power-up.

| Folder / file | What it is |
|---|---|
| `R2_build_guide.pdf` | the build guide |
| `R2_BOM.xlsx` | printed parts, plates, wood, fasteners, bought parts, electronics |
| `stl/` | {n_parts} STL files, one per printed part, already lying the way it prints (no supports) |
| `plates/` | {n_plates} arranged build plates for a 180 mm bed: open a .3mf in Bambu Studio, pick the filament, slice |
| `cad/R2_assembly.step` | the whole machine for Fusion 360 / FreeCAD / Onshape |
| `wood/R2_wood_templates.pdf` | base plate, floor board and chute board at actual size, tiled on A4 (print at 100 %) |
| `wood/*.dxf` | the same boards for a laser cutter or CNC (mm) |
| `img/` | renders |
| `report/` | every check (report.txt), the slicer check, the plate list |

About {kg:.2f} kg of PLA, about {hours:.0f} h of printing (slicer estimate).

Print plate 22 (gears) and plate 03 (collars and feet) first: they test the
fits before the long prints.
"""


def copy(src, dst):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)


def main():
    if os.path.exists(PACK):
        shutil.rmtree(PACK)
    os.makedirs(PACK)
    meta = json.load(open(os.path.join(OUT, "parts.json")))
    plates = json.load(open(os.path.join(OUT, "plates", "plates.json")))
    rep = open(os.path.join(OUT, "report.txt")).read().strip().splitlines()
    open(os.path.join(PACK, "README.md"), "w").write(README.format(
        stamp=meta["stamp"], checks=rep[-1].split("(")[-1].rstrip(")"),
        n_parts=len(meta["printed"]), n_plates=len(plates["plates"]),
        kg=plates["total_grams"] / 1000.0, hours=plates["total_hours"]))
    copy(os.path.join(OUT, "R2_build_guide.pdf"),
         os.path.join(PACK, "R2_build_guide.pdf"))
    copy(os.path.join(OUT, "R2_BOM.xlsx"), os.path.join(PACK, "R2_BOM.xlsx"))
    for f in sorted(os.listdir(os.path.join(OUT, "stl"))):
        if f.endswith(".stl"):
            copy(os.path.join(OUT, "stl", f), os.path.join(PACK, "stl", f))
    for f in sorted(os.listdir(os.path.join(OUT, "plates"))):
        if f.endswith(".3mf"):
            copy(os.path.join(OUT, "plates", f),
                 os.path.join(PACK, "plates", f))
    copy(os.path.join(OUT, "R2_assembly.step"),
         os.path.join(PACK, "cad", "R2_assembly.step"))
    for f in sorted(os.listdir(os.path.join(OUT, "wood"))):
        copy(os.path.join(OUT, "wood", f), os.path.join(PACK, "wood", f))
    for f in sorted(os.listdir(os.path.join(OUT, "img"))):
        if f.endswith(".jpg"):
            copy(os.path.join(OUT, "img", f), os.path.join(PACK, "img", f))
    for f, src in (("report.txt", "report.txt"),
                   ("slice_report.json", "slice_report.json"),
                   ("plates.json", os.path.join("plates", "plates.json")),
                   ("parts.json", "parts.json")):
        copy(os.path.join(OUT, src), os.path.join(PACK, "report", f))
    z = PACK + ".zip"
    if os.path.exists(z):
        os.remove(z)
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(PACK):
            for f in sorted(files):
                p = os.path.join(root, f)
                zf.write(p, os.path.relpath(p, OUT))
    n = sum(len(fs) for _, _, fs in os.walk(PACK))
    print("packed %d files -> %s (%.1f MB)" % (n, os.path.relpath(z, HERE),
                                               os.path.getsize(z) / 1e6))
    return 0


if __name__ == "__main__":
    sys.exit(main())
