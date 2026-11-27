# tools/r2_print — the printable R2

The carousel R2 as real parts: 44 printed parts for a 180 mm bed (Bambu Lab
A1 mini), a wooden frame and bought hardware. The geometry comes from the
same numbers as the Webots model (`controllers/r2_carousel/carousel_config.py`),
and the Webots R2 is drawn with these very parts.

## Run order

| Command | Makes | Needs |
|---|---|---|
| `python3 build.py` | `out/stl/` (print orientation), `out/render/` (assembled), `out/R2_assembly.step`, `out/report.txt` (103 checks) | CadQuery (`pip install cadquery`), trimesh |
| `python3 slice_check.py` | `out/slice_report.json`: every part sliced, support alerts, grams, time | PrusaSlicer CLI |
| `python3 plates.py` | `out/plates/*.3mf`: 23 arranged build plates | PrusaSlicer CLI, trimesh |
| `python3 templates.py` | `out/wood/`: base plate, floor board, chute board as DXF and actual-size tiled PDF | ezdxf, reportlab |
| `python3 bom.py` | `out/R2_BOM.xlsx` | openpyxl |
| `python3 render.py` | `out/img/*.jpg` | Webots (xvfb-run when headless) |
| `python3 guide.py` | `out/R2_build_guide.pdf` | reportlab, Pillow |
| `python3 pack.py` | `out/R2_print_pack/` and `.zip` | |

Then, for the simulation: `python3 ../gen_r2_carousel.py` (copies the
meshes into `protos/meshes/r2_carousel/` when their stamp matches the config)
and `python3 ../gen_levels.py`.

## Files

| File | What |
|---|---|
| `print_config.py` | Printer, fits and clearances, bolts, nuts, bearing, motor, servo, sensor sizes. |
| `parts.py` | Every printed part in CadQuery, built in its assembled position. |
| `gears.py` | Involute spur-gear outlines (module 1.5, 50 + 20 teeth). |
| `build.py` | Lays parts on the bed, exports, and runs the checks: bed fit, closed solids, no overlaps among 60 parts, rotor sweep, shutter sweep, gear mesh, strip passage, homing sensor. |
| `slice_check.py`, `plates.py` | Second opinion from a slicer that knows nothing about the design; plate grouping. |
| `templates.py` | Wood templates from the same hole positions the parts use. |
| `bom.py` | Cut list (lengths computed from the design), fasteners, bought parts, electronics. |
| `render.py`, `guide.py`, `pack.py` | Pictures, build guide, pack. |

## Frames

CAD is millimetres with Z up: `X_cad = 1000·X_station`, `Y_cad = −1000·Z_station`,
`Z_cad = 1000·Y_station` (0 = the floor). Rotor angles are ordinary
counter-clockwise angles seen from above, the same numbers the config uses.
