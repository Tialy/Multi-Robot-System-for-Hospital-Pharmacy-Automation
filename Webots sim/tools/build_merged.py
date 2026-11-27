#!/usr/bin/env python3
"""
build_merged.py — put R1's rack and R3's delivery robot in ONE Webots world.
=============================================================================

    python3 build_merged.py <r1_project_dir> <weboot_dir>

Produces:
    weboot/worlds/hospital_r1_r3.wbt      the merged world
    weboot/controllers/r1_controller/     R1's controller + a generated frame adapter
    weboot/data/                          R1's database, bin map, orders

Re-runnable. Regenerate R1 upstream whenever team8 ships a change, then run this
again; nothing is hand-edited, so nothing can drift.

WHAT THIS RECONCILES

  coordinateSystem   R1 authors in ENU (Z-up); the hospital is NUE (Y-up).
                     Webots allows exactly one per world. Every top-level R1
                     node is rotated -90 deg about X, which lifts its Z-up
                     content into a Y-up world. Internals are untouched.

  basicTimeStep      R1 needs 8 ms for its friction grasp; the hospital ran at
                     the 32 ms default. The merged world takes 8 ms. R3 can now
                     afford this: its control loop measures 1.87 ms, so it fits
                     inside an 8 ms step with room to spare. At the original
                     38.8 ms it could not have run in R1's world at all.

  placement          The hospital world already carries a painted
                     `r1_reserved_footprint` marker. The rack is yawed -90 deg
                     so its long axis lies along the strip, and centred on it.

  frames             R1 touches world coordinates in exactly four places. This
                     script GENERATES `r1_frame.py` holding the same rotation
                     and offset it used for the world, so the two cannot
                     disagree. Hand-copying those constants is how you get a
                     gantry that misses by a centimetre and looks like a
                     controller bug.
"""

import json
import math
import os
import re
import shutil
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from enu_to_nue import R_ENU2NUE, R_yaw, convert, split_top_level  # noqa: E402
import handover                                                    # noqa: E402

YAW_DEG = -90.0

# ── which robots actually run ─────────────────────────────────────────
#
# The world is deliberately run in more than one configuration: everything on
# for an integration pass, R1 and R3 off while R2's gantry is being worked on.
# That used to be done by hand-editing the built world, which a rebuild then
# silently undid. Recording it here means a rebuild reproduces the state you
# were last looking at.
#
# R2_CONTROLLER: "r2_station" is the real station (funnel capture, sorting,
# docking); "r2_gantry" is the axis-exercise loop with no order handling.
R1_LIVE = True                     # the picking arms
R3_LIVE = False                    # the delivery robot
R2_CONTROLLER = "r2_station"

# ── R1 overrides for the integrated pipeline ──────────────────────────
#
# Applied to a SCRATCH COPY of team8's project. Their zip is never modified;
# regenerate from it whenever they ship a change.
#
# ACTIVE_TIERS: the physical prototype has ONE arm, and it reaches the upper
# shelves. Tiers are 0-indexed from the bottom, so (2, 3) is "2nd from top" and
# "top". The other two arms stay in the world as geometry with controller
# "void" — two fewer processes, which the 8 ms timestep appreciates.
#
# THE TRAP: tier 0 is R1's boot coordinator. It clears the runtime key, seeds
# the database, and publishes a token the others block on. Voiding it makes the
# remaining arms wait, time out, and do nothing — which looks like a hang, not
# a configuration error. So the coordinator moves to the lowest ACTIVE tier.
R1_ACTIVE_TIERS = (2, 3)

# Chute floor. R1 normally delivers to a tray at 0.10 m; R2's funnel mouth is at
# 0.560 m, so strips fell 0.46 m short and landed on the floor. The chute is
# generated from this constant (`bottom = cfg.TRAY_FLOOR_Z`) and the arm's
# release height derives from it too, so raising it shortens the shaft from
# below and moves the drop point with it — one number, both effects.
#
# 0.62 clears R2's gantry rail (0.620) and leaves the strip a 6 cm fall into the
# funnel mouth. Note this is only compatible with the UPPER tiers: tier 0
# releases at 0.28 + 0.13 = 0.41 m, below the new floor, so it could not deliver
# at all. That is asserted below rather than left to be discovered.
R1_TRAY_FLOOR_Z = 0.62

# R1's own handover numbers, mirrored here so the chute can be placed without
# importing r1_config (which pulls in the whole controller). They are asserted
# against r1_config by tools/test_merged_world.py, so a drift upstream fails a
# test instead of silently moving the chute out from under the strips.
R1_CHUTE_X = 0.545                 # rail position the arm releases from
R1_CHUTE_Y = 0.02                  # cross-axis centre of the fan
R1_CHUTE_INNER = (0.170, 0.210)
NUM = r'[-+0-9.eE]+'


def find_footprint(world_src):
    """Locate the painted r1_reserved_footprint marker in the hospital world."""
    for _, _, block in split_top_level(world_src.split("\n")
                                       and world_src):
        pass
    return None


def _top_blocks(src):
    lines = src.split("\n")
    out, depth, start = [], 0, None
    for i, ln in enumerate(lines):
        if depth == 0 and re.match(r'^(DEF \S+ )?[A-Z][A-Za-z0-9]*\s*\{', ln):
            start = i
        depth += ln.count("{") - ln.count("}")
        if depth == 0 and start is not None:
            out.append((start, i, lines[start:i + 1]))
            start = None
    return out, lines


def locate_footprint(hospital_src):
    for a, b, block in _top_blocks(hospital_src)[0]:
        txt = "\n".join(block)
        if 'r1_reserved_footprint' in txt:
            t = re.search(r'translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM), txt)
            s = re.search(r'size\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM), txt)
            return ([float(v) for v in t.groups()],
                    [float(v) for v in s.groups()], a, b)
    return None


# The order set R1 runs in the integrated world.
#
# team8's demo queues five orders / twelve line items, which is the right
# scenario for exercising R1 on its own. Downstream it is not: every strip R1
# picks now falls into R2's hopper, R2 holds 3x3 containers at
# ITEMS_PER_CONTAINER = 1, and the four it spawns at boot are full after four
# strips. The fifth arrives with nowhere to go, which R2 correctly treats as a
# fault — losing track of a medicine is not something to shrug off.
#
# So the integrated build runs ONE order, which is also the deliverable you
# asked for: one prescription, end to end. Both items are on tiers that still
# have an arm (MED-104 on tier 3, MED-101 on tier 4). team8's full set is
# copied alongside as orders.full.json; swap the files to get it back, and
# raise ITEMS_PER_CONTAINER or spawn more containers before you do.
PIPELINE_ORDERS = [
    dict(order_id="ORD-1001", patient_id="P-4471", ward="Ward 3",
         items=[["MED-104", 1], ["MED-101", 1]]),
]


def apply_r1_overrides(scratch):
    """Retune R1's config for the integrated world, in the scratch copy only."""
    cfg_path = os.path.join(scratch, "controllers", "r1_controller",
                            "r1_config.py")
    cfg = open(cfg_path).read()

    old = "TRAY_FLOOR_Z = 0.10"
    if old not in cfg:
        raise SystemExit("TRAY_FLOOR_Z moved in r1_config.py — re-check the "
                         "chute geometry before trusting this build.")
    cfg = cfg.replace(old, "TRAY_FLOOR_Z = %.3f" % R1_TRAY_FLOOR_Z, 1)

    cfg += """

# ── Appended by tools/build_merged.py for the integrated pipeline ──────
ACTIVE_TIERS = %r
COORDINATOR_TIER = min(ACTIVE_TIERS)


def tier_is_active(tier):
    return tier in ACTIVE_TIERS


# A tier can only use the chute if it releases ABOVE the chute floor.
for _t in ACTIVE_TIERS:
    _release = TIER_Z[_t] + Z_RELEASE
    if _release <= TRAY_FLOOR_Z:
        raise RuntimeError(
            "tier %%d releases at %%.3f m but the chute floor is %%.3f m — it "
            "cannot deliver. Lower TRAY_FLOOR_Z or drop this tier from "
            "ACTIVE_TIERS." %% (_t, _release, TRAY_FLOOR_Z))
""" % (R1_ACTIVE_TIERS,)
    open(cfg_path, "w").write(cfg)

    # Coordinator: was hard-coded to tier 0, which we are switching off.
    ctrl_path = os.path.join(scratch, "controllers", "r1_controller",
                             "r1_controller.py")
    ctrl = open(ctrl_path).read()
    old_c = "        if self.tier == 0:"
    if ctrl.count(old_c) != 1:
        raise SystemExit("R1's boot-coordinator test changed shape — re-check "
                         "before voiding any arm.")
    ctrl = ctrl.replace(old_c, "        if self.tier == cfg.COORDINATOR_TIER:")
    ctrl = ctrl.replace('"waiting for tier 1 to seed the queue"',
                        '"waiting for tier %d to seed the queue" '
                        '% (cfg.COORDINATOR_TIER + 1)')
    open(ctrl_path, "w").write(ctrl)
    print("    R1 overrides: active tiers %s (coordinator T%d), "
          "chute floor %.2f m"
          % (R1_ACTIVE_TIERS, min(R1_ACTIVE_TIERS) + 1, R1_TRAY_FLOOR_Z))


def add_merged_flag(node):
    """Tell R1's controller it is running in the merged (NUE) world."""
    if 'controller "r1_controller"' not in node:
        return node
    if 'controllerArgs' in node:
        return node
    return node.replace('  controller "r1_controller"',
                        '  controller "r1_controller"\n'
                        '  controllerArgs [ "--merged-frame" ]', 1)


# R2's footprint in its own frame, from r2_station/config.py. The funnel sits
# at CONVEYOR_X_MIN, i.e. exactly on the body's -X edge, which is what lets the
# station tuck up against the rack without the two intersecting.
R2_LOCAL_X = (-0.455, 0.470)       # funnel rim .. GANTRY_X_MAX
R2_LOCAL_Z = (-0.150, 0.150)
R2_FUNNEL_LOCAL = (-0.345, 0.595)  # FUNNEL_X, FUNNEL_Y
R2_YAW_DEG = -90.0                 # long axis along +Z, funnel facing the rack
R2_CLEARANCE = 0.06                # m of daylight between rack and station

# Manual nudge, applied after the funnel is placed under the chute. The
# computed pose is geometrically correct; whether the station actually clears
# the rack's end uprights is the one thing a bounding box cannot settle and a
# human glance can. If it looks tight in Webots, move it here — (dx, dz) metres.
R2_NUDGE = (0.0, 0.230)
#            ^^^^^  Ganesh moved R2 by hand to z = 10.70 on 10 Sep. Recorded
# here so a rebuild reproduces it instead of quietly putting the station back.
#
# NOTE THE CONSEQUENCE: the funnel is placed under R1's release point BEFORE
# this nudge, so a 0.230 m nudge moves it 0.230 m off that point. With R1
# switched off that costs nothing. When R1 comes back, either the nudge goes
# to zero or R1's release has to move to meet it -- the build prints the
# residual miss below so it cannot be forgotten.


# Where place_r2_under_chute actually put the station. The chute has to span
# from R1's release point to R2's funnel, and both ends have to come from the
# same numbers that positioned the two machines -- a chute computed from a
# stale copy of either is a chute the strips slide straight past.
PLACEMENT = {}


def _yaw_xz(yaw, lx, lz):
    c, s = math.cos(yaw), math.sin(yaw)
    return (lx * c + lz * s, -lx * s + lz * c)


def place_r2_under_chute(hosp, r1_nodes):
    """Move R2 so its funnel mouth sits directly beneath R1's chute exit.

    Solved rather than eyeballed, because the two are perpendicular: R1's rack
    is long in Z and R2 is long in X, and the chute sits at the rack's Z edge.
    Put the funnel under the chute naively and the station intersects the rack.

    R2 is yawed so its body extends AWAY from the rack, with the funnel on the
    leading edge. The clearance is then asserted, not assumed.
    """
    chute = next((n for n in r1_nodes if "DROP_CHUTE" in n.split("\n")[0]), None)
    if chute is None:
        raise SystemExit("no DROP_CHUTE in the converted R1 nodes")
    m = re.search(r'^\s{2}translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM),
                  chute, re.M)
    cx, cy, cz = [float(v) for v in m.groups()]

    yaw = math.radians(R2_YAW_DEG)
    fx, fz = _yaw_xz(yaw, R2_FUNNEL_LOCAL[0], 0.0)
    tx, tz = cx - fx + R2_NUDGE[0], cz - fz + R2_NUDGE[1]

    # R2's world AABB
    corners = [_yaw_xz(yaw, lx, lz)
               for lx in R2_LOCAL_X for lz in R2_LOCAL_Z]
    r2x = (tx + min(c[0] for c in corners), tx + max(c[0] for c in corners))
    r2z = (tz + min(c[1] for c in corners), tz + max(c[1] for c in corners))

    # R1's world AABB (rack only — the chute is what R2 sits under)
    pts = []
    for n in r1_nodes:
        if "DROP_CHUTE" in n.split("\n")[0]:
            continue
        mm = re.search(r'^\s{2}translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM),
                       n, re.M)
        if mm:
            pts.append([float(v) for v in mm.groups()])
    P = np.array(pts)
    pts_y = pts
    r1x, r1z = (P[:, 0].min(), P[:, 0].max()), (P[:, 2].min(), P[:, 2].max())

    # Height matters, and the check used to ignore it.
    #
    # R2 is not a solid block. The cabinet fills its footprint from the floor to
    # the rail, but the funnel is a lip that overhangs toward the rack between
    # y = 0.455 and 0.595 with nothing above or below it. Comparing footprints
    # alone made the funnel's overhang read as an intersection with the rack's
    # end uprights, which stand at y = 0.98 — two parts that pass each other
    # with half a metre of air in between.
    #
    # A check that cries wolf is worse than no check: the last two builds
    # printed this warning and it was ignored, which is exactly what you want
    # not to happen the day it is real.
    R2_PARTS = [("cabinet", (-0.230, R2_LOCAL_X[1]), (0.000, 0.642)),
                ("funnel", (R2_LOCAL_X[0], -0.235), (0.455, 0.595))]
    clashes = []
    for name, lx_span, y_span in R2_PARTS:
        cs = [_yaw_xz(yaw, lx, lz) for lx in lx_span for lz in R2_LOCAL_Z]
        px = (tx + min(c[0] for c in cs), tx + max(c[0] for c in cs))
        pz = (tz + min(c[1] for c in cs), tz + max(c[1] for c in cs))
        for p in pts_y:
            if (px[0] <= p[0] <= px[1] and pz[0] <= p[2] <= pz[1]
                    and y_span[0] <= p[1] <= y_span[1]):
                clashes.append((name, p))

    PLACEMENT.update(tx=tx, tz=tz, yaw=yaw,
                     funnel=(tx + fx, R2_FUNNEL_LOCAL[1], tz + fz))

    gap_z = r2z[0] - r1z[1]
    overlap_x = min(r1x[1], r2x[1]) - max(r1x[0], r2x[0])
    print("[3b] R2 -> (%.3f, %.3f) yaw %.0f deg; funnel under chute (%.3f, %.3f)"
          % (tx, tz, R2_YAW_DEG, cx, cz))
    print("     rack  x %.2f..%.2f  z %.2f..%.2f" % (r1x + r1z))
    print("     R2    x %.2f..%.2f  z %.2f..%.2f" % (r2x + r2z))
    print("     gap in Z between rack and station: %+.3f m" % gap_z)
    print("     funnel mouth Y %.3f, chute floor Y %.3f -> %.0f mm free fall"
          % (R2_FUNNEL_LOCAL[1], R1_TRAY_FLOOR_Z,
             (R1_TRAY_FLOOR_Z - R2_FUNNEL_LOCAL[1]) * 1000))
    nudge = math.hypot(*R2_NUDGE)
    if nudge > 1e-9:
        mouth = 0.110
        print("     R2_NUDGE %+.3f, %+.3f applied by hand -> the funnel now "
              "sits %.0f mm from R1's release point"
              % (R2_NUDGE[0], R2_NUDGE[1], nudge * 1000))
        print("     mouth radius %.0f mm, so R1 %s"
              % (mouth * 1000,
                 "still lands in it" if nudge <= mouth else
                 "MISSES it entirely -- harmless while R1 is switched off, "
                 "but the handover is broken until the nudge goes back to 0 "
                 "or R1's release moves"))
    if clashes:
        print("     WARNING: %d R1 part(s) sit inside R2:" % len(clashes))
        for name, p in clashes[:4]:
            print("        %s <- R1 node at (%.3f, %.3f, %.3f)"
                  % (name, p[0], p[1], p[2]))
        print("     Shift the rack, or nudge R2 with R2_NUDGE.")
    elif gap_z < 0 and overlap_x > 0:
        print("     footprints overlap %.3f m in Z, but at different heights "
              "-- no part of R1 is inside R2. Checked, not assumed."
              % (-gap_z))
    else:
        print("     clear by %.3f m in Z" % gap_z)

    blk = re.search(r'^R2SortingStation \{[\s\S]*?^\}', hosp, re.M)
    if blk is None:
        raise SystemExit("no R2SortingStation node in the hospital world")
    old = blk.group(0)
    new = re.sub(r'^  translation\s+.*$',
                 "  translation %.6g 0 %.6g" % (tx, tz), old, count=1, flags=re.M)
    new = re.sub(r'^  rotation\s+.*$',
                 "  rotation 0 1 0 %.7g" % yaw, new, count=1, flags=re.M)
    if "rotation" not in new:
        new = new.replace("R2SortingStation {",
                          "R2SortingStation {\n  rotation 0 1 0 %.7g" % yaw, 1)
    return hosp.replace(old, new, 1)


# Arms outside R1_ACTIVE_TIERS: keep the hardware, or delete it?
#
# Delete it. The prototype has ONE arm, so tiers 1 and 2 are not built and
# never will be — and keeping them as scenery is not free. Measured: ARM_T1
# occupies x 9.730..10.025, y 0.254..0.695, z 8.990..10.290, and R2's funnel
# has to sit at y 0.455..0.595 inside that. The bottom arm's rail runs straight
# through the funnel. That is the "funnel is inside the rack" you saw.
#
# Removing them frees the handover space, drops two Robot nodes from an 8 ms
# world, and makes the sim match the machine being built. The bins and strips
# on those tiers are separate nodes and stay, so the rack still looks like a
# rack — it just has arms only where the prototype has one.
#
# Set this True to get them back as geometry; the funnel then has to move.
R1_KEEP_INACTIVE_ARMS = False


def void_inactive_arm(node):
    """
    Arms outside R1_ACTIVE_TIERS stay as geometry but run nothing.

    `"<none>"` and not `"void"`: there is no controller directory called void,
    so Webots falls back to its `generic` executable and starts a process per
    arm anyway — the exact thing voiding them was supposed to avoid. It also
    prints two "Could not find the controller directory" warnings that read
    like a broken build. `"<none>"` is the documented way to say "no
    controller", and the controllerArgs go with it.
    """
    head = node.split("\n")[0]
    m = re.match(r'DEF ARM_T(\d+) ', head)
    if not m:
        return node
    tier = int(m.group(1)) - 1                 # ARM_T1 is tier 0
    if R1_LIVE and tier in R1_ACTIVE_TIERS:
        return node
    node = node.replace('  controller "r1_controller"',
                        '  controller "<none>"', 1)
    return re.sub(r'^  controllerArgs\s+\[[^\]]*\]\s*$', '', node,
                  count=1, flags=re.M)


# The PROTOs R2 creates at run time with importMFNodeFromString. Since R2022b
# Webots refuses to import a PROTO that the world did not declare IMPORTABLE,
# and the refusal is a console line, not an exception — the controller sees the
# import "succeed" and only getFromDef() returning None gives it away. R2's
# bootstrap does check, so the symptom was an empty deck and a station sitting
# in RECEIVING forever with nowhere to put anything.
IMPORTABLE_PROTOS = ["../protos/MedicineContainer.proto"]


def declare_importable_protos(hosp):
    lines = []
    for path in IMPORTABLE_PROTOS:
        decl = 'IMPORTABLE EXTERNPROTO "%s"' % path
        if decl not in hosp:
            lines.append(decl)
    if not lines:
        return hosp
    # After the last EXTERNPROTO, which is where Webots expects the block.
    last = None
    for m in re.finditer(r'^(?:IMPORTABLE )?EXTERNPROTO .*$', hosp, re.M):
        last = m
    if last is None:
        raise SystemExit("no EXTERNPROTO block in the hospital world")
    at = last.end()
    return hosp[:at] + "\n" + "\n".join(lines) + hosp[at:]


def main():
    r1_dir, weboot = sys.argv[1], sys.argv[2]

    # ── 1. scratch copy of R1, with pipeline overrides, then regenerate ──
    scratch = os.path.join(weboot, ".r1_build")
    if os.path.isdir(scratch):
        shutil.rmtree(scratch)
    shutil.copytree(r1_dir, scratch,
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    apply_r1_overrides(scratch)
    r1_dir = scratch
    print("[1] regenerating R1 from a scratch copy (team8's project untouched)")
    subprocess.run([sys.executable, "tools/generate_world.py"],
                   cwd=r1_dir, check=True, stdout=subprocess.DEVNULL)

    r1_src = open(os.path.join(r1_dir, "worlds", "r1_pharmacy.wbt")).read()
    hospital_path = os.path.join(weboot, "worlds", "hospital_fast.wbt")
    hosp = open(hospital_path).read()

    # ── 2. where does it go? ──────────────────────────────────────────
    fp = locate_footprint(hosp)
    if fp is None:
        raise SystemExit("no r1_reserved_footprint marker in hospital_fast.wbt")
    fp_t, fp_size, _, _ = fp
    print("[2] footprint marker at (%.2f, %.2f) size %.2f x %.2f m"
          % (fp_t[0], fp_t[2], fp_size[0], fp_size[2]))

    yaw = math.radians(YAW_DEG)
    R = R_yaw(yaw) @ R_ENU2NUE

    # Measure the rack with a zero offset, then centre it on the marker.
    probe, _ = convert(r1_src, (0, 0, 0), yaw)
    pts = []
    for blk in probe:
        m = re.search(r'^\s*translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM),
                      blk, re.M)
        if m:
            pts.append([float(v) for v in m.groups()])
    P = np.array(pts)
    cx = (P[:, 0].min() + P[:, 0].max()) / 2.0
    cz = (P[:, 2].min() + P[:, 2].max()) / 2.0
    offset = (fp_t[0] - cx, 0.0, fp_t[2] - cz)

    span_x = P[:, 0].max() - P[:, 0].min()
    span_z = P[:, 2].max() - P[:, 2].min()
    print("    rack spans %.2f (X) x %.2f (Z) x %.2f m tall"
          % (span_x, span_z, P[:, 1].max()))
    fit = span_x <= fp_size[0] and span_z <= fp_size[2]
    print("    fits the marker: %s" % ("yes" if fit else
                                       "NO - overhangs, check by eye"))
    print("    offset %.3f, %.3f, %.3f   yaw %.0f deg"
          % (offset[0], offset[1], offset[2], YAW_DEG))

    # ── 3. convert ────────────────────────────────────────────────────
    nodes, skipped = convert(r1_src, offset, yaw)
    nodes = [add_merged_flag(n) for n in nodes]
    if R1_KEEP_INACTIVE_ARMS:
        nodes = [void_inactive_arm(n) for n in nodes]
    else:
        keep, cut = [], []
        for n in nodes:
            m = re.match(r'DEF ARM_T(\d+) ', n.split("\n")[0])
            (cut if m and int(m.group(1)) - 1 not in R1_ACTIVE_TIERS
             else keep).append(n)
        nodes = keep
        if cut:
            print("    removed %d inactive arm(s) — the prototype has one arm, "
                  "and their rails ran through R2's funnel" % len(cut))
    # The staging tray was the end of R1's line; R2's funnel replaces it, and a
    # tray sitting under the shortened chute would catch the strip instead.
    dropped = [n for n in nodes if "STAGING_TRAY" in n.split("\n")[0]]
    nodes = [n for n in nodes if "STAGING_TRAY" not in n.split("\n")[0]]
    if dropped:
        print("    dropped STAGING_TRAY (R2's funnel is the receiver now)")
    print("[3] converted %d R1 nodes to NUE (dropped %d world-level nodes)"
          % (len(nodes), len(skipped)))

    # ── 3b. put R2's funnel under R1's chute ──────────────────────────
    hosp = place_r2_under_chute(hosp, nodes)

    # ...and then take the chute out. It is the ONLY R1 node that reaches into
    # R2's footprint — measured, not assumed: every other R1 part stops short
    # of z = 10.10 while R2 begins at 10.12. The 9.5 cm intersection the
    # clearance check kept warning about was entirely this tube passing through
    # R2's hopper, and on screen it read as the two machines merged into one.
    #
    # Nothing is lost by removing it. R1's arm releases at TRAY_FLOOR_Z either
    # way; the chute was a guide tube down to a staging tray that no longer
    # exists. R2's funnel mouth is now 220 mm across and catches the strip
    # directly, which is what the R2 design sketch draws.
    chuted = [n for n in nodes if "DROP_CHUTE" in n.split("\n")[0]]
    nodes = [n for n in nodes if "DROP_CHUTE" not in n.split("\n")[0]]
    if chuted:
        # Leave a marker behind. The handover point was only ever recorded as
        # "wherever the chute node happens to be", and deleting the chute would
        # have deleted the one thing the geometry tests anchor on. An empty
        # Transform renders nothing and costs nothing.
        m = re.search(r'^\s{2}translation\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM),
                      chuted[0], re.M)
        dx, dy, dz = [float(v) for v in m.groups()]
        nodes.append('DEF R1_DROP_POINT Transform {\n'
                     '  translation %.6g %.6g %.6g\n'
                     '  children [\n  ]\n}' % (dx, dy, dz))
        print("    dropped DROP_CHUTE (R2's funnel catches the strip directly);"
              "\n        left DEF R1_DROP_POINT at (%.3f, %.3f, %.3f)"
              % (dx, dy, dz))

    # ── 3c. the transfer chute ────────────────────────────────────────
    #
    # R1's rail stops short of R2's funnel by more than the funnel is wide, so
    # aiming cannot fix the handover; the gap has to be bridged. This is the
    # part R1's own config always assumed existed (CHUTE_X / CHUTE_INNER /
    # CHUTE_SPEED and a guided descent) and that was deleted from this world
    # only because it occupied R2's old position.
    span = R1_CHUTE_INNER[1] - 0.07
    fan = [-span / 2.0 + i * (span / 3.0) for i in range(4)]
    chute = handover.Chute(
        release_xz=(R1_CHUTE_Y + offset[0], R1_CHUTE_X + offset[2]),
        fan_x=fan, funnel=PLACEMENT["funnel"])
    print("[3c] R1 -> R2 transfer chute")
    print(chute.report())
    if chute.problems():
        raise SystemExit(
            "the transfer chute cannot be built as specified:\n  - "
            + "\n  - ".join(chute.problems())
            + "\nMove R2 (R2_NUDGE) or adjust tools/handover.py.")
    nodes.append(chute.solid())

    # ── 4. splice into the hospital world ─────────────────────────────
    hosp = declare_importable_protos(hosp)

    if 'basicTimeStep' in hosp:
        hosp = re.sub(r'basicTimeStep\s+\d+', 'basicTimeStep 8', hosp)
    else:
        hosp = hosp.replace('WorldInfo {', 'WorldInfo {\n  basicTimeStep 8', 1)

    # R2 is animated for the pipeline build. It was "void" in the R1+R3-only
    # deliverable because it had never been run in Webots; that is now a thing
    # we want to see move, so its controller is on. Set R2_CONTROLLER to "void"
    # to take it back out of the picture while debugging something else.
    hosp = hosp.replace("R2SortingStation {",
                        'R2SortingStation {\n  controller "%s"' % R2_CONTROLLER, 1)

    if not R3_LIVE:
        # Same reasoning as void_inactive_arm: "<none>", never "void".
        hosp = re.sub(r'(DEF R3_DELIVERY SkidBot \{(?:.|\n)*?)  controller '
                      r'"r3_nav"', r'\1  controller "<none>"', hosp, count=1)
    print("[3d] live: R1 %s, R3 %s, R2 running %s"
          % ("on" if R1_LIVE else "OFF", "on" if R3_LIVE else "OFF",
             R2_CONTROLLER))

    banner = ("\n# " + "=" * 68 +
              "\n# R1 picking rack - generated by tools/build_merged.py"
              "\n# Authored in ENU (Z-up), lifted into this NUE world by a -90 deg"
              "\n# rotation about X, then yawed %.0f deg onto the reserved footprint."
              "\n# DO NOT HAND-EDIT: re-run build_merged.py instead.\n# %s\n"
              % (YAW_DEG, "=" * 68))
    merged = hosp.rstrip("\n") + "\n" + banner + "\n".join(nodes) + "\n"

    out_world = os.path.join(weboot, "worlds", "hospital_r1_r3.wbt")
    open(out_world, "w").write(merged)
    print("[4] wrote %s  (%d lines, basicTimeStep 8)"
          % (out_world, merged.count("\n")))

    # ── 5. controller + generated frame adapter ───────────────────────
    dst_ctrl = os.path.join(weboot, "controllers", "r1_controller")
    if os.path.isdir(dst_ctrl):
        shutil.rmtree(dst_ctrl)
    shutil.copytree(os.path.join(r1_dir, "controllers", "r1_controller"),
                    dst_ctrl, ignore=shutil.ignore_patterns("__pycache__"))

    # R1 ships runtime.ini with COMMAND = /usr/bin/python3. That path does not
    # exist on Windows, and Webots would fail to start the controller with a
    # message that says nothing about the cause. Removing it lets Webots use
    # its configured Python, which is what the rest of this project already
    # runs on.
    rt = os.path.join(dst_ctrl, "runtime.ini")
    if os.path.exists(rt):
        os.remove(rt)

    Rinv = R.T
    with open(os.path.join(dst_ctrl, "r1_frame.py"), "w") as fh:
        fh.write(FRAME_TEMPLATE % dict(
            yaw=YAW_DEG,
            R="\n".join("    [%.17g, %.17g, %.17g]," % tuple(r) for r in R),
            Rinv="\n".join("    [%.17g, %.17g, %.17g]," % tuple(r) for r in Rinv),
            ox=offset[0], oy=offset[1], oz=offset[2],
            entry="\n".join("    [%.6f, %.6f, %.6f]," % tuple(q)
                            for q in chute.entry()),
            tail="\n".join("    [%.6f, %.6f, %.6f]," % tuple(q)
                           for q in chute.tail())))
    patch_controller(dst_ctrl)
    print("[5] copied r1_controller, generated r1_frame.py + the\n    handover path, patched %d sites" % len(PATCHES))

    # ── 6. data ───────────────────────────────────────────────────────
    dst_data = os.path.join(weboot, "data")
    os.makedirs(dst_data, exist_ok=True)
    for f in ("pharmacy.db", "bin_map.json", "orders.json"):
        src = os.path.join(r1_dir, "data", f)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(dst_data, f))

    # team8's set, preserved, then replaced by the pipeline order.
    full = os.path.join(dst_data, "orders.json")
    if os.path.exists(full):
        shutil.copy2(full, os.path.join(dst_data, "orders.full.json"))
    with open(full, "w") as fh:
        json.dump(PIPELINE_ORDERS, fh, indent=2)
    n_items = sum(len(o["items"]) for o in PIPELINE_ORDERS)
    print("[6] copied data/ (R1 resolves it as <project>/data)")
    print("    orders.json -> %d order(s), %d line item(s); team8's set kept "
          "as orders.full.json" % (len(PIPELINE_ORDERS), n_items))
    print("\ndone. Open worlds/hospital_r1_r3.wbt in Webots.")


# ── the four frame-sensitive sites ────────────────────────────────────
#
# Each patch asserts its exact original text is present. If team8 edits any of
# these lines upstream, this build FAILS rather than quietly leaving R1 writing
# ENU coordinates into a NUE world — which would look like a physics bug and
# would be hunted in entirely the wrong place.

PATCHES = [
    ("arm.py",
     "import r1_frame  # generated by tools/build_merged.py\n",
     None),

    ("arm.py",
     """            tf.setSFVec3f([x, y, self.base_z + z + dz])
            rf.setSFRotation([0.0, 0.0, 1.0, yaw])""",
     """            tf.setSFVec3f(r1_frame.to_world([x, y, self.base_z + z + dz]))
            rf.setSFRotation(r1_frame.yaw_to_world_rotation(yaw))"""),

    ("arm.py",
     """        x, y, z = tf.getSFVec3f()
        while z > world_z:
            z = max(world_z, z - step)
            tf.setSFVec3f([x, y, z])""",
     """        x, y, z = r1_frame.from_world(tf.getSFVec3f())
        while z > world_z:
            z = max(world_z, z - step)
            tf.setSFVec3f(r1_frame.to_world([x, y, z]))"""),

    ("r1_controller.py",
     "import r1_frame  # generated by tools/build_merged.py\n",
     None),

    ("r1_controller.py",
     """        t = node.getField("translation").getSFVec3f()
        return t[0], t[1]""",
     """        t = r1_frame.from_world(node.getField("translation").getSFVec3f())
        return t[0], t[1]"""),

    # ── the handover ──────────────────────────────────────────────────
    #
    # R1's rail stops more than a funnel-width short of R2, so the strip has to
    # travel the last stretch on a chute. Walking it along world waypoints is
    # the same trick lower_carried_to already uses and for the same reason: a
    # free 20 g strip moves 40 mm per 8 ms tick and tunnels through walls.
    #
    # In R1's own world handover_path() returns None and the original descent
    # to the staging tray runs unchanged, so team8's suite is untouched.
    ("arm.py",
     """        self._chute_mode = False
        return True


# The controller was written against a Cartesian gantry""",
     """        self._chute_mode = False
        return True

    def carry_along(self, path, speed=None):
        \"\"\"Walk the carried strip through a list of WORLD waypoints.

        Used for the R1 -> R2 transfer chute, whose far end belongs to another
        robot: expressing that path in world coordinates is the only way for
        the two to agree about where the strip has to go.
        \"\"\"
        if self._carried is None:
            return True
        speed = speed or cfg.CHUTE_SPEED
        self._chute_mode = True
        node, tf, rf, _dz = self._carried
        step = speed * (self.timestep / 1000.0)
        here = list(tf.getSFVec3f())
        for target in path:
            while True:
                d = [target[i] - here[i] for i in range(3)]
                gap = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
                arrived = gap <= step
                here = (list(target) if arrived else
                        [here[i] + d[i] / gap * step for i in range(3)])
                tf.setSFVec3f(here)
                node.resetPhysics()
                if self.step() == -1:
                    self._chute_mode = False
                    return False
                if arrived:
                    break
        self._chute_mode = False
        return True


# The controller was written against a Cartesian gantry"""),

    ("r1_controller.py",
     """        self._set_state("CHUTE", "descending to the staging tray")
        landing = (cfg.TRAY_FLOOR_Z + 0.006
                   + medicine["thickness_m"] / 2.0
                   + 0.004 * (slot_index % 3))
        if not self.arm.lower_carried_to(landing):
            return False""",
     """        path = r1_frame.handover_path(slot_index)
        if path is not None:
            self._set_state("CHUTE", "down the transfer chute into R2's funnel")
            if not self.arm.carry_along(path):
                return False
        else:
            self._set_state("CHUTE", "descending to the staging tray")
            landing = (cfg.TRAY_FLOOR_Z + 0.006
                       + medicine["thickness_m"] / 2.0
                       + 0.004 * (slot_index % 3))
            if not self.arm.lower_carried_to(landing):
                return False"""),
]


def patch_controller(ctrl_dir):
    for fname, old, new in PATCHES:
        path = os.path.join(ctrl_dir, fname)
        src = open(path).read()
        if new is None:
            # an import line: insert after the last top-level import
            if old in src:
                continue
            lines = src.split("\n")
            last = max(i for i, l in enumerate(lines[:80])
                       if l.startswith(("import ", "from ")))
            lines.insert(last + 1, old.rstrip("\n"))
            open(path, "w").write("\n".join(lines))
            continue
        if src.count(old) != 1:
            raise SystemExit(
                "PATCH FAILED in %s: expected exactly one occurrence of:\n%s\n"
                "Found %d. R1 changed upstream - re-check the frame sites before "
                "trusting this build." % (fname, old, src.count(old)))
        open(path, "w").write(src.replace(old, new))


FRAME_TEMPLATE = '''"""
r1_frame.py — GENERATED by tools/build_merged.py. Do not edit.
===============================================================

R1 is authored in ENU (Z-up). The merged hospital world is NUE (Y-up), and the
rack is yawed %(yaw).0f degrees onto its reserved footprint.

R1 touches world coordinates in exactly four places, all of which go through
this module:

    arm.py            carry update (position + yaw), and the chute descent
    r1_controller.py  ground-truth read, used only to resolve which node to
                      grasp and to score the vision pipeline

Everything else in R1 works in arm-local coordinates and needed no change.

These constants are emitted by the same script that places the rack in the
world, so they cannot disagree with it. If you move the rack, re-run the build;
never edit one of the two by hand.
"""

import math
import sys

# ── Is this the merged world, or R1's own? ────────────────────────────
#
# The same controller has to run in both:
#
#   R1's own r1_pharmacy.wbt   ENU, no offset  -> these functions are identity
#   the merged hospital world  NUE + offset    -> the transform applies
#
# Selected by controllerArgs in the world file, so it is visible where the
# robot is declared rather than hidden in an environment variable. Default is
# identity, which means team8's project and its 95-check suite are untouched.
#
# I learned this the hard way: the first version transformed unconditionally,
# and R1's own end-to-end test went from 12 picks to 0. The transform was
# right; applying it in a world that had not been transformed was not.

MERGED = "--merged-frame" in sys.argv

# world = R @ local + OFFSET
R = [
%(R)s
]
R_INV = [
%(Rinv)s
]
OFFSET = (%(ox).17g, %(oy).17g, %(oz).17g)

# Which world axis is "up". ENU says 2 (Z); NUE says 1 (Y).
UP = 1 if MERGED else 2


def _mul(m, v):
    return [m[0][0]*v[0] + m[0][1]*v[1] + m[0][2]*v[2],
            m[1][0]*v[0] + m[1][1]*v[1] + m[1][2]*v[2],
            m[2][0]*v[0] + m[2][1]*v[1] + m[2][2]*v[2]]


def to_world(p):
    """R1-local (ENU, rack frame) point -> Webots world point (NUE)."""
    if not MERGED:
        return list(p)
    w = _mul(R, list(p))
    return [w[0] + OFFSET[0], w[1] + OFFSET[1], w[2] + OFFSET[2]]


def from_world(p):
    """Webots world point (NUE) -> R1-local (ENU, rack frame) point."""
    if not MERGED:
        return list(p)
    q = [p[0] - OFFSET[0], p[1] - OFFSET[1], p[2] - OFFSET[2]]
    return _mul(R_INV, q)


def yaw_to_world_rotation(yaw):
    """R1 expresses tool yaw as a rotation about its local +Z (its up axis).

    After the lift, local +Z is world +Y, so the same rotation is expressed
    about world +Y. Returned as a Webots axis-angle.
    """
    if not MERGED:
        return [0.0, 0.0, 1.0, yaw]
    axis = _mul(R, [0.0, 0.0, 1.0])
    return [axis[0], axis[1], axis[2], yaw]


# ── the R1 -> R2 handover path ────────────────────────────────────────
#
# WORLD waypoints, emitted by the same build step that places the transfer
# chute in the world, so the two cannot disagree. HANDOVER_ENTRY has one point
# per arm -- R1 fans its four release positions across the chute mouth so two
# strips never land on the same spot -- and HANDOVER_TAIL is the shared run
# down the chute, ending INSIDE R2's funnel capture volume.
#
# In R1's own world there is no R2, so this is unused and R1 keeps its original
# behaviour of lowering to the staging tray.

HANDOVER_ENTRY = [
%(entry)s
]

HANDOVER_TAIL = [
%(tail)s
]


def handover_path(slot_index):
    """The world path for this arm's strip, or None in R1's own world."""
    if not MERGED or not HANDOVER_ENTRY:
        return None
    return ([list(HANDOVER_ENTRY[slot_index %% len(HANDOVER_ENTRY)])]
            + [list(p) for p in HANDOVER_TAIL])


def world_up(p):
    """The height component of a world point, whichever axis that is."""
    return p[UP]


def with_world_up(p, height):
    q = list(p)
    q[UP] = height
    return q
'''


if __name__ == "__main__":
    main()
