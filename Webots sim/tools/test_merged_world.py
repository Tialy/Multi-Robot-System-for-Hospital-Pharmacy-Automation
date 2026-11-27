#!/usr/bin/env python3
"""
test_merged_world.py — check hospital_r1_r3.wbt without opening Webots.

    python3 tools/test_merged_world.py

Webots will not tell you the world is subtly wrong; it will just render
something odd. These are the checks that are cheap to automate and expensive to
spot by eye — brace balance, DEF collisions, whether each arm is standing up,
and whether R1 lands inside its footprint and clear of R3's spawn.
"""
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from enu_to_nue import axis_angle_to_matrix                      # noqa: E402

NUM = r'[-+0-9.eE]+'
_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))
    return ok


def top_blocks(src):
    lines = src.split("\n")
    out, depth, start = [], 0, None
    for i, ln in enumerate(lines):
        if depth == 0 and re.match(r'^(DEF \S+ )?[A-Z][A-Za-z0-9]*\s*\{', ln):
            start = i
        depth += ln.count("{") - ln.count("}")
        if depth == 0 and start is not None:
            out.append(lines[start:i + 1])
            start = None
    return out


def field(block, name, n):
    txt = "\n".join(block)
    m = re.search(r'^\s{2}%s\s+' % name + r'\s+'.join([f'({NUM})'] * n), txt, re.M)
    return [float(v) for v in m.groups()] if m else None


def main():
    world = os.path.join(HERE, "..", "worlds", "hospital_r1_r3.wbt")
    src = open(world).read()
    blocks = top_blocks(src)

    print("\n1. Structure")
    check("braces balanced", src.count("{") == src.count("}"),
          f"{src.count('{')} open / {src.count('}')} close")
    check("exactly one WorldInfo", sum(1 for b in blocks if b[0].startswith("WorldInfo")) == 1)
    check("coordinateSystem is NUE", 'coordinateSystem "NUE"' in src)
    check("basicTimeStep is 8 (R1's requirement)",
          re.search(r'basicTimeStep\s+8\b', src) is not None)
    check("exactly one Viewpoint", sum(1 for b in blocks if b[0].startswith("Viewpoint")) == 1)

    # Which robots are switched on? The world is deliberately run in more than
    # one configuration — everything live for an integration run, R1 and R3 off
    # while R2's gantry is being worked on — and a check that asserts one of
    # those is the only valid state just produces red noise in the other.
    r1_live = 'controller "r1_controller"' in src
    r3_live = 'controller "r3_nav"' in src
    mode = ("full pipeline" if r1_live and r3_live else
            "R2 focus — R1 %s, R3 %s" % ("on" if r1_live else "OFF",
                                         "on" if r3_live else "OFF"))
    print("\n   world configuration: %s" % mode)

    print("\n2. Both robots present")
    arms = [b for b in blocks if b[0].startswith("DEF ARM_T")]
    check("only the prototype's arms are present", len(arms) == 2, f"{len(arms)}")
    # The prototype has ONE arm and it reaches the upper shelves, so tiers 1
    # and 2 are geometry only. Tier 3 also inherits the boot-coordinator role
    # that tier 1 used to hold.
    live, void = [], []
    for b in arms:
        t = int(re.match(r'DEF ARM_T(\d+)', b[0]).group(1))
        (void if 'controller "<none>"' in "\n".join(b) else live).append(t)
    # The inactive arms are removed, not voided: their rails ran through the
    # space R2's funnel needs, and the prototype has one arm anyway.
    if r1_live:
        check("the arms present are the top two tiers", sorted(live) == [3, 4],
              f"live={sorted(live)}")
        check("no inactive arm hardware left in the world", not void,
              f"void={sorted(void)}")
    else:
        check("R1 is switched off on purpose, and both arms are off together",
              not live, "off=%s" % sorted(void))
    check("every live arm gets --merged-frame",
          all('--merged-frame' in "\n".join(b) for b in arms
              if 'controller "<none>"' not in "\n".join(b)))
    check("24 bins", sum(1 for b in blocks if b[0].startswith("DEF BIN_")) == 24)
    check("drop chute removed — it was the only R1 part inside R2",
          not any("DROP_CHUTE" in b[0] for b in blocks))
    check("the handover point is still recorded",
          any("R1_DROP_POINT" in b[0] for b in blocks))
    check("staging tray removed — R2's funnel is the receiver",
          not any("STAGING_TRAY" in b[0] for b in blocks))
    strips = [b for b in blocks if b[0].startswith("DEF STRIP_")]
    check("medicine strips present", len(strips) >= 24, f"{len(strips)}")
    r3 = [b for b in blocks if "R3_DELIVERY" in b[0]]
    check("R3 delivery robot present", len(r3) == 1)
    check("R3 %s" % ("still runs r3_nav" if r3_live
                     else "is switched off on purpose"),
          (('controller "r3_nav"' in "\n".join(r3[0])) if r3_live
           else ('controller "<none>"' in "\n".join(r3[0]))) if r3 else False)

    print("\n3. DEF name collisions")
    defs = [b[0].split()[1] for b in blocks if b[0].startswith("DEF ")]
    dupes = {d for d in defs if defs.count(d) > 1}
    check("no duplicate DEF names", not dupes, f"{sorted(dupes)[:4]}" if dupes else f"{len(defs)} unique")

    print("\n4. Geometry — is R1 standing up?")
    # Each arm's local +Z (its authoring 'up') must land on world +Y.
    worst = 0.0
    for b in arms:
        r = field(b, "rotation", 4)
        m = axis_angle_to_matrix(*r)
        up = m @ np.array([0.0, 0.0, 1.0])
        worst = max(worst, float(np.linalg.norm(up - np.array([0.0, 1.0, 0.0]))))
    check("every arm has local up mapped to world +Y", worst < 1e-6,
          f"worst deviation {worst:.2e}")

    ys = [field(b, "translation", 3)[1] for b in arms]
    check("arms at distinct heights", len(set(round(y, 3) for y in ys)) == len(ys),
          " / ".join(f"{y:.2f}" for y in sorted(ys)))
    check("lowest arm above the floor", min(ys) > 0.05, f"{min(ys):.3f} m")

    print("\n5. Placement")
    fp = next((b for b in blocks if "r1_reserved_footprint" in "\n".join(b)), None)
    ft = field(fp, "translation", 3)
    # the marker's size lives inside geometry Box { ... }, not at depth 1
    m = re.search(r'size\s+(%s)\s+(%s)\s+(%s)' % (NUM, NUM, NUM), "\n".join(fp))
    fs = [float(v) for v in m.groups()]
    r1_pts = np.array([field(b, "translation", 3) for b in blocks
                       if b[0].startswith(("DEF ARM_T", "DEF BIN_", "DEF STRIP_"))
                       and field(b, "translation", 3)])
    inx = (r1_pts[:, 0].min() >= ft[0] - fs[0] / 2 - 0.15
           and r1_pts[:, 0].max() <= ft[0] + fs[0] / 2 + 0.15)
    inz = (r1_pts[:, 2].min() >= ft[2] - fs[2] / 2 - 0.15
           and r1_pts[:, 2].max() <= ft[2] + fs[2] / 2 + 0.15)
    check("R1 sits inside its reserved footprint", inx and inz,
          f"x {r1_pts[:,0].min():.2f}..{r1_pts[:,0].max():.2f}, "
          f"z {r1_pts[:,2].min():.2f}..{r1_pts[:,2].max():.2f}")

    r3t = field(r3[0], "translation", 3)
    d = min(math.hypot(p[0] - r3t[0], p[2] - r3t[2]) for p in r1_pts)
    check("R1 is clear of R3's spawn point", d > 1.0, f"nearest R1 part {d:.2f} m away")

    print("\n5b. R1 -> R2 handover — the transfer chute")
    drop = next(b for b in blocks if "R1_DROP_POINT" in b[0])
    ct = field(drop, "translation", 3)
    r2b = next(b for b in blocks if b[0].startswith("R2SortingStation"))
    r2t, r2r = field(r2b, "translation", 3), field(r2b, "rotation", 4)
    yaw = r2r[3] if r2r[1] > 0 else -r2r[3]
    c, s_ = math.cos(yaw), math.sin(yaw)
    # Read from R2's config, not copied. These moved once already and a
    # hand-copy here would have gone on asserting the old handover was fine.
    sys.path.insert(0, os.path.join(HERE, "..", "controllers", "r2_station"))
    sys.path.insert(0, os.path.join(HERE, "..", "controllers", "r1_controller"))
    import config as R2C                                          # noqa: E402
    import r1_config as R1C                                       # noqa: E402
    import handover as HO                                         # noqa: E402
    import build_merged as BM                                     # noqa: E402
    funnel = (r2t[0] + R2C.FUNNEL_X * c, R2C.FUNNEL_Y,
              r2t[2] - R2C.FUNNEL_X * s_)
    miss = math.hypot(ct[0] - funnel[0], ct[2] - funnel[2])

    # R1's rail cannot reach the funnel, which is WHY there is a chute. Assert
    # the reason, so that if R2 ever moves back within reach someone is told
    # the chute is now redundant rather than leaving it there forever.
    reach_z = R1C.X_RANGE[1] + 9.58
    check("R1 genuinely cannot reach the funnel — the chute is load-bearing",
          funnel[2] - reach_z > R2C.FUNNEL_CAPTURE_R,
          "rail stops at z %.3f, funnel at %.3f, short by %.0f mm vs a "
          "%.0f mm capture radius"
          % (reach_z, funnel[2], (funnel[2] - reach_z) * 1000,
             R2C.FUNNEL_CAPTURE_R * 1000))
    check("the transfer chute is in the world",
          any("R1_R2_CHUTE" in b[0] for b in blocks),
          "R1 releases %.0f mm from the funnel axis" % (miss * 1000))

    # build_merged mirrors three of R1's constants so it can place the chute
    # without importing the whole controller. If team8 moves one upstream, the
    # chute would end up under nothing.
    mirrored = [("CHUTE_X", BM.R1_CHUTE_X, R1C.CHUTE_X),
                ("CHUTE_Y", BM.R1_CHUTE_Y, R1C.CHUTE_Y),
                ("CHUTE_INNER", BM.R1_CHUTE_INNER, R1C.CHUTE_INNER),
                ("TRAY_FLOOR_Z", BM.R1_TRAY_FLOOR_Z, R1C.TRAY_FLOOR_Z)]
    drift = ["%s %r vs %r" % m for m in mirrored if m[1] != m[2]]
    check("build_merged's copy of R1's handover constants still matches "
          "r1_config", not drift, str(drift))

    # Rebuild the chute from the world's own numbers and check it works.
    ch = HO.from_world(src, R2C, R1C)
    check("the chute geometry is sound", not ch.problems(),
          "; ".join(ch.problems()) if ch.problems() else
          "run %.0f mm at %.0f deg" % (ch.run * 1000, HO.SLOPE_DEG))

    # Every arm has to end up in the funnel, not just the middle one.
    out = []
    for i in range(4):
        p = ch.path(i)[-1]
        d = math.hypot(p[0] - funnel[0], p[2] - funnel[2])
        if not (d <= R2C.FUNNEL_CAPTURE_R
                and R2C.FUNNEL_CAPTURE_Y_LO <= p[1] <= R2C.FUNNEL_CAPTURE_Y_HI):
            out.append("arm %d lands %.0f mm out at y %.3f" % (i, d * 1000, p[1]))
    check("every arm's strip is released inside R2's capture volume", not out,
          str(out) if out else "worst %.0f mm from the axis, capture radius "
          "%.0f mm" % (max(math.hypot(ch.path(i)[-1][0] - funnel[0],
                                      ch.path(i)[-1][2] - funnel[2])
                           for i in range(4)) * 1000,
                       R2C.FUNNEL_CAPTURE_R * 1000))

    # The chute must be scenery. Webots crashed the first time a strip touched
    # it, because it had a collision shell and the supervisor was teleporting a
    # 20 g dynamic body 5 mm inside it once per tick. Same rule as R2's belt:
    # what the supervisor drives, the solver must not also own.
    chute_node = next(b for b in blocks if "R1_R2_CHUTE" in b[0])
    body = "\n".join(l.split("#")[0] for l in chute_node)
    check("the chute has no collision shell", "boundingObject" not in body)
    check("the chute has no physics", "physics" not in body)

    # ...and the path still has to clear it visually, measured against the
    # strip R1 ACTUALLY carries. The first version of this check used R2's
    # STRIP_SIZE (2 mm thick), which describes the strips R2 spawns, not the
    # nodes R1 picks up -- so it passed with 8 mm of clearance under a 26 mm
    # strip. Read the real one out of the world.
    strip = next(b for b in blocks if b[0].startswith("DEF STRIP_"))
    ss = re.search(r'boundingObject Box \{ size\s+(%s)\s+(%s)\s+(%s)'
                   % (NUM, NUM, NUM), "\n".join(strip))
    sx, sy, sz = [float(v) for v in ss.groups()]
    # arm.py sets the carried strip's rotation to [0, 1, 0, yaw]; a rotation
    # about Y leaves the strip's local Y vertical, whatever the yaw.
    half_h = sy / 2.0
    check("the chute is built for the strip R1 actually carries",
          abs(HO.STRIP_HALF_H - half_h) < 1e-6,
          "world says %.0f mm tall (half %.1f mm), handover.py assumes "
          "half %.1f mm" % (sy * 1000, half_h * 1000, HO.STRIP_HALF_H * 1000))

    sunk = []
    for i in range(4):
        for q in ch.path(i):
            if not (min(ch.z_head, ch.z_lip) <= q[2] <= max(ch.z_head, ch.z_lip)):
                continue
            t = (q[2] - ch.z_head) / (ch.run or 1.0)
            floor_top = (ch.y_head + (ch.y_lip - ch.y_head) * t) + HO.FLOOR_T / 2
            if q[1] - half_h < floor_top:
                sunk.append("arm %d at z %.3f sits %.1f mm into the floor"
                            % (i, q[2], (floor_top - (q[1] - half_h)) * 1000))
    check("the carried strip clears the chute floor along the whole run",
          not sunk, str(sunk[:2]) if sunk else "%.1f mm under the strip"
          % ((HO.FLOOR_GAP - HO.FLOOR_T / 2 - half_h) * 1000))

    # The generated path and the drawn chute have to be the same chute.
    frame_path = os.path.join(HERE, "..", "controllers", "r1_controller",
                              "r1_frame.py")
    fsrc = open(frame_path).read()
    # Scope to the two handover blocks: r1_frame also holds the 3x3 rotation
    # and its inverse in the same bracket shape, and matching those too made
    # this report 13 points where 7 were emitted.
    gen = []
    for name in ("HANDOVER_ENTRY", "HANDOVER_TAIL"):
        # the closing bracket is at line start; a bare ']' stops at the
        # first waypoint's own bracket and matches nothing
        m = re.search(r'%s = \[\n(.*?)\n\]' % name, fsrc, re.S)
        if m:
            gen += [[float(v) for v in q]
                    for q in re.findall(r'\[(%s), (%s), (%s)\],'
                                        % (NUM, NUM, NUM), m.group(1))]
    want = ch.entry() + ch.tail()
    same = (len(gen) == len(want)
            and all(abs(a - b) < 1e-4 for g, w in zip(gen, want)
                    for a, b in zip(g, w)))
    check("r1_frame's generated waypoints match the chute in the world", same,
          "%d point(s) emitted" % len(gen))

    # And the chute must not be inside either machine.
    r1_max_z = max(p[2] for p in r1_pts)
    r2_near_z = r2t[2] - 0.455
    check("the chute sits in the gap, touching neither machine",
          ch.z_head > r1_max_z and ch.z_lip < r2t[2],
          "rack ends z %.3f, chute %.3f..%.3f, R2 body from z %.3f"
          % (r1_max_z, ch.z_head, ch.z_lip, r2_near_z))

    fall = ch.y_lip - R2C.FUNNEL_Y
    check("the chute lip clears the funnel rim", 0.0 < fall < 0.10,
          "%.0f mm above the rim" % (fall * 1000))

    print("\n6. Frame adapter")
    sys.path.insert(0, os.path.join(HERE, "..", "controllers", "r1_controller"))
    sys.argv.append("--merged-frame")
    for m in list(sys.modules):
        if m == "r1_frame":
            del sys.modules[m]
    import r1_frame                                              # noqa: E402
    check("adapter is in merged mode", r1_frame.MERGED)
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(2000):
        p = list(rng.uniform(-2, 2, 3))
        q = r1_frame.from_world(r1_frame.to_world(p))
        worst = max(worst, max(abs(a - b) for a, b in zip(p, q)))
    check("to_world / from_world round trip", worst < 1e-9, f"worst {worst:.2e}")
    up = r1_frame.to_world([0, 0, 1])
    origin = r1_frame.to_world([0, 0, 0])
    dv = [a - b for a, b in zip(up, origin)]
    check("R1 'up' maps to world +Y", abs(dv[1] - 1.0) < 1e-9 and abs(dv[0]) < 1e-9,
          f"{[round(v,4) for v in dv]}")

    # ── run-time PROTO imports ────────────────────────────────────────
    # R2 creates its containers with importMFNodeFromString. Since R2022b
    # Webots refuses to import a PROTO the world has not declared IMPORTABLE,
    # and it refuses by printing to the console — the controller sees no
    # exception. The whole station then sits in RECEIVING with an empty deck,
    # which looks like a dead controller and is not one.
    check("MedicineContainer is declared IMPORTABLE",
          'IMPORTABLE EXTERNPROTO "../protos/MedicineContainer.proto"' in src)
    check("the IMPORTABLE declaration precedes WorldInfo",
          src.index("IMPORTABLE EXTERNPROTO") < src.index("WorldInfo {"))

    # ── controller names resolve ──────────────────────────────────────
    # "void" is not a controller. Webots cannot find the directory, warns, and
    # starts its `generic` executable instead — so the arms we switched off
    # still cost a process each, which was the entire point of switching them
    # off. Only names with a directory, or the reserved "<none>", are allowed.
    ctrl_dir = os.path.join(os.path.dirname(HERE), "controllers")
    named = set(re.findall(r'controller\s+"([^"]+)"', src))
    unresolved = sorted(
        n for n in named
        if n not in ("<none>", "<extern>")
        and not os.path.isdir(os.path.join(ctrl_dir, n)))
    check("every controller name resolves to a directory", not unresolved,
          f"{unresolved}" if unresolved else f"{sorted(named)}")
    check("no controller is named \"void\" — it does not exist",
          'controller "void"' not in src)
    # ...including inside the PROTOs. MedicineContainer declared controller
    # "void" as its default, so every container R2 spawned at run time started
    # a generic.exe and printed a warning that read like a broken build.
    proto_void = sorted(
        os.path.basename(p) for p in
        __import__("glob").glob(os.path.join(os.path.dirname(HERE),
                                             "protos", "*.proto"))
        if '"void"' in open(p).read())
    check("no PROTO declares a \"void\" controller either", not proto_void,
          str(proto_void) if proto_void else "3 protos clean")

    # The funnel must not overhang a container slot. It did: a 70 mm mouth at
    # x = -0.230 reached -0.160, and the gantry head needs -0.212 to serve the
    # back row. The gantry could not reach row 0 — the row R2 fills first.
    sys.path.insert(0, os.path.join(HERE, "..", "controllers", "r2_station"))
    import config as _C
    import geometry as _G
    head_half = 0.044 / 2
    blocked = []
    for r in range(_C.R2_GRID_ROWS):
        x, _z = _G.slot_xz(_G.Slot(_G.R2, r, 0))
        if x - head_half < _C.FUNNEL_X + _C.FUNNEL_MOUTH_R:
            blocked.append("row %d" % r)
    check("the funnel overhangs no container slot", not blocked,
          str(blocked) if blocked else
          "funnel edge %+.3f, nearest head edge %+.3f"
          % (_C.FUNNEL_X + _C.FUNNEL_MOUTH_R,
             _G.slot_xz(_G.Slot(_G.R2, 0, 0))[0] - head_half))

    # ── the order set R1 will actually run ────────────────────────────
    # R2 spawns four containers at ITEMS_PER_CONTAINER = 1, so a fifth strip
    # arriving in the hopper has nowhere to go and faults the station. That is
    # correct behaviour; the build must not walk into it.
    orders_path = os.path.join(os.path.dirname(HERE), "data", "orders.json")
    with open(orders_path) as fh:
        orders = json.load(fh)
    n_items = sum(len(o["items"]) for o in orders)
    check("R1's queue fits R2's container capacity", n_items <= 4,
          f"{n_items} line item(s) across {len(orders)} order(s)")

    # ── 7. The conveyor assembly, read out of the PROTO ───────────────
    # Two user-visible faults came from this one block and neither was
    # findable by reading the file: "when the conveyer moves it also moves the
    # containers" and "the base is vertical instead of horizontal". The cause
    # was physics on a part that is driven kinematically -- a 90 g belt on a
    # slider on a hinge, sharing space with 4 dynamic containers, so ODE had
    # to push something and pushed everything.
    #
    # draw_r2 parses the PROTO the way Webots does, joints included, so these
    # are measurements and not restatements of the source.
    print("\n7. The rotating platform and belt")
    sys.path.insert(0, HERE)
    import draw_r2 as _D                                        # noqa: E402
    _root, prims = _D.load()
    conv = [p for p in prims if "turntable" in p.path.lower()]
    check("the conveyor assembly parses", len(conv) >= 6, "%d parts" % len(conv))

    def level(p):
        # A disc is symmetric, so an axis pointing straight down is as level
        # as one pointing straight up. For a Cylinder `axis` is the axis of
        # revolution; `uy` would be the local +Y, which is NOT the same thing
        # in this world -- see CYLINDER_LOCAL_AXIS in draw_r2.
        return _D.classify(p.axis)[0] in ("+Y up", "-Y down")
    plate = [p for p in conv if p.kind == "Cylinder" and p.dims[0] > 0.05]
    check("the turntable plate is a horizontal disc",
          plate and all(level(p) for p in plate),
          ", ".join("%s %.1f deg" % _D.classify(p.axis) for p in plate))

    # The drive roller wants the OPPOSITE: its axis lies across the belt, so
    # it should NOT be level. Reported, not asserted -- the user asked for the
    # disc only, so this stays as it is until they say otherwise.
    roller = [p for p in conv if p.kind == "Cylinder" and p.dims[0] < 0.05]
    if roller and all(level(p) for p in roller):
        print("  NOTE  the belt roller is standing upright (axis %s); a drive "
              "roller should lie across the belt. One line in "
              "gen_r2_conveyor.py, left alone by request."
              % _D.classify(roller[0].axis)[0])
    deck = [p for p in conv if p.kind == "Box" and p.dims[2] > 0.10]
    check("the belt deck is level",
          deck and all(level(p) for p in deck),
          ", ".join("%s %.1f deg" % _D.classify(p.uy) for p in deck))
    tops = [p.origin[1] + p.dims[1] / 2.0 for p in deck]
    check("the belt surface sits at CONVEYOR_Y",
          tops and max(abs(t - _C.CONVEYOR_Y) for t in tops) < 1e-3,
          "belt top %.4f vs CONVEYOR_Y %.4f" % (max(tops or [0]),
                                                _C.CONVEYOR_Y))

    # The kinematic rule, as text, because the drawing cannot see physics.
    proto_src = open(os.path.join(os.path.dirname(HERE), "protos",
                                  "R2SortingStation.proto")).read()
    turn_at = proto_src.find("DEF TURNTABLE ")
    gantry_at = proto_src.find("Gantry structure", turn_at)
    block = proto_src[turn_at:gantry_at if gantry_at > 0 else len(proto_src)]
    body = "\n".join(l.split("#")[0] for l in block.splitlines())
    check("nothing in the conveyor assembly has physics",
          "physics" not in body, body.count("physics"))
    check("nothing in the conveyor assembly has a collision shell",
          "boundingObject" not in body, body.count("boundingObject"))
    # The controller's boot readout asks for these by name.
    for d in ("TURNTABLE_PLATE", "CONVEYOR_BELT"):
        check("the PROTO defines %s for the orientation readout" % d,
              ("DEF %s " % d) in proto_src)

    # The rails are 290 mm long and swing through 76 degrees, so the tightest
    # spot in the whole machine is where their corner passes a gantry post.
    # Nothing here collides -- both parts are kinematic -- so a touch would be
    # visual clipping rather than a physics fault, which is exactly the kind
    # of thing that goes unnoticed until it is in a demo video.
    gap, where = _D.sweep_clearance()
    check("the conveyor sweeps clear of R2's structure", gap > 0.005,
          "%+.1f mm %s" % (gap * 1000, where))

    print("\n" + "=" * 66)
    bad = [n for n, ok in _res if not ok]
    print(f"{len(_res)-len(bad)} / {len(_res)} checks passed")
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
