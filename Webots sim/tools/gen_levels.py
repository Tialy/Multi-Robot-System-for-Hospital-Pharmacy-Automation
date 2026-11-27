#!/usr/bin/env python3
"""
gen_levels.py -- build the five level worlds for the carousel R2.
=================================================================

    python3 tools/gen_levels.py

    worlds/r2_level1.wbt   R2 stands up        (pharmacy room only, R1 off)
    worlds/r2_level2.wbt   R2 moves
    worlds/r2_level3.wbt   R2 sorts            (+ a stand-in box at the dock)
    worlds/r2_level4.wbt   R2 hands to R3      (+ the mini tank)
    worlds/r2_level5.wbt   end to end          (the whole hospital, R1 live)

Levels 1-4 are the pharmacy room cut out of the hospital world: same floor
plan, same R1 rack and chute at the same coordinates, but no external PROTOs,
so they open instantly and work offline. Level 5 is hospital_r1_r3.wbt with
the gantry R2 swapped for the carousel and the old R3 for the mini tank.

hospital_r1_r3.wbt itself is only READ. The gantry world stays as it was.
"""

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_carousel"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_station"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "r1_controller"))

import carousel_config as C          # noqa: E402
import carousel_geometry as G        # noqa: E402
import handover as HO                # noqa: E402

SRC = os.path.join(ROOT, "worlds", "hospital_r1_r3.wbt")
OUT = os.path.join(ROOT, "worlds", "r2_level%d.wbt")


def node_span(src, start):
    """(start, end) of the brace-balanced node beginning at index `start`."""
    depth, j = 0, src.index("{", start)
    while True:
        if src[j] == "{":
            depth += 1
        elif src[j] == "}":
            depth -= 1
            if depth == 0:
                return start, j + 1
        j += 1


def top_node(src, head):
    i = src.index(head)
    return src[slice(*node_span(src, i))]


def look_at(eye, target):
    """Webots Viewpoint orientation: the camera looks along its local +X
    with +Z up (checked against the hospital world's own viewpoint)."""
    f = G.v_unit(G.v_sub(target, eye))
    left = G.v_unit(G.v_cross((0.0, 1.0, 0.0), f))
    up = G.v_cross(f, left)
    return G.m_to_axis_angle(G.m_from_columns(f, left, up))


def viewpoint(eye, target):
    aa = look_at(eye, target)
    return ("Viewpoint {\n  orientation %.6f %.6f %.6f %.6f\n  position %.4f "
            "%.4f %.4f\n  near 0.02\n  follow \"\"\n}" % (aa + tuple(eye)))


def box_solid(name, centre, size, rgb, collide=True):
    bo = ("\n  boundingObject Box { size %.3f %.3f %.3f }" % size) if collide \
        else ""
    return ("Solid {\n  translation %.4f %.4f %.4f\n  children [\n    Shape {\n"
            "      appearance PBRAppearance { baseColor %.2f %.2f %.2f "
            "roughness 0.9 metalness 0 }\n      geometry Box { size %.3f %.3f "
            "%.3f }\n    }\n  ]\n  name \"%s\"%s\n}"
            % (centre + rgb + size + (name, bo)))


# ═══════════════════════════════════════════════════════════════════════
#  pieces cut from the hospital world
# ═══════════════════════════════════════════════════════════════════════

def r1_block(src, live):
    """The R1 rack, its strips and both arms, verbatim; arms off unless live."""
    a = src.index("# ====================================================================\n# R1 picking rack")
    b = src.index("DEF R1_DROP_POINT")
    b = node_span(src, b)[1]
    block = src[a:b]
    if not live:
        block = block.replace('controller "r1_controller"',
                              'controller "<none>"')
        # R1 is scenery here. Its 640x480 cameras would still draw their
        # overlays over the 3D view, so shrink them to thumbnails.
        block = re.sub(r"width 640\n(\s*)height 480",
                       r"width 64\n\1height 48", block)
    return block


def footprint(src):
    i = src.index('name "r1_reserved_footprint"')
    s = src.rfind("\nSolid {", 0, i) + 1
    return src[slice(*node_span(src, s))]


def chute(src):
    import config as R2C             # the station config the chute was built on
    import r1_config as R1C
    ch = HO.from_world(src, R2C, R1C)
    probs = ch.problems()
    if probs:
        raise SystemExit("chute problems: " + "; ".join(probs))
    return ch.solid()


# ═══════════════════════════════════════════════════════════════════════
#  new pieces
# ═══════════════════════════════════════════════════════════════════════

ROOM_WALL = (0.55, 0.78, 0.72)


def room():
    """The pharmacy room: floor, four walls, the door gap on the east side."""
    parts = [
        box_solid("room_floor", (6.45, -0.01, 11.23), (9.2, 0.02, 7.5),
                  (0.86, 0.84, 0.80)),
        box_solid("pharmacy_wall_n", (6.5, 1.2, 7.62), (9.0, 2.4, 0.2),
                  ROOM_WALL),
        box_solid("pharmacy_wall_s", (6.43, 1.2, 14.84), (9.0, 2.4, 0.2),
                  ROOM_WALL),
        box_solid("pharmacy_wall_w", (10.89, 1.2, 11.34), (0.2, 2.4, 7.0),
                  ROOM_WALL),
        box_solid("pharmacy_wall_e_north", (2.02, 1.2, 9.28), (0.2, 2.4, 3.35),
                  ROOM_WALL),
        box_solid("pharmacy_wall_e_south", (1.93, 1.2, 13.9), (0.2, 2.4, 1.85),
                  ROOM_WALL),
    ]
    return "\n".join(parts)


def lights():
    return """Background {
  skyColor [ 0.80 0.84 0.88 ]
}
DirectionalLight {
  direction 0.35 -1 0.45
  intensity 1.1
  castShadows TRUE
}
PointLight {
  location 9.4 2.1 11.6
  intensity 1.3
  radius 6
  attenuation 0 0 1
}"""


def carousel_node(level, extra_args=()):
    args = ", ".join('"%s"' % a for a in ("--level=%d" % level,) + tuple(extra_args))
    t, r = C.STATION_TRANSLATION, C.STATION_ROTATION
    return ("DEF R2 R2Carousel {\n  translation %.3f %.3f %.3f\n  rotation %g %g %g "
            "%.6f\n  controllerArgs [ %s ]\n}" % (t + r + (args,)))


def dock_marks():
    """Floor paint for R3's dock: where its centre stops, and its outline."""
    x, z, yaw = G.dock_pose_world()
    return """Solid {
  translation %.4f 0.001 %.4f
  rotation 0 1 0 %.5f
  children [
    Shape {
      appearance PBRAppearance { baseColor 0.95 0.80 0.10 roughness 1 metalness 0 }
      geometry Box { size %.3f 0.002 %.3f }
    }
    Pose {
      translation 0 0.0005 0
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.86 0.84 0.80 roughness 1 metalness 0 }
          geometry Box { size %.3f 0.002 %.3f }
        }
      ]
    }
  ]
  name "r3_dock_paint"
}""" % (x, z, yaw, C.R3_LENGTH + 0.04, C.R3_WIDTH + 0.04, C.R3_LENGTH,
        C.R3_WIDTH)


def test_container():
    """Level 3's stand-in for R3: the same box, on a stand, at the dock."""
    floor = G.station_to_world((C.DOCK_CONT_X, C.R3_CONT_FLOOR_Y, C.DOCK_CONT_Z))
    yaw = G.wrap(C.DOCK_R3_YAW + C.STATION_YAW)
    L, H, W = C.R3_CONT_OUT
    w = C.R3_CONT_WALL
    inner_h = C.R3_CONT_RIM_Y - C.R3_CONT_FLOOR_Y
    walls = []
    for (dx, dz, sx, sz) in ((L / 2 - w / 2, 0, w, W), (-L / 2 + w / 2, 0, w, W),
                             (0, W / 2 - w / 2, L, w), (0, -W / 2 + w / 2, L, w)):
        walls.append("""    Pose {
      translation %.4f %.4f %.4f
      children [ Shape { appearance USE BOX_APP geometry Box { size %.4f %.4f %.4f } } ]
    }""" % (dx, inner_h / 2.0, dz, sx, inner_h, sz))
    stand_h = C.R3_DECK_Y
    return """DEF %s Solid {
  # Level 3 only: R3's container on a stand, parked exactly where R3's
  # container stops when it docks. Its origin is the inner floor centre.
  translation %.4f %.4f %.4f
  rotation 0 1 0 %.5f
  children [
    Pose {
      translation 0 %.4f 0
      children [ Shape { appearance DEF BOX_APP PBRAppearance { baseColor 0.20 0.45 0.85 roughness 0.6 metalness 0 } geometry Box { size %.4f %.4f %.4f } } ]
    }
%s
    Pose {
      translation 0 %.4f 0
      children [ Shape { appearance PBRAppearance { baseColor 0.35 0.35 0.38 roughness 0.8 metalness 0 } geometry Box { size %.3f %.4f %.3f } } ]
    }
  ]
  name "dock_test_container"
}""" % (C.LEVEL3_CONTAINER_DEF, floor[0], floor[1], floor[2], yaw, -w / 2.0,
        L, w, W, "\n".join(walls), -w - stand_h / 2.0, C.R3_LENGTH * 0.8,
        stand_h, C.R3_WIDTH * 0.8)


def ward_tray(x, z):
    """Where R3 hands the strips over: a small cart, top at 0.20 m. Its
    origin is the middle of the tray top, which is where strips are put."""
    top = 0.20
    return """DEF WARD_TRAY Solid {
  translation %.4f %.4f %.4f
  children [
    Pose {
      translation 0 -0.006 0
      children [ Shape { appearance PBRAppearance { baseColor 0.95 0.95 0.97 roughness 0.5 metalness 0.1 } geometry Box { size 0.26 0.012 0.26 } } ]
    }
    Pose {
      translation 0 -0.006 0.125
      children [ Shape { appearance DEF TRAY_RED PBRAppearance { baseColor 0.85 0.15 0.15 roughness 0.6 metalness 0 } geometry Box { size 0.26 0.03 0.012 } } ]
    }
    Pose {
      translation 0 -0.006 -0.125
      children [ Shape { appearance USE TRAY_RED geometry Box { size 0.26 0.03 0.012 } } ]
    }
    Pose {
      translation 0 %.4f 0
      children [ Shape { appearance PBRAppearance { baseColor 0.6 0.62 0.66 roughness 0.4 metalness 0.8 } geometry Box { size 0.05 %.4f 0.05 } } ]
    }
  ]
  name "ward_tray"
  boundingObject Pose { translation 0 %.4f 0 children [ Box { size 0.26 %.4f 0.26 } ] }
}""" % (x, top, z, -top / 2.0, top - 0.012, -top / 2.0, top)


def r3_node(x, z, yaw, db, route):
    return ("DEF R3_DELIVERY R3MiniTank {\n  translation %.4f %.4f %.4f\n  "
            "rotation 0 1 0 %.5f\n  controllerArgs [ \"--db=%s\" \"--route=%s\" ]\n}"
            % (x, G.R3_ORIGIN_Y + 0.002, z, yaw, db, route))


# R3's skids have to slide, or the tank cannot pivot (see gen_r3_minitank.py)
R3_CONTACT = ('contactProperties [ ContactProperties { material2 "r3_skid" '
              'coulombFriction [ 0.05 ] } ]')


def header(protos, level, info):
    ext = "\n".join('EXTERNPROTO "../protos/%s.proto"' % p for p in protos)
    info_s = " ".join('"%s"' % s.replace('"', "'") for s in info)
    contact = ("\n  " + R3_CONTACT) if "R3MiniTank" in protos else ""
    return """#VRML_SIM R2025a utf8
# GENERATED by tools/gen_levels.py -- do not hand-edit; re-run it instead.

%s

WorldInfo {
  info [ %s ]
  title "R2 carousel -- level %d"
  basicTimeStep %d
  FPS 30
  coordinateSystem "NUE"%s
}""" % (ext, info_s, level, C.CONTROL_PERIOD_MS, contact)


R2_TARGET = G.station_to_world((-0.12, 0.42, 0.0))


def bench(level, info, extra="", protos=("R2Carousel",), eye=None,
          target=R2_TARGET):
    src = open(SRC, encoding="utf-8").read()
    eye = eye or (9.10, 1.02, 11.85)
    parts = [header(protos, level, info), viewpoint(eye, target), lights(),
             room(), footprint(src), r1_block(src, live=False), chute(src),
             carousel_node(level), dock_marks()]
    if extra:
        parts.append(extra)
    return "\n".join(parts) + "\n"


LEVEL_INFO = {
    1: ["LEVEL 1 -- R2 STANDS UP.",
        "Nothing moves. The console prints numbered PASS/FAIL checks:",
        "devices present, R2 where R1 expects it, rotor flat, C1 under the",
        "funnel, R1's release point inside the funnel mouth."],
    2: ["LEVEL 2 -- R2 MOVES.",
        "The stepper brings every compartment under the funnel, then over",
        "the hole, where the servo opens and closes the shutter.",
        "Every move is checked against the scene, not just the sensor."],
    3: ["LEVEL 3 -- R2 SORTS.",
        "Five strips fall exactly where R1 lets go of them, from three",
        "orders mixed together. Each order gets its own compartment.",
        "ORD-A is discharged into the blue box at the dock (R3 stand-in)."],
}


LEVEL_INFO[4] = [
    "LEVEL 4 -- R2 HANDS TO R3.",
    "Three strips, two orders. When an order is staged R2 posts a DELIVER",
    "task; the mini tank docks nose-in, R2 checks it is on the mark, opens",
    "the shutter, and R3 carries the order to the ward tray and returns."]
LEVEL_INFO[5] = [
    "LEVEL 5 -- END TO END.",
    "R1 picks the orders in data/orders.json, walks each strip down the",
    "chute into R2's funnel; R2 sorts by order, stages, calls R3; R3 docks,",
    "loads and delivers to the ward tray outside the pharmacy door.",
    "Everything is logged in data/pharmacy.db (pipeline, tasks, events)."]


def hospital_level5():
    """The whole hospital, gantry R2 -> carousel, SkidBot -> mini tank."""
    src = open(SRC, encoding="utf-8").read()
    w = src
    w = w.replace('EXTERNPROTO "../protos/SkidBot.proto"',
                  'EXTERNPROTO "../protos/R3MiniTank.proto"')
    w = w.replace('EXTERNPROTO "../protos/R2SortingStation.proto"',
                  'EXTERNPROTO "../protos/R2Carousel.proto"')
    a, b = node_span(w, w.index("R2SortingStation {"))
    w = w[:a] + carousel_node(5) + w[b:]
    a, b = node_span(w, w.index("DEF R3_DELIVERY SkidBot {"))
    w = w[:a] + r3_node(7.0, 12.3, 0.0, "data/pharmacy.db", "hospital") + w[b:]
    a, b = node_span(w, w.index("DEF R1_R2_CHUTE Solid {"))
    w = w[:a] + chute(src) + w[b:]
    w = w.replace('  coordinateSystem "NUE"\n}',
                  '  coordinateSystem "NUE"\n  %s\n}' % R3_CONTACT, 1)
    a, b = node_span(w, w.index("Viewpoint {"))
    w = w[:a] + viewpoint((8.3, 1.6, 12.6), (9.9, 0.55, 10.3)) + w[b:]
    w = w.replace("# GENERATED", "# GENERATED", 1)
    head = ("#VRML_SIM R2025a utf8\n# GENERATED by tools/gen_levels.py from "
            "hospital_r1_r3.wbt -- do not hand-edit.\n# " +
            "\n# ".join(LEVEL_INFO[5]) + "\n")
    w = head + w.split("\n", 1)[1]
    return w + "\n" + dock_marks() + "\n" + ward_tray(0.25, 12.0) + "\n"


def main():
    written = []
    for level in (1, 2, 3, 4):
        extra = test_container() if level == 3 else ""
        protos = ("R2Carousel",)
        if level == 4:
            extra = (r3_node(7.0, 12.3, 0.0, "data/levels.db", "bench") + "\n"
                     + ward_tray(3.75, 12.3))
            protos = ("R2Carousel", "R3MiniTank")
        eye = (8.15, 1.35, 12.75) if level == 4 else None
        target = G.station_to_world((0.25, 0.25, 0.0)) if level == 4 \
            else R2_TARGET
        text = bench(level, LEVEL_INFO[level], extra, protos, eye, target)
        path = OUT % level
        open(path, "w", encoding="utf-8", newline="\n").write(text)
        written.append((path, len(text)))
    text = hospital_level5()
    open(OUT % 5, "w", encoding="utf-8", newline="\n").write(text)
    written.append((OUT % 5, len(text)))
    for path, n in written:
        print("wrote %-28s %7d bytes" % (os.path.relpath(path, ROOT), n))


if __name__ == "__main__":
    main()
