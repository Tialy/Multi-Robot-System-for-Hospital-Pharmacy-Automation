#!/usr/bin/env python3
"""
gen_r3_minitank.py -- write protos/R3MiniTank.proto from carousel_config.py.
============================================================================

    python3 tools/gen_r3_minitank.py

R3 is now the college's mini tank AMR (tracks, LiDAR, camera) carrying ONE
container. Its real dimensions are not measured yet, so every size comes from
the R3_* block in carousel_config.py -- the same numbers R2 uses to place its
discharge chute and dock. Measure the robot, change them there, re-run both
generators, and R2's chute moves to meet it.

HOW IT IS SIMULATED
  Tracks are drawn; four wheels hidden inside them do the driving (skid
  steer, same as a tank). Webots' Track node would animate the treads but is
  far fussier to tune, and the planner neither knows nor cares.

  The container is part of R3. Strips R2 drops into it have no physics (R2
  removed it at capture); R3's controller moves them with itself every tick,
  so nothing can bounce out.

  Positive wheel speed = forward: the hinge axis is -Z (a wheel about +Z
  rolls the robot backwards -- worked through in the generator).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_carousel"))

import carousel_config as C          # noqa: E402
import carousel_geometry as G        # noqa: E402

OUT = os.path.join(ROOT, "protos", "R3MiniTank.proto")

O = G.R3_ORIGIN_Y                     # robot origin height (wheel axles)
L, W = C.R3_LENGTH, C.R3_WIDTH
TW, TH = C.R3_TRACK_W, C.R3_TRACK_H
R = C.R3_WHEEL_R
BODY_Y0 = C.R3_BODY_BOTTOM_Y - O      # local
DECK_Y = C.R3_DECK_Y - O
TRACK_Z = W / 2.0 - TW / 2.0
WHEEL_X = L / 2.0 - R - 0.010
CX, CH, CW = C.R3_CONT_OUT

# The tracks are drawn; the driving is done by one wheel per side at
# mid-length plus two low-friction skids front and rear (material
# "r3_skid", made slippery by a ContactProperties in the world). Measured
# first with four wheels: skid-steering in place took 15 s to turn 180 deg
# and stalled at 90. A tank's own tracks slip sideways when it pivots; the
# skids are what reproduce that here.
SKID_X = 0.110
SKID_R = 0.014
CWALL = C.R3_CONT_WALL


def box(size, pos, app, rot=None):
    r = "" if rot is None else " rotation %g %g %g %g" % tuple(rot)
    return ("Pose { translation %.4f %.4f %.4f%s children [ Shape { appearance "
            "%s geometry Box { size %.4f %.4f %.4f } } ] }"
            % (pos + (r, app) + size))


def wheel(name, x, z, first=False):
    app = ("DEF WHEEL_APP PBRAppearance { baseColor 0.08 0.08 0.08 "
           "roughness 0.95 metalness 0 }") if first else "USE WHEEL_APP"
    return """      HingeJoint {
        jointParameters HingeJointParameters {
          axis 0 0 -1
          anchor %.4f 0 %.4f
        }
        device [
          RotationalMotor {
            name "%s_motor"
            maxVelocity 12
            maxTorque 3
            sound ""
          }
          PositionSensor { name "%s_sensor" }
        ]
        endPoint Solid {
          translation %.4f 0 %.4f
          name "%s_wheel"
          children [
            Shape {
              appearance %s
              geometry Cylinder { radius %.4f height 0.026 subdivision 20 }
            }
          ]
          boundingObject Cylinder { radius %.4f height 0.026 subdivision 20 }
          physics Physics { density -1 mass 0.08 }
        }
      }""" % (x, z, name, name, x, z, name, app, R, R)


def generate():
    body_h = DECK_Y - BODY_Y0
    wall_h = CH - CWALL
    parts = []
    # chassis between the tracks, and the deck plate over everything
    parts.append(box((L - 0.02, body_h, W - 2 * TW), (0.0, BODY_Y0 + body_h / 2.0, 0.0),
                     "DEF BODY_APP PBRAppearance { baseColor 0.18 0.30 0.22 "
                     "roughness 0.6 metalness 0.2 }"))
    parts.append(box((L, 0.008, W), (0.0, DECK_Y - 0.004, 0.0),
                     "DEF DECK_APP PBRAppearance { baseColor 0.12 0.12 0.13 "
                     "roughness 0.7 metalness 0.3 }"))
    # track housings (drawn) with road-wheel discs on the outside
    for sgn in (-1.0, 1.0):
        parts.append(box((L, TH, TW), (0.0, TH / 2.0 - R, sgn * TRACK_Z),
                         "DEF TRACK_APP PBRAppearance { baseColor 0.06 0.06 0.06 "
                         "roughness 0.95 metalness 0 }" if sgn < 0
                         else "USE TRACK_APP"))
        for x in (-WHEEL_X, 0.0, WHEEL_X):
            parts.append(
                "Pose { translation %.4f 0 %.4f children [ Shape { appearance "
                "%s geometry Cylinder { radius %.4f height 0.004 } } ] }"
                % (x, sgn * (W / 2.0 + 0.002),
                   "DEF HUB_APP PBRAppearance { baseColor 0.55 0.57 0.6 "
                   "roughness 0.4 metalness 0.8 }"
                   if (sgn < 0 and x == -WHEEL_X) else "USE HUB_APP", R * 0.75))
    # the ONE container, open top, on the front half of the deck
    cx = C.R3_CONT_AHEAD
    cy0 = DECK_Y
    parts.append(box((CX, CWALL, CW), (cx, cy0 + CWALL / 2.0, 0.0),
                     "DEF BOX_APP PBRAppearance { baseColor 0.20 0.45 0.85 "
                     "roughness 0.6 metalness 0 }"))
    for (dx, dz, sx, sz) in ((CX / 2 - CWALL / 2, 0, CWALL, CW),
                             (-CX / 2 + CWALL / 2, 0, CWALL, CW),
                             (0, CW / 2 - CWALL / 2, CX, CWALL),
                             (0, -CW / 2 + CWALL / 2, CX, CWALL)):
        parts.append(box((sx, wall_h, sz), (cx + dx, cy0 + CWALL + wall_h / 2.0, dz),
                         "USE BOX_APP"))
    # LiDAR mast and puck at the rear (a Cylinder's axis is local +Z in
    # R2025a, so the puck is turned to stand on its end)
    lx = -C.R3_LIDAR_BEHIND
    mast_h = 0.030
    parts.append(box((0.03, mast_h, 0.03), (lx, DECK_Y + mast_h / 2.0, 0.0),
                     "USE DECK_APP"))
    ly = DECK_Y + mast_h + C.R3_LIDAR_H / 2.0
    parts.append(
        "Pose { translation %.4f %.4f 0 rotation 1 0 0 -1.5708 children [ Shape "
        "{ appearance PBRAppearance { baseColor 0.85 0.12 0.10 roughness 0.3 "
        "metalness 0.4 } geometry Cylinder { radius %.4f height %.4f } } ] }"
        % (lx, ly, C.R3_LIDAR_R, C.R3_LIDAR_H))
    # camera block at the nose
    parts.append(box((0.02, 0.03, 0.05), (L / 2.0 - 0.005, DECK_Y - 0.02, 0.0),
                     "USE DECK_APP"))

    visuals = "\n      ".join(parts)
    wheels = "\n".join(wheel(n, x, z, i == 0) for i, (n, x, z) in enumerate((
        ("left", 0.0, -TRACK_Z), ("right", 0.0, TRACK_Z))))

    return """#VRML_SIM R2025a utf8
# R3MiniTank -- GENERATED by tools/gen_r3_minitank.py from
#               controllers/r2_carousel/carousel_config.py. Do not hand-edit.
#
# The college's mini tank AMR as R3: tracks, a LiDAR at the rear, a camera at
# the nose, and ONE open container on the front half of the deck.
#
# ASSUMED size %.0f x %.0f mm, deck %.0f mm up, container rim %.0f mm up.
# Measure the real robot and change the R3_* numbers in carousel_config.py;
# R2's discharge chute is sized from the same numbers.
#
# Origin: centre of the robot, at wheel-axle height (%.0f mm above the floor).
# +X forward, +Y up, left is -Z. Wheels: positive speed drives forward.
# Needs a world ContactProperties for material "r3_skid" (low friction);
# tools/gen_levels.py adds it to every world that has R3.
#
# The strips R2 drops into the container are carried by R3's controller:
# it moves them with the robot every tick until it hands them over.

PROTO R3MiniTank [
  field SFVec3f    translation     0 %.4f 0
  field SFRotation rotation        0 1 0 0
  field SFString   name            "R3"
  field SFString   controller      "r3_minitank"
  field MFString   controllerArgs  []
  field SFString   customData      ""
  field SFBool     supervisor      TRUE
]
{
  Robot {
    translation    IS translation
    rotation       IS rotation
    name           IS name
    controller     IS controller
    controllerArgs IS controllerArgs
    customData     IS customData
    supervisor     IS supervisor
    children [
      %s
%s
      Lidar {
        translation %.4f %.4f 0
        rotation 1 0 0 -1.5708
        name "lidar"
        horizontalResolution 360
        fieldOfView 6.2832
        numberOfLayers 1
        minRange 0.05
        maxRange 12
        defaultFrequency 10
      }
      Camera {
        translation %.4f %.4f 0
        name "camera"
        width 160
        height 120
      }
    ]
    contactMaterial "r3_skid"
    boundingObject Group {
      children [
        Pose {
          translation 0 %.4f 0
          children [ Box { size %.4f %.4f %.4f } ]
        }
        Pose { translation %.4f %.4f 0 children [ Sphere { radius %.4f } ] }
        Pose { translation %.4f %.4f 0 children [ Sphere { radius %.4f } ] }
      ]
    }
    physics Physics {
      density -1
      mass %.3f
      centerOfMass [ 0 %.4f 0 ]
    }
  }
}
""" % (L * 1000, W * 1000, C.R3_DECK_Y * 1000, C.R3_CONT_RIM_Y * 1000, O * 1000,
       O, visuals, wheels, lx, ly, L / 2.0 + 0.006, DECK_Y - 0.02,
       BODY_Y0 + (DECK_Y - BODY_Y0) / 2.0, L, DECK_Y - BODY_Y0, W - 2 * TW + 0.01,
       SKID_X, SKID_R - R, SKID_R, -SKID_X, SKID_R - R, SKID_R,
       C.R3_MASS, BODY_Y0 + 0.01)


def main():
    text = generate()
    with open(OUT, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    print("wrote %s (%d bytes)" % (os.path.relpath(OUT, ROOT), len(text)))
    print("  %.0f x %.0f mm, deck %.0f mm, container rim %.0f mm, wheels at "
          "x +-%.0f z +-%.0f mm" % (L * 1000, W * 1000, C.R3_DECK_Y * 1000,
                                    C.R3_CONT_RIM_Y * 1000, WHEEL_X * 1000,
                                    TRACK_Z * 1000))


if __name__ == "__main__":
    main()
