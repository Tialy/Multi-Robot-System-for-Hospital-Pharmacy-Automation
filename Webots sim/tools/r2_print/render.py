#!/usr/bin/env python3
"""
render.py -- pictures of the printable R2, rendered by Webots itself.
=====================================================================

    python3 tools/r2_print/render.py

Loads the assembled-position STLs from out/render/ into small ENU worlds,
puts cameras around them and saves out/img/*.jpg for the build guide:
the finished machine, the drive under the plate (shutter closed and open),
an exploded view, and one picture per assembly step (new parts in colour,
parts already fitted faded). Needs Webots; headless works with xvfb-run.
"""

import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
sys.path.insert(0, HERE)
import parts as PT                       # noqa: E402
from parts import C                      # noqa: E402

COL = dict(white=(0.93, 0.93, 0.95), grey=(0.62, 0.64, 0.68),
           black=(0.16, 0.16, 0.18), orange=(0.95, 0.45, 0.10),
           wood=(0.78, 0.62, 0.42), plate=(0.88, 0.88, 0.84),
           metal=(0.72, 0.72, 0.75), servo=(0.12, 0.22, 0.65))
OTHER_COL = {"floor_board": "wood", "base_plate": "plate",
             "chute_board": "wood", "chute_post": "wood", "nema17": "black",
             "coupler_5_8": "metal", "shaft_8mm": "metal",
             "bearing_608": "metal", "servo_mg996r": "servo",
             "servo_horn": "white", "magnet": "metal", "hall_a3144": "black"}

# ── the assembly steps (and the groups the pictures use) ───────────────
GROUPS = [
    ("frame", ("floor_board", "foot_", "leg_", "chute_post",
               "plate_collar_")),
    ("drive", ("base_plate", "motor_boss", "bearing_608", "motor_cage",
               "nema17", "coupler_5_8", "shaft_8mm", "hall_holder",
               "hall_a3144", "gear_ring", "shutter_", "servo_")),
    ("rotor", ("rotor_", "magnet")),
    ("funnel", ("funnel",)),
    ("chute", ("chute_",)),
]
SHUTTER_MOVES = ("gear_ring", "shutter_half_A", "shutter_half_B",
                 "shutter_splice")
PINION_MOVES = ("servo_pinion", "servo_horn")


def group_of(name):
    # chute_post (wood) is frame; chute_post_saddle is chute
    if name == "chute_post":
        return "frame"
    for g, prefixes in GROUPS:
        if name.startswith(prefixes):
            return g
    raise ValueError(name)


def colour_of(name, colour):
    if name.startswith("rotor_rim_C"):
        return tuple(C.COMPARTMENT_COLOURS[int(name[-1]) - 1])
    return COL.get(colour, (0.6, 0.6, 0.6))


def all_names():
    meta = json.load(open(os.path.join(OUT, "parts.json")))
    names = [(p["name"], p["colour"]) for p in meta["printed"]]
    names += [(o["name"], OTHER_COL.get(o["name"], "wood"))
              for o in meta["others"]]
    return names


def look_at(eye, target):
    f = [t - e for t, e in zip(target, eye)]
    n = math.sqrt(sum(v * v for v in f))
    f = [v / n for v in f]
    up = (0.0, 0.0, 1.0)
    left = (up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2],
            up[0] * f[1] - up[1] * f[0])
    n = math.sqrt(sum(v * v for v in left))
    left = [v / n for v in left]
    u = (f[1] * left[2] - f[2] * left[1], f[2] * left[0] - f[0] * left[2],
         f[0] * left[1] - f[1] * left[0])
    m = ((f[0], left[0], u[0]), (f[1], left[1], u[1]), (f[2], left[2], u[2]))
    t = m[0][0] + m[1][1] + m[2][2]
    w = math.sqrt(max(1e-12, 1 + t)) / 2
    if w > 1e-3:
        x = (m[2][1] - m[1][2]) / (4 * w)
        y = (m[0][2] - m[2][0]) / (4 * w)
        z = (m[1][0] - m[0][1]) / (4 * w)
    else:                                  # 180 degrees
        x, y, z = 0.0, 0.0, 1.0
    s = math.sqrt(max(1e-12, 1 - w * w))
    return (x / s, y / s, z / s, 2 * math.acos(min(1.0, w)))


# groups for the exploded view: (offset mm) by part name prefix
EXPLODE = [
    ("funnel_arm", (0, 0, 150)), ("funnel", (0, 0, 150)),
    ("rotor_", (0, 0, 80)), ("magnet", (0, 0, 80)),
    ("base_plate", (0, 0, 0)), ("hall_", (0, 0, -20)),
    ("shutter_", (0, 0, -60)), ("gear_ring", (0, 0, -60)),
    ("bearing_608", (0, 0, 40)), ("shaft_8mm", (0, 0, 40)),
    ("motor_boss", (0, 0, -40)),
    ("servo_pinion", (0, 0, -60)), ("servo_horn", (0, 0, -90)),
    ("servo_", (0, 0, -90)),
    ("motor_cage", (0, 0, -110)), ("coupler", (0, 0, -110)),
    ("nema17", (0, 0, -150)),
    ("chute_", (120, 0, -120)),
]


def offset_for(name):
    for prefix, off in EXPLODE:
        if name.startswith(prefix):
            return off
    return (0, 0, 0)


def _turned(shape, deg, cx, cy):
    """Wrap a shape so it turns `deg` about a vertical axis at (cx, cy) mm."""
    return ("Transform { translation %.5f %.5f 0 rotation 0 0 1 %.6f children "
            "[ Transform { translation %.5f %.5f 0 children [ %s ] } ] }"
            % (cx / 1000, cy / 1000, math.radians(deg), -cx / 1000,
               -cy / 1000, shape))


def world(views, exploded=False, hide=(), alpha=None, show=None, dim=(),
          shutter_deg=0.0):
    alpha = alpha or {}
    shapes = []
    sx, sy = PT.SERVO_AXIS
    for n, c in all_names():
        if show is not None and n not in show:
            continue
        if any(n.startswith(h) for h in hide):
            continue
        r, g, b = colour_of(n, c)
        if n in dim:                     # already fitted: faded
            r, g, b = (0.55 + 0.45 * r, 0.55 + 0.45 * g, 0.55 + 0.45 * b)
        off = offset_for(n) if exploded else (0, 0, 0)
        tr = alpha.get(n, alpha.get(n.split("_")[0], 0.0))
        s = ("Transform { translation %.4f %.4f %.4f scale 0.001 0.001 0.001 "
             "children [ Shape { appearance PBRAppearance { baseColor %.3f "
             "%.3f %.3f roughness 0.55 metalness 0.05 transparency %.2f } "
             "geometry Mesh { url \"../../out/render/%s.stl\" } } ] }"
             % (off[0] / 1000, off[1] / 1000, off[2] / 1000, r, g, b, tr, n))
        if shutter_deg and n in SHUTTER_MOVES:
            s = _turned(s, shutter_deg, PT.AX, PT.AY)
        if shutter_deg and n in PINION_MOVES:
            s = _turned(s, -shutter_deg * C.GEAR_RATIO, sx, sy)
        shapes.append(s)
    cams = []
    for k, (eye, target) in enumerate(views):
        aa = look_at([v / 1000 for v in eye], [v / 1000 for v in target])
        cams.append("Camera { translation %.4f %.4f %.4f rotation %.6f %.6f "
                    "%.6f %.6f name \"cam%d\" width 1280 height 960 "
                    "fieldOfView 0.75 near 0.01 }"
                    % (tuple(v / 1000 for v in eye) + aa + (k,)))
    return """#VRML_SIM R2025a utf8
WorldInfo { basicTimeStep 16 coordinateSystem "ENU" }
Viewpoint { position 1 1 1 }
Background { skyColor [ 0.97 0.97 0.98 ] }
DirectionalLight { direction -0.3 0.5 -1 intensity 1.6 castShadows FALSE }
DirectionalLight { direction 0.6 -0.4 -0.5 intensity 0.7 castShadows FALSE }
DirectionalLight { direction 0.1 0.9 0.3 intensity 0.45 castShadows FALSE }
DirectionalLight { direction -0.2 -0.3 0.9 intensity 0.35 castShadows FALSE }
%s
Robot { name "snap" controller "snap_cam" supervisor TRUE children [ %s ] }
""" % ("\n".join(shapes), " ".join(cams))


CAM_CTRL = """import os
from controller import Supervisor
r = Supervisor(); ts = int(r.getBasicTimeStep())
cams = []
i = 0
while True:
    c = r.getDevice('cam%d' % i)
    if c is None:
        break
    c.enable(ts); cams.append(c); i += 1
for _ in range(4):
    r.step(ts)
d = os.environ['IMG_DIR']; tag = os.environ['IMG_TAG']
for k, c in enumerate(cams):
    c.saveImage(os.path.join(d, '%s_%d.jpg' % (tag, k)), 92)
r.step(ts)
r.simulationQuit(0)
"""


def run(tag, views, **kw):
    wdir = os.path.join(HERE, "_render", "worlds")
    cdir = os.path.join(HERE, "_render", "controllers", "snap_cam")
    os.makedirs(wdir, exist_ok=True)
    os.makedirs(cdir, exist_ok=True)
    open(os.path.join(cdir, "snap_cam.py"), "w").write(CAM_CTRL)
    path = os.path.join(wdir, tag + ".wbt")
    open(path, "w").write(world(views, **kw))
    img = os.path.join(OUT, "img")
    os.makedirs(img, exist_ok=True)
    env = dict(os.environ, IMG_DIR=img, IMG_TAG=tag, USER="claude",
               WEBOTS_HOME=os.environ.get("WEBOTS_HOME", "/opt/wb/webots"))
    cmd = ["xvfb-run", "-a", "-s", "-screen 0 1280x960x24",
           os.path.join(env["WEBOTS_HOME"], "webots"), "--batch",
           "--mode=fast", "--no-rendering", "--minimize", "--stdout",
           "--stderr", path]
    try:
        subprocess.run(cmd, env=env, timeout=240, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        subprocess.run(["pkill", "-x", "webots-bin"])
    return [os.path.join(img, "%s_%d.jpg" % (tag, k)) for k in range(len(views))]


AXIS = (PT.AX, PT.AY)


def names_in(*groups):
    return set(n for n, _ in all_names() if group_of(n) in groups)


def main():
    ax, ay = AXIS
    whole = (ax, ay, 330)
    shots = run("assembly", [
        ((ax + 760, ay - 620, 720), whole),            # front right
        ((ax - 700, ay + 600, 820), whole),            # back left (funnel side)
        ((ax + 380, ay - 160, 900), (ax - 40, ay, 470)),   # carousel from above
    ])
    # the drive under the plate: plate see-through, frame, rotor and chute
    # out of the way
    under = names_in("drive")
    for tag, deg in (("under", 0.0), ("under_open", math.degrees(
            C.SHUTTER_OPEN))):
        shots += run(tag, [
            ((ax + 260, ay - 300, 300), (ax + 10, ay - 20, 430)),
            ((ax + 330, ay + 140, 330), (ax + 20, ay - 10, 430)),
        ], show=under, alpha={"base_plate": 0.55}, shutter_deg=deg)
    shots += run("exploded", [
        ((ax + 1150, ay - 1050, 980), (ax + 30, ay, 400)),
    ], exploded=True)
    # one picture per assembly step: new parts in colour, earlier ones faded
    steps = [
        ("step1_frame", ("frame",), [((ax + 860, ay - 800, 760),
                                      (ax, ay, 270))]),
        ("step2_drive", ("drive",), [((ax + 300, ay - 340, 280),
                                      (ax + 10, ay - 10, 430))]),
        ("step3_plate", ("frame", "drive"), [((ax + 700, ay - 600, 750),
                                              (ax, ay, 330))]),
        ("step4_rotor", ("frame", "drive", "rotor"),
         [((ax + 420, ay - 420, 860), (ax - 20, ay, 450))]),
        ("step5_funnel", ("frame", "drive", "rotor", "funnel"),
         [((ax - 620, ay + 560, 860), (ax - 60, ay, 470))]),
        ("step6_chute", ("frame", "drive", "rotor", "funnel", "chute"),
         [((ax + 760, ay - 620, 720), (ax, ay, 330))]),
    ]
    done = set()
    for tag, groups, views in steps:
        show = names_in(*groups)
        new = names_in(groups[-1])
        alpha = {"base_plate": 0.55} if tag == "step2_drive" else None
        shots += run(tag, views, show=show, dim=show - new, alpha=alpha)
        done |= new
    for s in shots:
        print(("ok   " if os.path.exists(s) else "MISSING ") + s)


if __name__ == "__main__":
    main()
