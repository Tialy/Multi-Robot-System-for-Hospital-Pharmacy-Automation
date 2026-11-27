"""
levels.py -- the five ways to run R2, one per build level.
===========================================================

    --level=1   R2 STANDS UP     static self-check: devices, pose, geometry
    --level=2   R2 MOVES         every compartment to the funnel and the hole,
                                 shutter open/close, each move checked
    --level=3   R2 SORTS         strips dropped exactly where R1 drops them,
                                 three orders interleaved, one discharged into
                                 a stand-in box at the dock
    --level=4   R2 HANDS TO R3   the mini tank docks, takes an order, delivers
                                 it, comes back for the next
    --level=5   END TO END       R1 picks, R2 sorts, R3 delivers; the backend
                                 database drives all three

Every level prints numbered checks as PASS/FAIL and ends with one line:

    LEVEL n RESULT: PASS (k/k checks)

and writes the same to data/r2_level<n>_report.txt, so a failure says which
stage broke rather than "the simulation looked wrong".
"""

import math
import os
import re
import sys
import time

import carousel_config as C
import carousel_geometry as G
from carousel_core import Carousel, STORED, HANDED, NECK, FUNNEL

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "backend"))


# ═══════════════════════════════════════════════════════════════════════
#  checklist
# ═══════════════════════════════════════════════════════════════════════

class Checklist:
    def __init__(self, level, title, robot):
        self.level, self.title, self.robot = level, title, robot
        self.rows = []
        self.lines = []
        self._print("=" * 70)
        self._print("LEVEL %d -- %s" % (level, title))
        self._print("=" * 70)

    def _print(self, text):
        self.lines.append(text)
        print(text, flush=True)

    def note(self, text):
        self._print("        " + text)

    def section(self, text):
        self._print("\n" + text)

    def check(self, name, ok, detail=""):
        self.rows.append((name, bool(ok)))
        self._print("  %s  %2d. %s%s" % ("PASS" if ok else "FAIL", len(self.rows),
                                         name, ("   [" + detail + "]")
                                         if detail else ""))
        return ok

    def finish(self):
        bad = [n for n, ok in self.rows if not ok]
        self._print("\n" + "=" * 70)
        self._print("LEVEL %d RESULT: %s (%d/%d checks)" % (
            self.level, "PASS" if not bad else "FAIL",
            len(self.rows) - len(bad), len(self.rows)))
        for n in bad:
            self._print("   failed: " + n)
        self._print("=" * 70)
        try:
            os.makedirs(os.path.join(PROJECT, "data"), exist_ok=True)
            with open(os.path.join(PROJECT, "data", "r2_level%d_report.txt"
                                   % self.level), "w", encoding="utf-8") as fh:
                fh.write("\n".join(self.lines) + "\n")
        except OSError:
            pass
        if os.environ.get("R2_AUTOQUIT"):
            self.robot.simulationQuit(0 if not bad else 1)
        return not bad


def _m3(flat):
    return ((flat[0], flat[1], flat[2]), (flat[3], flat[4], flat[5]),
            (flat[6], flat[7], flat[8]))


def _load_r1_release():
    """R1's real release point from its generated frame, if it is there."""
    path = os.path.join(PROJECT, "controllers", "r1_controller", "r1_frame.py")
    try:
        src = open(path, encoding="utf-8").read()
    except OSError:
        return None
    m = re.search(r"HANDOVER_TAIL = \[\n(.*?)\n\]", src, re.S)
    if not m:
        return None
    pts = re.findall(r"\[([-\d.]+), ([-\d.]+), ([-\d.]+)\]", m.group(1))
    return tuple(float(v) for v in pts[-1]) if pts else None


# ═══════════════════════════════════════════════════════════════════════
#  LEVEL 1 -- R2 stands up
# ═══════════════════════════════════════════════════════════════════════

def level1(io):
    ck = Checklist(1, "R2 STANDS UP (nothing moves; is it built right?)",
                   io.robot)
    for _ in range(3):
        io.step()

    ck.section("A. The machine is there")
    ck.check("stepper + its sensor, servo + its sensor all found", not io.missing,
             "carousel_motor, carousel_sensor, shutter_servo, shutter_sensor")
    rotor = io.proto_node("ROTOR")
    shutter = io.proto_node("SHUTTER")
    ck.check("rotor and shutter solids found in the PROTO",
             rotor is not None and shutter is not None)

    ck.section("B. It stands where R1 expects it")
    t, yaw = io.pose_t, io.pose_yaw
    d = math.dist(t, C.STATION_TRANSLATION)
    ck.check("R2 is at its hand-placed spot", d < 0.002,
             "(%.3f, %.3f, %.3f), %.1f mm from config" % (t + (d * 1000,)))
    ck.check("R2 is turned the same way", abs(G.wrap(yaw - C.STATION_YAW)) < 0.002,
             "yaw %.1f deg" % math.degrees(yaw))

    ck.section("C. The rotor is flat (the old disc stood on its edge)")
    if rotor is not None:
        m = _m3(rotor.getOrientation())
        up = (m[0][1], m[1][1], m[2][1])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[1]))))
        ck.check("rotor axis points straight up", tilt < 0.1,
                 "tilt %.3f deg" % tilt)
        ms = _m3(shutter.getOrientation()) if shutter else m
        tilt_s = math.degrees(math.acos(max(-1.0, min(1.0, ms[1][1]))))
        ck.check("shutter plate is flat", tilt_s < 0.1, "tilt %.3f deg" % tilt_s)

    ck.section("D. Compartment C1 is under the funnel (measured in the scene)")
    if rotor is not None:
        rp = tuple(rotor.getPosition())
        rm = _m3(rotor.getOrientation())
        c1_local = G.v_sub(G.polar(C.PITCH_R, C.FILL_ANGLE, C.PLATE_TOP_Y),
                           (C.AXIS_X, 0.0, C.AXIS_Z))
        c1_world = G.v_add(rp, G.m_vec(rm, c1_local))
        funnel_w = G.station_to_world((C.FUNNEL_X, C.PLATE_TOP_Y, C.FUNNEL_Z))
        err = math.hypot(c1_world[0] - funnel_w[0], c1_world[2] - funnel_w[2])
        ck.check("C1's centre is on the funnel axis", err < 0.002,
                 "%.1f mm off" % (err * 1000))
        ck.check("rotor sensor reads zero at start",
                 abs(io.rotor_angle()) < 1e-3,
                 "%.2f deg" % math.degrees(io.rotor_angle()))
        ck.check("shutter is closed at start",
                 abs(io.shutter_angle() - C.SHUTTER_CLOSED) < 1e-3)

    ck.section("E. R1's chute still feeds the funnel")
    rel = _load_r1_release()
    if rel is None:
        ck.note("r1_frame.py has no handover path here; using the config copy")
        rel = G.station_to_world(C.R1_RELEASE)
    rel_s = G.world_to_station(rel)
    off = math.hypot(rel_s[0] - C.FUNNEL_X, rel_s[2] - C.FUNNEL_Z)
    ck.check("R1's release point is inside the funnel mouth",
             off < C.FUNNEL_MOUTH_R - 0.030,
             "%.0f mm from the axis, mouth radius %.0f mm"
             % (off * 1000, C.FUNNEL_MOUTH_R * 1000))
    ck.check("R1 lets go ABOVE R2's capture band (R2 never grabs a strip R1 "
             "still holds)", rel_s[1] > C.CAPTURE_Y_HI + 0.005,
             "release y %.3f, band tops out at %.3f" % (rel_s[1],
                                                        C.CAPTURE_Y_HI))
    ck.check("R1's chute is in the world",
             io.robot.getFromDef("R1_R2_CHUTE") is not None)

    ck.section("F. The discharge side")
    ck.check("the hole sits inside one compartment",
             C.HOLE_HALF_ANGLE < C.PITCH_ANGLE / 2.0 - math.atan2(
                 C.DIVIDER_T / 2.0, C.HOLE_R_IN),
             "hole +-%.0f deg, compartment +-%.0f deg"
             % (math.degrees(C.HOLE_HALF_ANGLE),
                math.degrees(C.PITCH_ANGLE / 2.0)))
    ck.check("the shutter covers the hole",
             C.SHUTTER_HALF_ANGLE > C.HOLE_HALF_ANGLE
             and C.SHUTTER_R_IN < C.HOLE_R_IN and C.SHUTTER_R_OUT > C.HOLE_R_OUT)
    ck.check("the chute ends above R3's container rim",
             C.CHUTE_EXIT_Y > C.R3_CONT_RIM_Y + 0.010,
             "lip %.3f m, rim %.3f m" % (C.CHUTE_EXIT_Y, C.R3_CONT_RIM_Y))

    ck.section("Where things are (world coordinates)")
    for label, p in (("funnel axis", (C.FUNNEL_X, C.FUNNEL_RIM_Y, C.FUNNEL_Z)),
                     ("rotor axis", (C.AXIS_X, C.ROTOR_TOP_Y, C.AXIS_Z)),
                     ("discharge hole", G.polar(C.PITCH_R, C.DISCHARGE_ANGLE,
                                                C.PLATE_TOP_Y)),
                     ("chute lip", (C.CHUTE_EXIT_X, C.CHUTE_EXIT_Y, 0.0)),
                     ("R3 dock (its centre)", (C.DOCK_R3_X, 0.0, C.DOCK_R3_Z))):
        w = G.station_to_world(p)
        ck.note("%-22s (%.3f, %.3f, %.3f)" % ((label,) + tuple(w)))
    return ck.finish()


# ═══════════════════════════════════════════════════════════════════════
#  LEVEL 2 -- R2 moves
# ═══════════════════════════════════════════════════════════════════════

def _wait(io, seconds):
    end = io.now() + seconds
    while io.now() < end:
        if not io.step():
            return False
    return True


def _move_rotor(io, target, timeout=6.0):
    io.command_rotor(target)
    t0 = io.now()
    while abs(io.rotor_angle() - target) > C.ROTOR_TOL:
        if not io.step() or io.now() - t0 > timeout:
            return None
    _wait(io, C.ROTOR_SETTLE)
    return io.now() - t0


def _move_shutter(io, target, timeout=3.0):
    io.command_shutter(target)
    t0 = io.now()
    while abs(io.shutter_angle() - target) > C.SHUTTER_TOL:
        if not io.step() or io.now() - t0 > timeout:
            return None
    return io.now() - t0


def _centre_world(io, k):
    """Compartment k's centre, measured from the rotor Solid in the scene."""
    rotor = io.proto_node("ROTOR")
    rp = tuple(rotor.getPosition())
    rm = _m3(rotor.getOrientation())
    local = G.v_sub(G.polar(C.PITCH_R, C.FILL_ANGLE + k * C.PITCH_ANGLE,
                            C.PLATE_TOP_Y), (C.AXIS_X, 0.0, C.AXIS_Z))
    return G.v_add(rp, G.m_vec(rm, local))


def level2(io):
    ck = Checklist(2, "R2 MOVES (stepper to every station, servo open/close)",
                   io.robot)
    _wait(io, 0.5)
    funnel_w = G.station_to_world((C.FUNNEL_X, C.PLATE_TOP_Y, C.FUNNEL_Z))
    hole_w = G.station_to_world(G.polar(C.PITCH_R, C.DISCHARGE_ANGLE,
                                        C.PLATE_TOP_Y))
    names = ["C%d" % (k + 1) for k in range(C.N_COMPARTMENTS)]
    times = []

    ck.section("A. Each compartment to the FUNNEL (fill station)")
    for k in range(C.N_COMPARTMENTS):
        target = G.rotor_for_fill(k, io.rotor_angle())
        dt = _move_rotor(io, target)
        c = _centre_world(io, k)
        err = math.hypot(c[0] - funnel_w[0], c[2] - funnel_w[2])
        if dt is not None:
            times.append(dt)
        ck.check("%s under the funnel" % names[k], dt is not None and err < 0.003,
                 "sensor %+.1f deg, %.1f mm off axis, %.2f s"
                 % (math.degrees(io.rotor_angle()), err * 1000, dt or -1))

    ck.section("B. Each compartment over the HOLE, shutter open then closed")
    for k in range(C.N_COMPARTMENTS):
        target = G.rotor_for_discharge(k, io.rotor_angle())
        dt = _move_rotor(io, target)
        c = _centre_world(io, k)
        err = math.hypot(c[0] - hole_w[0], c[2] - hole_w[2])
        if dt is not None:
            times.append(dt)
        t_open = _move_shutter(io, C.SHUTTER_OPEN)
        sh = io.proto_node("SHUTTER")
        sm = _m3(sh.getOrientation())
        # the blade's centre line starts on +X of the station; open, it must
        # have swung SHUTTER_OPEN round the axis
        swung = G.wrap(G.yaw_of_world_m(sm) - io.pose_yaw)
        _wait(io, 0.3)
        t_close = _move_shutter(io, C.SHUTTER_CLOSED)
        ck.check("%s over the hole; shutter opened %.0f deg and closed"
                 % (names[k], math.degrees(C.SHUTTER_OPEN)),
                 dt is not None and err < 0.003 and t_open is not None
                 and t_close is not None
                 and abs(swung - C.SHUTTER_OPEN) < math.radians(1.5),
                 "%.1f mm off the hole, swung %.1f deg, open %.2f s / close "
                 "%.2f s" % (err * 1000, math.degrees(swung), t_open or -1,
                             t_close or -1))

    ck.section("C. Back home, the short way round")
    before = io.rotor_angle()
    target = G.rotor_for_fill(0, before)
    dt = _move_rotor(io, target)
    ck.check("C1 back under the funnel without a full lap",
             dt is not None and abs(target - before) <= math.pi + 1e-6,
             "turned %+.0f deg" % math.degrees(target - before))
    if times:
        ck.note("index times: fastest %.2f s, slowest %.2f s (at %.1f rad/s)"
                % (min(times), max(times), C.ROTOR_SPEED))
    return ck.finish()


# ═══════════════════════════════════════════════════════════════════════
#  strips that look and fall exactly like R1's
# ═══════════════════════════════════════════════════════════════════════

MEDS = {   # R1's catalogue: (length, width, thickness), colour
    "MED-101": ((0.080, 0.026, 0.008), (0.10, 0.35, 0.90)),
    "MED-102": ((0.070, 0.030, 0.008), (0.10, 0.70, 0.25)),
    "MED-103": ((0.055, 0.024, 0.007), (0.95, 0.70, 0.05)),
    "MED-104": ((0.090, 0.032, 0.009), (0.85, 0.15, 0.20)),
    "MED-105": ((0.065, 0.028, 0.008), (0.55, 0.20, 0.75)),
    "MED-106": ((0.075, 0.030, 0.008), (0.05, 0.75, 0.80)),
}


def strip_vrml(defname, med, pos, yaw):
    (L, W, T), (r, g, b) = MEDS[med]
    return """DEF %s Solid {
  translation %.5f %.5f %.5f
  rotation 0 1 0 %.4f
  children [
    Shape {
      appearance Appearance { material Material { diffuseColor %.2f %.2f %.2f emissiveColor %.3f %.3f %.3f } }
      geometry Box { size %.4f %.4f %.4f }
    }
    Pose {
      translation %.4f 0 %.4f
      children [
        Shape {
          appearance Appearance { material Material { diffuseColor 0.95 0.95 0.95 emissiveColor 0.38 0.38 0.38 } }
          geometry Box { size %.4f %.4f 0.0008 }
        }
      ]
    }
  ]
  name "%s"
  boundingObject Box { size %.4f %.4f %.4f }
  physics Physics { density -1 mass 0.02 }
}""" % (defname, pos[0], pos[1], pos[2], yaw, r, g, b, r * 0.35, g * 0.35,
        b * 0.35, L, W, T, 0.41 * L, T / 2.0 + 0.0004, 0.16 * L, 0.66 * W,
        defname.lower(), L, W, T)


def spawn_strip(io, defname, med, yaw=0.0):
    """Put a strip exactly where R1 lets go of one, and let it fall."""
    pos = G.station_to_world(C.R1_RELEASE)
    io.robot.getRoot().getField("children").importMFNodeFromString(
        -1, strip_vrml(defname, med, pos, yaw))


# ═══════════════════════════════════════════════════════════════════════
#  brains
# ═══════════════════════════════════════════════════════════════════════

class ScriptBrain:
    """Orders come from a fixed test plan instead of R1's database."""

    def __init__(self, plan, discharge=lambda order: True):
        self.plan = list(plan)             # [(t, name, med, order)]
        self.map = {name: order for _, name, _, order in plan}
        self.expected = {}
        for _, _, _, order in plan:
            self.expected[order] = self.expected.get(order, 0) + 1
        self.discharge = discharge
        self.staged = {}
        self.loaded = {}
        self.spawned = 0
        self.identified = set()

    def identify(self, name):
        self.identified.add(name)
        return self.map.get(name)

    def order_complete(self, order, names):
        return len(names) >= self.expected.get(order, 1 << 30)

    def discharge_allowed(self, order):
        return self.discharge(order)

    def on_staged(self, order, k):
        self.staged[order] = k

    def on_loaded(self, order, names):
        self.loaded[order] = list(names)

    def upcoming_order(self):
        """The order of the next strip that has not reached R2 yet -- the
        one R1 is working on. Not the next one to be RELEASED: a strip in
        mid-air belongs to the order the rotor should already be serving."""
        for _, name, _, order in self.plan:
            if name not in self.identified:
                return order
        return None


# ═══════════════════════════════════════════════════════════════════════
#  LEVEL 3 -- R2 sorts
# ═══════════════════════════════════════════════════════════════════════

LEVEL3_PLAN = [   # (spawn at t, DEF, medicine, order) -- deliberately mixed
    (1.5, "STRIP_L3_A1", "MED-104", "ORD-A"),
    (4.0, "STRIP_L3_B1", "MED-103", "ORD-B"),
    (6.5, "STRIP_L3_A2", "MED-101", "ORD-A"),
    (9.0, "STRIP_L3_C1", "MED-106", "ORD-C"),
    (11.5, "STRIP_L3_C2", "MED-102", "ORD-C"),
]


def _inside_container(io, name, floor_station, heading):
    node = io.robot.getFromDef(name)
    if node is None:
        return False, "gone"
    p = G.world_to_station(tuple(node.getPosition()))
    d = G.v_sub(p, floor_station)
    c, s = math.cos(heading), math.sin(heading)
    along = d[0] * c - d[2] * s
    across = d[0] * s + d[2] * c
    inner = C.R3_CONT_OUT[0] / 2.0 - C.R3_CONT_WALL
    ok = (abs(along) < inner - 0.005 and abs(across) < inner - 0.005
          and 0.0 < d[1] < C.R3_CONT_RIM_Y - C.R3_CONT_FLOOR_Y)
    return ok, "%.0f/%.0f mm from centre, %.0f mm above floor" % (
        along * 1000, across * 1000, d[1] * 1000)


def level3(io):
    ck = Checklist(3, "R2 SORTS (strips dropped where R1 drops them)", io.robot)
    ck.note("5 strips, 3 orders, in the order R1 might deliver them:")
    for t, name, med, order in LEVEL3_PLAN:
        ck.note("  t=%4.1f s  %-12s %s  -> %s" % (t, name, med, order))
    ck.note("ORD-A is discharged into the box at the dock (standing in for R3).")
    ck.note("ORD-B and ORD-C stay in the carousel -- their R3 comes in level 4.")

    brain = ScriptBrain(LEVEL3_PLAN, discharge=lambda o: o == "ORD-A")
    car = Carousel(io, brain)
    pending = list(LEVEL3_PLAN)
    last_beat = 0.0
    t_end = LEVEL3_PLAN[-1][0] + 16.0
    while io.step():
        now = io.now()
        while pending and pending[0][0] <= now:
            _, name, med, order = pending.pop(0)
            spawn_strip(io, name, med, yaw=0.15 * len(pending))
            brain.spawned += 1
            car.say("R1 (stand-in) released %s for %s" % (name, order))
        car.tick()
        if now - last_beat >= 2.0:
            last_beat = now
            print("[R2]          " + car.summary(), flush=True)
        if now >= t_end:
            break

    ck.section("A. Every strip was caught by the funnel")
    for _, name, _, _ in LEVEL3_PLAN:
        ck.check("%s captured" % name, name in car.strips)

    ck.section("B. Each order went to its own compartment")
    comp = {}
    for s in car.strips.values():
        if s.comp is not None:
            comp.setdefault(s.order, set()).add(s.comp)
    ck.check("every order used exactly one compartment",
             all(len(v) == 1 for v in comp.values()) and len(comp) == 3,
             ", ".join("%s->C%d" % (o, min(v) + 1) for o, v in sorted(comp.items())))
    ck.check("three orders, three different compartments",
             len({min(v) for v in comp.values()}) == 3)
    for name in ("STRIP_L3_B1",):
        ck.check("%s still stored in ORD-B's compartment" % name,
                 car.state_of(name) == STORED)
    for name in ("STRIP_L3_C1", "STRIP_L3_C2"):
        ck.check("%s still stored in ORD-C's compartment" % name,
                 car.state_of(name) == STORED)

    ck.section("B2. ...and the SCENE agrees (positions read back from Webots)")
    rotor_node = io.proto_node("ROTOR")
    rm = _m3(rotor_node.getOrientation())
    rotor_seen = G.yaw_of_world_m(rm) - io.pose_yaw   # rotor angle, measured
    for s in sorted(car.strips.values(), key=lambda s: s.name):
        if s.state != STORED:
            continue
        node = io.robot.getFromDef(s.name)
        p = G.world_to_station(tuple(node.getPosition()))
        r, a = G.radius_angle(p)
        k_seen = G.compartment_at(a, rotor_seen)
        above = p[1] - C.PLATE_TOP_Y
        ck.check("%s sits in C%d (%s's compartment)" % (s.name, s.comp + 1,
                                                        s.order),
                 k_seen == s.comp and 0.0 < above < C.MAX_STACK_H
                 and C.HUB_R < r < C.RIM_R - C.RIM_T,
                 "seen in C%d, r=%.0f mm, %.0f mm above the plate"
                 % (k_seen + 1, r * 1000, above * 1000))

    ck.section("C. ORD-A was discharged into the box at the dock")
    ck.check("ORD-A was staged", "ORD-A" in brain.staged)
    ck.check("ORD-A was handed over", "ORD-A" in brain.loaded,
             ", ".join(brain.loaded.get("ORD-A", [])))
    where = io.container_station()
    for name in ("STRIP_L3_A1", "STRIP_L3_A2"):
        ok, why = _inside_container(io, name, *where) if where else (False, "")
        ck.check("%s is inside the box" % name,
                 car.state_of(name) == HANDED and ok, why)

    ck.section("D. The machine is back at rest")
    ck.check("shutter closed", abs(io.shutter_angle()) < C.SHUTTER_TOL)
    ck.check("no strip left in the neck or falling",
             not any(s.state in (NECK, FUNNEL) for s in car.strips.values()))
    ck.check("no faults", not car.faults, "; ".join(t for _, t in car.faults))
    lost = []
    for _, name, _, _ in LEVEL3_PLAN:
        node = io.robot.getFromDef(name)
        if node is None or node.getPosition()[1] < 0.05:
            lost.append(name)
    ck.check("nothing fell on the floor", not lost, ", ".join(lost))
    print("[R2]          " + car.summary(), flush=True)
    ok = ck.finish()
    while io.step():
        car.tick()
    return ok


# ═══════════════════════════════════════════════════════════════════════
#  R2 <-> R3, through the pipeline database (levels 4 and 5)
# ═══════════════════════════════════════════════════════════════════════

class R3Link:
    """R2's half of the conversation with R3.

        R2  STAGED + a DELIVER task for R3
        R3  DOCKING -> DOCKED                      (R3 writes these)
        R2  checks R3's real pose, discharges, LOADED
        R3  DELIVERING -> DELIVERED
    """

    def __init__(self, io, pipe, verbose=True):
        import pipeline as P
        self.P = P
        self.io = io
        self.pipe = pipe
        self.verbose = verbose
        self.dock_checks = {}          # order -> (dx, dz, dyaw, ok)
        self._said = set()

    def reset(self):
        for table in ("tasks", "pipeline", "containers"):
            self.pipe.db.execute("DELETE FROM %s" % table)
        self.pipe.log("R2_BOOT", "carousel R2 cleared tasks/pipeline")

    def staged(self, order, k, ward):
        P = self.P
        if self.pipe.stage(order) is None:
            self.pipe.start_order(order, ward, P.SORTING)
        self.pipe.set_stage(order, P.STAGED, "in C%d" % (k + 1))
        self.pipe.add_task("R3", "DELIVER", target={
            "order": order, "ward": ward, "compartment": k + 1}, order_id=order)

    def docked_ok(self, order):
        if self.pipe.stage(order) != self.P.DOCKED:
            return False
        pose = self.io.r3_pose_world()
        if pose is None:
            return False
        dx, dz, dyaw = G.dock_error(*pose)
        ok = (math.hypot(dx, dz) <= C.DOCK_POS_TOL
              and abs(dyaw) <= C.DOCK_YAW_TOL)
        if order not in self._said:
            self._said.add(order)
            print("[R2]          R3 docked for %s: %.0f mm along, %.0f mm "
                  "across, %.1f deg -> %s" % (order, dx * 1000, dz * 1000,
                                             math.degrees(dyaw),
                                             "OK" if ok else "REFUSED (off the "
                                             "mark)"), flush=True)
        self.dock_checks[order] = (dx, dz, dyaw, ok)
        return ok

    def loaded(self, order, names):
        self.pipe.set_stage(order, self.P.LOADED, ", ".join(names))


class PipelineBrain(ScriptBrain):
    """Level 4: test strips, but R3 is real and talks through the database."""

    def __init__(self, plan, link, ward="Ward 3"):
        ScriptBrain.__init__(self, plan)
        self.link = link
        self.ward = ward

    def discharge_allowed(self, order):
        return self.link.docked_ok(order)

    def on_staged(self, order, k):
        ScriptBrain.on_staged(self, order, k)
        self.link.staged(order, k, self.ward)

    def on_loaded(self, order, names):
        ScriptBrain.on_loaded(self, order, names)
        self.link.loaded(order, names)


LEVEL4_PLAN = [
    (1.5, "STRIP_L4_A1", "MED-104", "ORD-A"),
    (4.0, "STRIP_L4_A2", "MED-101", "ORD-A"),
    (6.5, "STRIP_L4_B1", "MED-106", "ORD-B"),
]


def _open_pipeline(path):
    import pipeline as P
    return P, P.Pipeline(path, actor="R2")


def _run_until(io, car, done, t_max, pending=(), brain=None, link=None):
    pending = list(pending)
    last_beat = -1e9
    while io.step():
        now = io.now()
        while pending and pending[0][0] <= now:
            _, name, med, order = pending.pop(0)
            spawn_strip(io, name, med, yaw=0.15 * len(pending))
            if brain is not None:
                brain.spawned += 1
            car.say("R1 (stand-in) released %s for %s" % (name, order))
        car.tick()
        if now - last_beat >= 4.0:
            last_beat = now
            print("[R2]          " + car.summary(), flush=True)
            if link is not None:
                try:
                    link.pipe.publish_robot("R2", mode=car.job["kind"]
                                            if car.job else "IDLE",
                                            detail=car.summary())
                except Exception:
                    pass
        if done() or now > t_max:
            # a few more ticks so whatever the other robots wrote this tick
            # has landed before anything is measured
            for _ in range(60):
                if not io.step():
                    break
                car.tick()
            return now
    return io.now()


def _near_tray(io, name):
    node = io.robot.getFromDef(name)
    tray = io.robot.getFromDef("WARD_TRAY")
    if node is None or tray is None:
        return False, "missing"
    d = math.dist(node.getPosition(), tray.getPosition())
    return d < 0.20, "%.0f mm from the ward tray" % (d * 1000)


def level4(io):
    ck = Checklist(4, "R2 HANDS TO R3 (the mini tank docks, loads, delivers)",
                   io.robot)
    db = os.path.join(PROJECT, "data", "levels.db")
    P, pipe = _open_pipeline(db)
    link = R3Link(io, pipe)
    link.reset()
    ck.note("database: %s" % db)
    ck.note("ORD-A (2 strips) then ORD-B (1 strip). R3 delivers each to the "
            "ward tray and comes back.")
    brain = PipelineBrain(LEVEL4_PLAN, link)
    car = Carousel(io, brain)

    def done():
        return all(pipe.stage(o) == P.DELIVERED for o in ("ORD-A", "ORD-B"))

    t_end = _run_until(io, car, done, 420.0, LEVEL4_PLAN, brain, link)
    ck.note("finished at t = %.1f s" % t_end)

    ck.section("A. R2 sorted and staged both orders")
    for o in ("ORD-A", "ORD-B"):
        ck.check("%s staged" % o, o in brain.staged,
                 "C%d" % (brain.staged[o] + 1) if o in brain.staged else "")

    ck.section("B. R3 docked on the mark before R2 opened the shutter")
    for o in ("ORD-A", "ORD-B"):
        d = link.dock_checks.get(o)
        ck.check("%s: R3 within %.0f mm / %.0f deg of the dock" % (
            o, C.DOCK_POS_TOL * 1000, math.degrees(C.DOCK_YAW_TOL)),
            d is not None and d[3],
            "" if d is None else "%.0f mm, %.1f deg" % (
                math.hypot(d[0], d[1]) * 1000, math.degrees(d[2])))

    ck.section("C. The strips went with R3, all the way to the ward")
    for o in ("ORD-A", "ORD-B"):
        ck.check("%s DELIVERED (database)" % o, pipe.stage(o) == P.DELIVERED,
                 pipe.stage(o) or "no row")
    for _, name, _, o in LEVEL4_PLAN:
        ok, why = _near_tray(io, name)
        ck.check("%s is on the ward tray" % name, ok, why)

    ck.section("D. Everything back at rest")
    ck.check("carousel empty", all(c.state == "FREE" for c in car.comps))
    ck.check("shutter closed", abs(io.shutter_angle()) < C.SHUTTER_TOL)
    ck.check("no faults", not car.faults, "; ".join(t for _, t in car.faults))
    ok = ck.finish()
    while io.step():
        car.tick()
    return ok


# ═══════════════════════════════════════════════════════════════════════
#  LEVEL 5 -- end to end, orders from R1's database
# ═══════════════════════════════════════════════════════════════════════

class R1Brain:
    """Which order a strip belongs to, and when an order is complete, read
    straight from R1's own tables in the shared database.

    A strip's DEF says which shelf it came from (STRIP_T3B4_1 -> tier 3),
    each tier has exactly one arm (R1_T3), and an arm works one line item at
    a time -- still IN_PROGRESS when its strip lands in the funnel, because
    R1 records the pick only after the drop. So the arm's current item names
    the order the moment the strip arrives, without changing R1 at all.
    """

    def __init__(self, pipe, link):
        self.pipe = pipe
        self.db = pipe.db
        self.link = link
        self.boot_ts = time.time()
        self.staged = {}
        self.loaded = {}
        self.seen_orders = set()

    def _q(self, sql, args=()):
        try:
            return self.db.execute(sql, args).fetchall()
        except Exception:
            return []

    def identify(self, name):
        m = re.match(r"STRIP_T(\d+)B\d+_\d+", name)
        order = None
        if m:
            rows = self._q("SELECT order_id FROM order_items WHERE status="
                           "'IN_PROGRESS' AND claimed_by=?",
                           ("R1_T%s" % m.group(1),))
            if len(rows) == 1:
                order = rows[0][0]
        if order is None:
            rows = self._q("SELECT order_id FROM events WHERE action='PICKED' "
                           "AND detail LIKE ? AND ts>=? ORDER BY event_id DESC "
                           "LIMIT 1", (name + " %", self.boot_ts))
            if rows:
                order = rows[0][0]
        if order is not None and order not in self.seen_orders:
            self.seen_orders.add(order)
            try:
                P = self.link.P
                if self.pipe.stage(order) is None:
                    self.pipe.start_order(order, self.ward_of(order), P.SORTING)
                else:
                    self.pipe.set_stage(order, P.SORTING, "first strip in R2")
            except Exception:
                pass
        return order

    def ward_of(self, order):
        rows = self._q("SELECT ward FROM orders WHERE order_id=?", (order,))
        return rows[0][0] if rows else "Ward ?"

    def picked(self, order):
        rows = self._q("SELECT detail FROM events WHERE order_id=? AND "
                       "action='PICKED' AND ts>=?", (order, self.boot_ts))
        return {str(r[0]).split()[0] for r in rows if r[0]}

    def order_complete(self, order, names):
        rows = self._q("SELECT status FROM orders WHERE order_id=?", (order,))
        if not rows or rows[0][0] != "READY_FOR_R2":
            return False
        return self.picked(order) <= set(names)

    def discharge_allowed(self, order):
        return self.link.docked_ok(order)

    def on_staged(self, order, k):
        self.staged[order] = k
        self.link.staged(order, k, self.ward_of(order))

    def on_loaded(self, order, names):
        self.loaded[order] = list(names)
        self.link.loaded(order, names)

    def upcoming_order(self):
        rows = self._q("SELECT i.order_id FROM order_items i JOIN orders o ON "
                       "o.order_id=i.order_id WHERE i.status='IN_PROGRESS' "
                       "ORDER BY o.created_at LIMIT 1")
        return rows[0][0] if rows else None

    def r1_orders(self):
        return [r[0] for r in self._q("SELECT order_id FROM orders ORDER BY "
                                      "created_at")]

    def r1_busy(self):
        rows = self._q("SELECT COUNT(*) FROM order_items WHERE status IN "
                       "('PENDING','IN_PROGRESS')")
        return rows[0][0] if rows else 0


def level5(io):
    ck = Checklist(5, "END TO END (R1 picks, R2 sorts, R3 delivers)", io.robot)
    P, pipe = _open_pipeline(None)          # R1's own pharmacy.db
    link = R3Link(io, pipe)
    link.reset()
    brain = R1Brain(pipe, link)
    car = Carousel(io, brain)
    ck.note("orders come from R1's database; nothing here is scripted.")

    t_first = [None]

    def done():
        orders = brain.r1_orders()
        if not orders:
            return False
        if t_first[0] is None:
            t_first[0] = io.now()
            print("[R2]          R1 queued: %s" % ", ".join(orders), flush=True)
        return all(pipe.stage(o) in (P.DELIVERED, P.FAILED) for o in orders)

    t_end = _run_until(io, car, done, float(os.environ.get("R2_L5_TMAX", 900)),
                       link=link)
    orders = brain.r1_orders()
    ck.note("finished at t = %.1f s; R1's orders: %s" % (t_end,
                                                          ", ".join(orders)))

    ck.section("A. Every strip R1 picked reached R2")
    for o in orders:
        picked = sorted(brain.picked(o))
        caught = [n for n in picked if n in car.strips]
        ck.check("%s: %d picked by R1, %d caught by R2" % (o, len(picked),
                                                          len(caught)),
                 picked and len(caught) == len(picked), ", ".join(picked))

    ck.section("B. Sorted, staged, loaded, delivered")
    for o in orders:
        ck.check("%s staged in its own compartment" % o, o in brain.staged,
                 "C%d" % (brain.staged[o] + 1) if o in brain.staged else "")
        d = link.dock_checks.get(o)
        ck.check("%s: R3 on the dock mark when R2 discharged" % o,
                 d is not None and d[3], "" if d is None else "%.0f mm, %.1f deg"
                 % (math.hypot(d[0], d[1]) * 1000, math.degrees(d[2])))
        ck.check("%s DELIVERED" % o, pipe.stage(o) == P.DELIVERED,
                 pipe.stage(o) or "no pipeline row")
        for n in sorted(brain.picked(o)):
            ok, why = _near_tray(io, n)
            ck.check("%s is on the ward tray" % n, ok, why)

    ck.section("C. At rest")
    ck.check("no faults", not car.faults, "; ".join(t for _, t in car.faults))
    ck.check("shutter closed", abs(io.shutter_angle()) < C.SHUTTER_TOL)
    ok = ck.finish()
    while io.step():
        car.tick()
    return ok
