#!/usr/bin/env python3
"""
test_carousel.py -- the carousel R2 without Webots.
====================================================

    python3 controllers/r2_carousel/test_carousel.py

Runs the SAME carousel_core.Carousel that Webots runs, against a fake IO whose
stepper and servo move at the configured speeds, and checks the geometry the
PROTO is generated from. It is the quick check before opening a level world:
if this fails, the world will too, and this tells you why in one line.

Sections
  1. geometry     the numbers agree with each other and with R1
  2. sorting      mixed orders each end up in their own compartment
  3. discharge    only when allowed; a strip arriving meanwhile waits
  4. edge cases   unknown order, carousel full, late strip
"""

import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

import carousel_config as C                         # noqa: E402
import carousel_geometry as G                       # noqa: E402
from carousel_core import (Carousel, STORED, HANDED, NECK,   # noqa: E402
                           FREE, STAGED)

_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name
          + (("   [" + detail + "]") if detail else ""))
    return ok


# ═══════════════════════════════════════════════════════════════════════
#  fake IO: motors that move at their real speeds, strips as dicts
# ═══════════════════════════════════════════════════════════════════════

class FakeIO:
    def __init__(self, arrivals=()):
        self.t = 0.0
        self._dt = C.CONTROL_PERIOD_MS / 1000.0
        self.rotor = 0.0
        self.rotor_goal = 0.0
        self.shutter = 0.0
        self.shutter_goal = 0.0
        self.arrivals = sorted(arrivals)       # [(t, name, size)]
        self.loose = {}                        # name -> handle, in the funnel
        self.poses = {}                        # handle -> (pos, quat)
        self.taken = set()
        self.max_rotor_step = 0.0

    def now(self):
        return self.t

    def dt(self):
        return self._dt

    def step(self):
        self.t += self._dt
        d = self.rotor_goal - self.rotor
        s = C.ROTOR_SPEED * self._dt
        self.rotor += max(-s, min(s, d))
        d = self.shutter_goal - self.shutter
        s = C.SHUTTER_SPEED * self._dt
        self.shutter += max(-s, min(s, d))
        while self.arrivals and self.arrivals[0][0] <= self.t:
            _, name, size = self.arrivals.pop(0)
            self.loose[name] = {"name": name, "size": size}
        return True

    def rotor_angle(self):
        return self.rotor

    def command_rotor(self, target):
        self.max_rotor_step = max(self.max_rotor_step,
                                  abs(target - self.rotor))
        self.rotor_goal = target

    def shutter_angle(self):
        return self.shutter

    def command_shutter(self, target):
        self.shutter_goal = target
        if target > 0.5:
            self.opened_at = getattr(self, "opened_at", None) or self.t

    def new_strips_in_funnel(self):
        out = []
        for name, h in list(self.loose.items()):
            pos = (C.R1_RELEASE[0], C.CAPTURE_Y_HI - 0.002, C.R1_RELEASE[2])
            out.append((name, h, pos, G.q_from_m(G.strip_flat_m_station(0.0)),
                        h["size"]))
        return out

    def take(self, h):
        self.loose.pop(h["name"], None)
        self.taken.add(h["name"])

    def set_strip_pose(self, h, pos, quat):
        self.poses[h["name"]] = (pos, quat)

    def container_station(self):
        return G.dock_container_station(), C.DOCK_R3_YAW

    def hand_over(self, nodes, poses, quats):
        pass


class Brain:
    def __init__(self, orders, expected, allow=lambda o: True):
        self.orders = dict(orders)            # name -> order
        self.expected = dict(expected)
        self.allow = allow
        self.staged, self.loaded = {}, {}
        self.asked = {}

    def identify(self, name):
        self.asked[name] = self.asked.get(name, 0) + 1
        return self.orders.get(name)

    def order_complete(self, order, names):
        return len(names) >= self.expected.get(order, 99)

    def discharge_allowed(self, order):
        return self.allow(order)

    def on_staged(self, order, k):
        self.staged[order] = k

    def on_loaded(self, order, names):
        self.loaded[order] = list(names)

    def upcoming_order(self):
        return None


def run(io, car, seconds):
    end = io.t + seconds
    while io.t < end:
        io.step()
        car.tick()


STRIP = (0.080, 0.026, 0.008)
BIG = (0.090, 0.032, 0.009)


# ═══════════════════════════════════════════════════════════════════════

def geometry():
    print("\n1. Geometry")
    p = G.compartment_slot(0, 0.0, C.PLATE_TOP_Y)
    check("C1 is under the funnel at rotor 0",
          math.hypot(p[0] - C.FUNNEL_X, p[2] - C.FUNNEL_Z) < 1e-9)
    for k in range(C.N_COMPARTMENTS):
        r = G.rotor_for_fill(k, 0.0)
        ok_fill = G.compartment_at(C.FILL_ANGLE, r) == k
        r2 = G.rotor_for_discharge(k, r)
        ok_dis = G.compartment_at(C.DISCHARGE_ANGLE, r2) == k
        if not (ok_fill and ok_dis):
            break
    check("every compartment can be sent to the funnel and to the hole",
          ok_fill and ok_dis)
    worst = max(abs(G.rotor_for_fill(k, a) - a)
                for k in range(C.N_COMPARTMENTS)
                for a in [i * 0.3 for i in range(-40, 40)])
    check("the rotor never turns more than half a turn", worst <= math.pi + 1e-9,
          "worst %.0f deg" % math.degrees(worst))

    # the funnel ends in a SLOT (long side radial). Everything that falls
    # through it must land inside ONE compartment: the whole outline clear
    # of the hub, the rim and both dividers.
    a, b, rc = (C.FUNNEL_SLOT_L / 2.0, C.FUNNEL_SLOT_W / 2.0,
                C.FUNNEL_SLOT_CORNER_R)

    def in_slot(u, w):
        if abs(u) > a or abs(w) > b:
            return False
        du, dw = max(0.0, abs(u) - (a - rc)), max(0.0, abs(w) - (b - rc))
        return du * du + dw * dw <= rc * rc + 1e-12

    outline = []
    for cu, cw, a0 in ((a - rc, b - rc, 0), (-(a - rc), b - rc, 90),
                       (-(a - rc), -(b - rc), 180), (a - rc, -(b - rc), 270)):
        for i in range(31):
            t = math.radians(a0 + 3.0 * i)
            outline.append((cu + rc * math.cos(t), cw + rc * math.sin(t)))
    rim = hub = div = 1.0
    for u, w in outline:
        d = C.PITCH_R + u                   # along the compartment's centre line
        r = math.hypot(d, w)
        rim = min(rim, C.RIM_R - C.RIM_T - r)
        hub = min(hub, r - C.HUB_R)
        div = min(div, r * math.sin(C.PITCH_ANGLE / 2.0 - math.atan2(abs(w), d))
                  - C.DIVIDER_T / 2.0)
    check("the funnel's slot outlet lies inside one compartment",
          min(rim, hub, div) > 0.001,
          "%.1f mm from the rim, %.1f from a divider, %.0f from the hub"
          % (rim * 1000, div * 1000, hub * 1000))
    L, W, _ = C.STRIP_MAX
    worst = None
    for tilt in (-2.0, 0.0, 2.0):
        t = math.radians(tilt)
        corners = [(su * L / 2 * math.cos(t) - sw * W / 2 * math.sin(t),
                    su * L / 2 * math.sin(t) + sw * W / 2 * math.cos(t))
                   for su in (-1, 1) for sw in (-1, 1)]
        if not all(in_slot(u, w) for u, w in corners):
            worst = tilt
    check("the biggest strip (%.0f x %.0f mm) passes the slot, even turned "
          "2 deg" % (L * 1000, W * 1000), worst is None,
          "" if worst is None else "stuck at %+.0f deg" % worst)
    check("the rotor clears the funnel's outlet",
          C.FUNNEL_NECK_BOTTOM_Y > C.ROTOR_TOP_Y + 0.002)
    check("a full compartment's stack stays below the rotor top",
          3 * BIG[2] + 3 * C.STACK_GAP < C.MAX_STACK_H)
    edge = C.PITCH_ANGLE / 2.0 - math.atan2(C.DIVIDER_T / 2.0, C.HOLE_R_IN)
    check("the discharge hole is inside one compartment",
          C.HOLE_HALF_ANGLE < edge, "+-%.1f deg of +-%.1f"
          % (math.degrees(C.HOLE_HALF_ANGLE), math.degrees(edge)))
    check("closed, the shutter covers the hole",
          C.SHUTTER_HALF_ANGLE > C.HOLE_HALF_ANGLE and C.SHUTTER_R_IN < C.HOLE_R_IN
          and C.SHUTTER_R_OUT > C.HOLE_R_OUT)
    check("open, the shutter is clear of the hole",
          C.SHUTTER_OPEN - C.SHUTTER_HALF_ANGLE > C.HOLE_HALF_ANGLE + 0.02)
    check("open, the shutter misses the legs",
          C.SHUTTER_R_OUT < C.LEG_R - C.LEG_SIZE)
    check("the discharge chute starts under the shutter",
          C.CHUTE_START_Y + C.CHUTE_WALL_H < C.SHUTTER_TOP_Y - C.SHUTTER_T)
    check("the chute starts behind the hole",
          C.CHUTE_START_X < C.AXIS_X + C.HOLE_R_IN * math.cos(C.HOLE_HALF_ANGLE))
    check("the chute ends over R3's container",
          abs(C.CHUTE_EXIT_X - C.DOCK_CONT_X) < C.R3_CONT_OUT[0] / 2.0 - 0.01
          and C.CHUTE_EXIT_Y > C.R3_CONT_RIM_Y + 0.01)

    print("\n   ...and with R1")
    path = os.path.join(PROJECT, "controllers", "r1_controller", "r1_frame.py")
    rel = None
    try:
        m = re.search(r"HANDOVER_TAIL = \[\n(.*?)\n\]", open(path, encoding="utf-8").read(), re.S)
        pts = re.findall(r"\[([-\d.]+), ([-\d.]+), ([-\d.]+)\]", m.group(1))
        rel = tuple(float(v) for v in pts[-1])
    except Exception:
        pass
    if rel is None:
        check("R1's generated frame has a handover path", False, path)
    else:
        s = G.world_to_station(rel)
        check("config's copy of R1's release point matches r1_frame.py",
              math.dist(s, C.R1_RELEASE) < 0.002,
              "(%.3f, %.3f, %.3f)" % s)
        check("R1 releases inside the funnel mouth",
              math.hypot(s[0] - C.FUNNEL_X, s[2] - C.FUNNEL_Z)
              < C.FUNNEL_MOUTH_R - 0.03)
        check("R1 releases ABOVE the capture band: R2 never takes a strip R1 "
              "still holds", s[1] > C.CAPTURE_Y_HI + 0.005,
              "%.3f vs %.3f" % (s[1], C.CAPTURE_Y_HI))
    # R1's front uprights stand at world z = 10.235 (measured in the world)
    back = min(G.station_to_world(G.polar(C.LEG_R, a, 0.0))[2]
               for a in C.LEG_ANGLES) - C.LEG_SIZE / 2.0
    check("R2's rear legs clear R1's rack", back > 10.235 + 0.03,
          "%.0f mm clear" % ((back - 10.235) * 1000))
    board_back = G.station_to_world((C.FLOOR_BOARD_X[0], 0.0, 0.0))[2]
    check("R2's floor board clears R1's rack", board_back > 10.235 + 0.02,
          "%.0f mm clear" % ((board_back - 10.235) * 1000))
    # each foot's four screws sit 21.5 mm from its centre; keep them 10 mm
    # in from the board's edges so the plywood does not split
    room = min(min(x - C.FLOOR_BOARD_X[0], C.FLOOR_BOARD_X[1] - x,
                   C.FLOOR_BOARD_HALF_W - abs(z))
               for x, _, z in (G.polar(C.LEG_R, a, 0.0) for a in C.LEG_ANGLES))
    check("every foot's screws are 10 mm inside the floor board",
          room - 0.0215 >= 0.010, "%.0f mm" % ((room - 0.0215) * 1000))
    nose = C.DOCK_R3_X - C.R3_LENGTH / 2.0
    front = max(G.polar(C.LEG_R, a, 0.0)[0] for a in C.LEG_ANGLES) \
        + C.LEG_SIZE / 2.0
    check("docked, R3's nose clears R2's front legs", nose > front + 0.05,
          "%.0f mm" % ((nose - front) * 1000))
    check("...and R2's floor board", nose > C.FLOOR_BOARD_X[1] + 0.05,
          "%.0f mm" % ((nose - C.FLOOR_BOARD_X[1]) * 1000))


def sorting():
    print("\n2. Sorting mixed orders")
    arr = [(0.5, "S_A1", BIG), (3.0, "S_B1", STRIP), (5.5, "S_A2", STRIP),
           (8.0, "S_C1", STRIP), (10.5, "S_C2", STRIP)]
    orders = {"S_A1": "A", "S_A2": "A", "S_B1": "B", "S_C1": "C", "S_C2": "C"}
    io = FakeIO(arr)
    brain = Brain(orders, {"A": 2, "B": 1, "C": 2}, allow=lambda o: False)
    car = Carousel(io, brain, verbose=False)
    run(io, car, 16.0)
    comp = {}
    for s in car.strips.values():
        comp.setdefault(s.order, set()).add(s.comp)
    check("all five captured", len(car.strips) == 5)
    check("each order in exactly one compartment",
          all(len(v) == 1 for v in comp.values()), str(comp))
    check("three different compartments", len({min(v) for v in comp.values()}) == 3)
    check("all stored", all(s.state == STORED for s in car.strips.values()))
    check("all three orders staged", set(brain.staged) == {"A", "B", "C"})
    a = [car.strips[n] for n in ("S_A1", "S_A2")]
    check("stacked, not overlapping",
          a[1].slot_y - a[0].slot_y >= (a[0].thickness + a[1].thickness) / 2.0,
          "%.1f mm apart" % ((a[1].slot_y - a[0].slot_y) * 1000))
    # where the fake scene says each strip is, against the rotor angle
    bad = []
    for s in car.strips.values():
        pos, _ = io.poses[s.name]
        r, ang = G.radius_angle(pos)
        if G.compartment_at(ang, io.rotor) != s.comp:
            bad.append(s.name)
    check("every strip is drawn inside its compartment", not bad, ", ".join(bad))
    return io, car, brain


def discharge():
    print("\n3. Discharge")
    arr = [(0.5, "S_A1", BIG), (2.5, "S_A2", STRIP), (6.2, "S_X1", STRIP)]
    orders = {"S_A1": "A", "S_A2": "A", "S_X1": "X"}
    gate = {"open": False}
    io = FakeIO(arr)
    brain = Brain(orders, {"A": 2, "X": 5}, allow=lambda o: gate["open"])
    car = Carousel(io, brain, verbose=False)
    run(io, car, 5.0)
    check("A staged, nothing discharged while R3 is away",
          "A" in brain.staged and not brain.loaded and io.shutter == 0.0)
    gate["open"] = True
    t_allow = io.t
    run(io, car, 9.0)
    t_open = getattr(io, "opened_at", None)
    check("once allowed, the shutter opens (after the rotor turns)",
          t_open is not None and t_open - t_allow < 3.0,
          "%.2f s after R3 was allowed" % ((t_open or 0) - t_allow))
    check("A handed over", brain.loaded.get("A") == ["S_A1", "S_A2"])
    check("A's strips are in the box",
          all(car.strips[n].state == HANDED for n in ("S_A1", "S_A2")))
    floor = G.dock_container_station()
    ok = True
    for n in ("S_A1", "S_A2"):
        p, _ = io.poses[n]
        ok &= abs(p[0] - floor[0]) < 0.01 and abs(p[2] - floor[2]) < 0.01 \
            and p[1] > floor[1]
    check("...at the container's centre, above its floor", ok)
    check("a strip that arrived mid-discharge waited, then was sorted",
          car.strips["S_X1"].state == STORED)
    check("the shutter is closed again", io.shutter == 0.0)
    check("A's compartment is free for the next order",
          car.comps[brain.staged["A"]].state == FREE)


def edges():
    print("\n4. Edge cases")
    io = FakeIO([(0.5, "S_Q", STRIP)])
    brain = Brain({}, {}, allow=lambda o: False)
    car = Carousel(io, brain, verbose=False)
    run(io, car, 3.0)
    check("a strip nobody can identify waits in the neck (no crash, no guess)",
          car.strips["S_Q"].state == NECK and car.strips["S_Q"].comp is None)
    brain.orders["S_Q"] = "Q"
    brain.expected["Q"] = 1
    run(io, car, 3.0)
    check("...and is sorted as soon as it is identified",
          car.strips["S_Q"].state == STORED)

    arr = [(0.5 + i * 2.0, "S_%d" % i, STRIP) for i in range(7)]
    io = FakeIO(arr)
    brain = Brain({"S_%d" % i: "O%d" % i for i in range(7)},
                  {"O%d" % i: 1 for i in range(7)}, allow=lambda o: False)
    car = Carousel(io, brain, verbose=False)
    run(io, car, 18.0)
    full = sum(1 for c in car.comps if c.state == STAGED)
    check("six orders fill the six compartments", full == 6)
    check("a seventh waits in the neck instead of mixing",
          car.strips["S_6"].state == NECK)
    check("no faults on the way", not car.faults)


def main():
    print("=" * 70)
    print("carousel R2 -- headless")
    print("=" * 70)
    geometry()
    sorting()
    discharge()
    edges()
    bad = [n for n, ok in _res if not ok]
    print("\n" + "=" * 70)
    print("%d / %d checks passed" % (len(_res) - len(bad), len(_res)))
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
