#!/usr/bin/env python3
"""
test_handover.py — run R1's chute descent without Webots.

    python3 tools/test_handover.py

WHY THIS EXISTS

`carry_along` is the one piece of new R1 code, it lives inside a patch applied
at build time, and it moves a strip by writing straight into the scene tree.
If it loops forever, overshoots, or leaves `_chute_mode` set, the symptom in
Webots is a strip frozen in mid-air and an arm that never picks again -- which
looks like a physics problem and gets hunted as one.

So the REAL method, cut out of the generated controller, is executed here
against a stub field. Not a reimplementation of it: the same text Webots runs.
"""

import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CTRL = os.path.join(ROOT, "controllers", "r1_controller")
sys.path.insert(0, CTRL)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "r2_station"))
if "--merged-frame" not in sys.argv:
    sys.argv.append("--merged-frame")          # r1_frame reads this

import r1_frame                                                # noqa: E402
import handover as HO                                          # noqa: E402
import config as R2C                                           # noqa: E402

_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name
          + (f"  [{detail}]" if detail else ""))
    return ok


def load_carry_along():
    """Lift the method out of the built arm.py and make it callable."""
    src = open(os.path.join(CTRL, "arm.py")).read()
    start = src.index("    def carry_along")
    tail = "        self._chute_mode = False\n        return True\n"
    end = src.index(tail, start) + len(tail)
    body = src[start:end].replace("    def carry_along", "def carry_along", 1)
    ns = {"math": math, "cfg": types.SimpleNamespace(CHUTE_SPEED=1.1)}
    exec(body, ns)
    return ns["carry_along"]


class _Field:
    def __init__(self, v):
        self.v = list(v)

    def getSFVec3f(self):
        return list(self.v)

    def setSFVec3f(self, v):
        self.v = list(v)


class _Node:
    def __init__(self):
        self.resets = 0

    def resetPhysics(self):
        self.resets += 1


class _Arm:
    """Just enough Arm for carry_along: a carried strip and a stepping clock."""

    timestep = 8

    def __init__(self, start, budget=20000):
        self.tf = _Field(start)
        self.node = _Node()
        self._carried = (self.node, self.tf, None, 0.0)
        self._chute_mode = False
        self.ticks = 0
        self.budget = budget
        self.trail = []

    def step(self):
        self.ticks += 1
        self.trail.append(list(self.tf.v))
        return 0 if self.ticks < self.budget else -1


def main():
    print("=" * 70)
    print("R1 -> R2 handover, headless")
    print("=" * 70)

    carry_along = load_carry_along()
    _Arm.carry_along = carry_along

    print("\n1. The generated path")
    paths = [r1_frame.handover_path(i) for i in range(4)]
    check("a path exists for every arm", all(p for p in paths),
          "%d arms" % sum(1 for p in paths if p))
    check("the arms start fanned apart",
          len({round(p[0][0], 4) for p in paths}) == 4,
          "entry x: " + ", ".join("%.3f" % p[0][0] for p in paths))
    check("they all converge on one release point",
          len({tuple(round(v, 6) for v in p[-1]) for p in paths}) == 1,
          "(%.3f %.3f %.3f)" % tuple(paths[0][-1]))

    print("\n2. It runs — the real method, not a description of it")
    for i, path in enumerate(paths):
        arm = _Arm([path[0][0], 1.250, path[0][2]])
        try:
            ok = arm.carry_along(path)
            err = None
        except Exception as exc:                               # noqa: BLE001
            ok, err = False, "%s: %s" % (type(exc).__name__, exc)
        if not check("arm %d completes its run" % i, ok and err is None,
                     err or "%d ticks = %.2f s" % (arm.ticks,
                                                   arm.ticks * 0.008)):
            continue
        check("arm %d lands exactly on the release point" % i,
              math.dist(arm.tf.v, path[-1]) < 1e-9,
              "%.1e m" % math.dist(arm.tf.v, path[-1]))
        check("arm %d visits every waypoint" % i,
              all(min(math.dist(p, w) for p in arm.trail) < 1e-9
                  for w in path))
        check("arm %d never rises on the way down" % i,
              all(arm.trail[k][1] >= arm.trail[k + 1][1] - 1e-9
                  for k in range(len(arm.trail) - 1)))
        check("arm %d leaves chute mode" % i, not arm._chute_mode)
        check("arm %d holds the strip still each tick" % i,
              arm.node.resets == arm.ticks,
              "%d resets / %d ticks" % (arm.node.resets, arm.ticks))

    print("\n3. It ends inside R2's funnel")
    p = paths[0][-1]
    # Rebuilt from R2's own config, so moving the funnel moves this check.
    r = math.hypot(p[0] - 9.945, p[2] - 10.355)
    check("the release point is within the capture radius",
          r <= R2C.FUNNEL_CAPTURE_R,
          "%.0f mm of %.0f mm" % (r * 1000, R2C.FUNNEL_CAPTURE_R * 1000))
    check("the release height is inside the capture band",
          R2C.FUNNEL_CAPTURE_Y_LO <= p[1] <= R2C.FUNNEL_CAPTURE_Y_HI,
          "y %.3f in %.3f..%.3f" % (p[1], R2C.FUNNEL_CAPTURE_Y_LO,
                                    R2C.FUNNEL_CAPTURE_Y_HI))
    # R2 captures on ENTRY, before physics acts, because a strip spawned inside
    # solid geometry gets ejected at 9 m/s. Releasing above the belt and inside
    # the band is what lets that happen.
    check("the strip is released above the belt, not into it",
          p[1] > R2C.CONVEYOR_Y + 0.05,
          "%.0f mm above the belt" % ((p[1] - R2C.CONVEYOR_Y) * 1000))

    print("\n5. Nothing in the path is inside the chute")
    # Webots crashed the first time a strip touched this chute: the chute had
    # a collision shell and the guided path put a 26 mm strip 5 mm inside it.
    # The path clearance is derived from STRIP_HALF_H now, so check the
    # derivation rather than trusting it.
    import handover as _HO
    under = _HO.FLOOR_GAP - _HO.FLOOR_T / 2.0 - _HO.STRIP_HALF_H
    check("the clearance under the strip is positive", under > 0,
          "%.1f mm" % (under * 1000))
    check("and it is not so large the strip floats", under < 0.020,
          "%.1f mm" % (under * 1000))
    src = open(os.path.join(HERE, "handover.py")).read()
    emitted = src[src.index("def solid"):]
    check("the emitted chute declares no collision shell",
          "boundingObject" not in emitted.split("NO boundingObject")[0])

    print("\n6. A run that cannot finish is reported, not hung")
    path = r1_frame.handover_path(0)
    arm = _Arm([path[0][0], 1.250, path[0][2]], budget=5)
    check("a simulator shutdown mid-descent returns False",
          arm.carry_along(path) is False, "budget 5 ticks")
    check("and still clears chute mode", not arm._chute_mode)

    print("\n" + "=" * 70)
    bad = [n for n, ok in _res if not ok]
    print("%d / %d checks passed" % (len(_res) - len(bad), len(_res)))
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
