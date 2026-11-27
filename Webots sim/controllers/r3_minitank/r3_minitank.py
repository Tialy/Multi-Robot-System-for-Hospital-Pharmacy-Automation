#!/usr/bin/env python3
"""
r3_minitank.py -- R3, the mini tank: dock at R2, take one order, deliver it.
============================================================================

R3 is deliberately simple here. The team is not changing R3 this sprint, so
this controller only has to do what R2's demo needs, and do it reliably:

    wait for a DELIVER task in the pipeline database
      -> drive to the dock in front of R2, nose in, and stop on the mark
      -> say DOCKED, wait for R2 to say LOADED
      -> back out, drive to the ward, hand the strips over, say DELIVERED
      -> take the next task, or go home

POSE comes from the supervisor (ground truth), marked SUPERVISOR below. The
real robot gets it from its LiDAR map; the planner above does not change.

    controllerArgs [ "--db=data/levels.db" "--route=bench" ]
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "controllers", "r2_carousel"))
sys.path.insert(0, os.path.join(PROJECT, "backend"))

from controller import Supervisor          # noqa: E402

import carousel_config as C                # noqa: E402
import carousel_geometry as G              # noqa: E402
import pipeline as P                       # noqa: E402

# ── routes (world x, z) ───────────────────────────────────────────────
# The pharmacy room is open floor; a route is a few points, not a planner.
DOCK_X, DOCK_Z, DOCK_YAW = G.dock_pose_world()
APPROACH = 0.45                              # m out from the dock, on its line
APPROACH_PT = (DOCK_X - APPROACH * math.cos(DOCK_YAW),
               DOCK_Z + APPROACH * math.sin(DOCK_YAW))

ROUTES = {
    # level 4: everything inside the pharmacy room
    "bench": {"home": (7.00, 12.30), "hall": [(6.20, 12.30)],
              "ward": (4.10, 12.30), "ward_yaw": math.pi},
    # level 5: out through the pharmacy door to the ward hand-over point
    "hospital": {"home": (7.00, 12.30), "hall": [(6.20, 12.30), (2.90, 12.00)],
                 "ward": (0.60, 12.00), "ward_yaw": math.pi},
}

TRACE = bool(os.environ.get("R3_TRACE"))
V_MAX = 0.28        # m/s
V_CREEP = 0.07      # m/s, the last part of docking
W_MAX = 1.4         # rad/s
TRACK = C.R3_WIDTH - C.R3_TRACK_W            # wheel centre to wheel centre
WHEEL_R = C.R3_WHEEL_R


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tank:
    def __init__(self, route, db_path):
        self.robot = Supervisor()
        self.ts = int(self.robot.getBasicTimeStep())
        self.left = [self.robot.getDevice("left_motor")]
        self.right = [self.robot.getDevice("right_motor")]
        for m in self.left + self.right:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.node = self.robot.getSelf()                 # SUPERVISOR
        self.carried = []       # [(name, translation field, rotation field,
                                #   position in R3's frame, rotation in R3's)]
        self.route = ROUTES[route]
        self.route_name = route
        self.pipe = P.Pipeline(db_path, actor="R3")
        self.mode = "BOOT"
        self.last_pub = -1e9
        self.dock_log = []

    # ── basics ────────────────────────────────────────────────────────
    def say(self, text):
        print("[R3] t=%6.2f  %s" % (self.robot.getTime(), text), flush=True)

    def step(self):
        if self.carried:
            self._carry()
        if self.robot.step(self.ts) == -1:
            raise SystemExit(0)
        now = self.robot.getTime()
        if now - self.last_pub > 0.5:
            self.last_pub = now
            x, z, yaw = self.pose()
            try:
                self.pipe.publish_robot("R3", mode=self.mode, world_x=x,
                                        world_z=z, yaw=yaw)
            except Exception:
                pass

    def pose(self):
        p = self.node.getPosition()                      # SUPERVISOR
        m = self.node.getOrientation()
        return p[0], p[2], math.atan2(-m[6], m[0])

    def drive(self, v, w):
        if TRACE and self.robot.getTime() - getattr(self, "_tr", -1) > 0.5:
            self._tr = self.robot.getTime()
            x, z, yaw = self.pose()
            print("[R3 trace] t=%.2f pose=(%.3f, %.3f, %.1fdeg) cmd v=%.3f w=%.3f"
                  % (self._tr, x, z, math.degrees(yaw), v, w), flush=True)
        wl = (v - w * TRACK / 2.0) / WHEEL_R
        wr = (v + w * TRACK / 2.0) / WHEEL_R
        for m in self.left:
            m.setVelocity(max(-12.0, min(12.0, wl)))
        for m in self.right:
            m.setVelocity(max(-12.0, min(12.0, wr)))

    def stop(self, settle=0.3):
        self.drive(0.0, 0.0)
        end = self.robot.getTime() + settle
        while self.robot.getTime() < end:
            self.step()

    def wait(self, seconds):
        end = self.robot.getTime() + seconds
        while self.robot.getTime() < end:
            self.step()

    # ── motion primitives ─────────────────────────────────────────────
    def turn_to(self, yaw, tol=math.radians(1.5), timeout=15.0):
        t0 = self.robot.getTime()
        while self.robot.getTime() - t0 < timeout:
            e = wrap(yaw - self.pose()[2])
            if abs(e) < tol:
                break
            w = max(-W_MAX, min(W_MAX, 3.0 * e))
            if abs(w) < 0.25:
                w = math.copysign(0.25, w)
            self.drive(0.0, w)
            self.step()
        self.stop(0.15)

    def go_to(self, x, z, tol=0.04, v_max=V_MAX, timeout=90.0):
        t0 = self.robot.getTime()
        while self.robot.getTime() - t0 < timeout:
            px, pz, yaw = self.pose()
            dx, dz = x - px, z - pz
            d = math.hypot(dx, dz)
            if d < tol:
                return True
            want = math.atan2(-dz, dx)
            e = wrap(want - yaw)
            if abs(e) > 0.5:
                self.drive(0.0, max(-W_MAX, min(W_MAX, 3.0 * e)))
            else:
                v = min(v_max, 0.8 * d + 0.03) * math.cos(e)
                self.drive(v, max(-W_MAX, min(W_MAX, 3.0 * e)))
            self.step()
        self.say("go_to (%.2f, %.2f) timed out" % (x, z))
        return False

    def follow(self, points, v_max=V_MAX):
        for (x, z) in points:
            if not self.go_to(x, z, v_max=v_max):
                return False
        return True

    def creep_to_dock(self, timeout=30.0):
        """Straight in along the dock line, correcting sideways error, and
        stop with the robot's centre on the mark."""
        t0 = self.robot.getTime()
        c, s = math.cos(DOCK_YAW), math.sin(DOCK_YAW)
        while self.robot.getTime() - t0 < timeout:
            px, pz, yaw = self.pose()
            # along-track distance left to go, and cross-track error
            dx, dz = DOCK_X - px, DOCK_Z - pz
            along = dx * c - dz * s
            cross = dx * s + dz * c
            if along < 0.002:
                break
            e_yaw = wrap(DOCK_YAW - yaw)
            w = 3.0 * e_yaw - 6.0 * cross
            v = max(0.02, min(V_CREEP, 0.6 * along))
            self.drive(v, max(-0.6, min(0.6, w)))
            self.step()
        self.stop(0.4)

    def reverse(self, dist, timeout=20.0):
        x0, z0, _ = self.pose()
        t0 = self.robot.getTime()
        while self.robot.getTime() - t0 < timeout:
            x, z, _ = self.pose()
            if math.hypot(x - x0, z - z0) >= dist:
                break
            self.drive(-0.12, 0.0)
            self.step()
        self.stop(0.2)

    # ── the job ───────────────────────────────────────────────────────
    def dock(self):
        self.mode = "DOCKING"
        # outside the pharmacy (level 5's ward is past the door)? come back
        # in through the door first
        if self.pose()[0] < 3.0 and self.route["hall"]:
            self.go_to(*self.route["hall"][-1])
        # the pharmacy itself is open floor: straight to the point in front
        # of the dock, then line up and creep in
        self.go_to(*APPROACH_PT, tol=0.03)
        self.turn_to(DOCK_YAW)
        self.creep_to_dock()
        self.turn_to(DOCK_YAW, tol=math.radians(1.0))
        x, z, yaw = self.pose()
        p = self.node.getPosition()
        dx, dz, dyaw = G.dock_error(tuple(p), _m3(self.node.getOrientation()))
        self.dock_log.append((dx, dz, dyaw))
        self.say("docked: %.0f mm along, %.0f mm across, %.1f deg"
                 % (dx * 1000, dz * 1000, math.degrees(dyaw)))
        self.mode = "DOCKED"

    def at_home(self):
        x, z, _ = self.pose()
        hx, hz = self.route["home"]
        return math.hypot(x - hx, z - hz) < 0.3

    # ── the strips in the container ───────────────────────────────────
    #
    # SUPERVISOR: on the real robot the strips just lie in the box. Here R2
    # has removed their physics, so something has to move them with R3: this
    # does, every tick, from their place in the box. Nothing is created or
    # deleted -- a strip keeps the node R1 picked, from shelf to ward.

    def _frame(self):
        p = self.node.getPosition()
        m = _m3(self.node.getOrientation())
        # one tick ahead, so the strips do not trail the box while moving
        v = self.node.getVelocity()
        dt = self.ts / 1000.0
        return (p[0] + v[0] * dt, p[1] + v[1] * dt, p[2] + v[2] * dt), m

    def adopt(self, names):
        p, m = self.node.getPosition(), _m3(self.node.getOrientation())
        mt = G.m_transpose(m)
        self.carried = []
        for name in names:
            node = self.robot.getFromDef(name)
            if node is None:
                self.say("R2 said %s is in my box, but there is no such node"
                         % name)
                continue
            pw = tuple(node.getPosition())
            mw = _m3(node.getOrientation())
            pl = G.m_vec(mt, G.v_sub(pw, tuple(p)))
            ml = G.m_mul(mt, mw)
            box = abs(pl[0] - C.R3_CONT_AHEAD) < C.R3_CONT_OUT[0] / 2.0 and \
                abs(pl[2]) < C.R3_CONT_OUT[2] / 2.0
            if not box:
                self.say("%s is NOT in my box (%.0f, %.0f mm) -- leaving it"
                         % (name, pl[0] * 1000, pl[2] * 1000))
                continue
            self.carried.append((name, node.getField("translation"),
                                 node.getField("rotation"), pl, ml))
        return [c[0] for c in self.carried]

    def _carry(self):
        p, m = self._frame()
        for _, tf, rf, pl, ml in self.carried:
            tf.setSFVec3f(list(G.v_add(p, G.m_vec(m, pl))))
            rf.setSFRotation(list(G.m_to_axis_angle(G.m_mul(m, ml))))

    def unload_at_ward(self):
        """The nurse takes the strips: they go from the box onto the tray."""
        tray = self.robot.getFromDef("WARD_TRAY")
        names = [c[0] for c in self.carried]
        if tray is not None:
            base = tray.getPosition()
            for i, (_, tf, rf, pl, ml) in enumerate(self.carried):
                tf.setSFVec3f([base[0] + 0.03 * (i - 1), base[1] + 0.006 + 0.010 * i,
                               base[2] + 0.02 * (i - 1)])
                rf.setSFRotation([0.0, 1.0, 0.0, 0.4 * i])
        self.carried = []
        return names

    def loaded_names(self, order):
        row = self.pipe.db.execute("SELECT detail FROM pipeline WHERE "
                                   "order_id=?", (order,)).fetchone()
        text = (row[0] if row else "") or ""
        return [n.strip() for n in text.split(",") if n.strip()]

    def run(self):
        self.say("mini tank R3 up; route '%s', dock at (%.3f, %.3f) facing "
                 "%.0f deg" % (self.route_name, DOCK_X, DOCK_Z,
                               math.degrees(DOCK_YAW)))
        self.mode = "IDLE"
        self.wait(1.0)          # let R2 clear yesterday's tasks first
        idle_since = self.robot.getTime()
        while True:
            task = self.pipe.claim_task("R3")
            if task is None:
                if not self.at_home() and self.robot.getTime() - idle_since > 3.0:
                    self.mode = "RETURNING"
                    self.say("no more work: going home")
                    self.follow(list(reversed(self.route["hall"]))
                                + [self.route["home"]])
                    self.stop()
                    self.mode = "IDLE"
                self.wait(0.5)
                continue
            order = task["order_id"]
            target = task["target"] or {}
            self.say("task #%d: deliver %s (compartment C%s) to %s"
                     % (task["task_id"], order, target.get("compartment", "?"),
                        target.get("ward", "?")))
            self.pipe.set_stage(order, P.DOCKING, "R3 on its way to R2")
            loaded = False
            for attempt in (1, 2, 3):
                self.dock()
                self.pipe.set_stage(order, P.DOCKED, "R3 at the dock "
                                    "(attempt %d)" % attempt)
                t0 = self.robot.getTime()
                while self.robot.getTime() - t0 < 12.0:
                    if self.pipe.stage(order) == P.LOADED:
                        loaded = True
                        break
                    self.wait(0.25)
                if loaded:
                    break
                # R2 did not discharge: it refuses when R3 is off the mark.
                # Back out and come in again rather than wait forever.
                self.say("R2 has not loaded %s; re-docking" % order)
                self.pipe.set_stage(order, P.DOCKING, "re-docking")
                self.reverse(APPROACH * 0.8)
            if not loaded:
                self.say("could not get %s loaded -- task failed" % order)
                self.pipe.set_stage(order, P.FAILED, "R3 could not dock")
                self.pipe.complete_task(task["task_id"], False, "not loaded")
                self.reverse(APPROACH * 0.8)
                self.mode = "IDLE"
                idle_since = self.robot.getTime()
                continue
            carried = len(self.adopt(self.loaded_names(order)))
            self.say("%s loaded: %d strip(s) in my container" % (order, carried))
            self.pipe.set_stage(order, P.DELIVERING, "%d strip(s)" % carried)
            self.mode = "DELIVERING"
            self.reverse(APPROACH * 0.8)
            self.follow(self.route["hall"] + [self.route["ward"]])
            self.turn_to(self.route["ward_yaw"])
            self.stop(0.5)
            names = self.unload_at_ward()
            self.wait(0.3)          # let the hand-over land before saying so
            self.say("%s DELIVERED to %s: %s" % (order, target.get("ward", "?"),
                                                  ", ".join(names)))
            self.pipe.set_stage(order, P.DELIVERED, ", ".join(names))
            self.pipe.complete_task(task["task_id"], True, "%d strips" % len(names))
            self.mode = "IDLE"
            idle_since = self.robot.getTime()


def _m3(flat):
    return ((flat[0], flat[1], flat[2]), (flat[3], flat[4], flat[5]),
            (flat[6], flat[7], flat[8]))


def main():
    db = os.path.join(PROJECT, "data", "levels.db")
    route = "bench"
    for a in sys.argv[1:]:
        if a.startswith("--db="):
            db = a.split("=", 1)[1]
            if not os.path.isabs(db):
                db = os.path.join(PROJECT, db)
        elif a.startswith("--route="):
            route = a.split("=", 1)[1]
    Tank(route, db).run()


if __name__ == "__main__":
    main()
