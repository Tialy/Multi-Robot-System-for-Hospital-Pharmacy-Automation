"""
carousel_io.py -- the carousel's hands in Webots.
==================================================

Two kinds of thing live here, and the comments say which is which:

  DEVICES     the stepper and the servo, through their motor and position
              sensor. These are what the real R2 has.

  SUPERVISOR  scene-tree access standing in for things the real R2 does
              mechanically or does not need: seeing a strip enter the funnel
              (on hardware: an IR beam in the neck), moving strips with the
              rotor (on hardware: they sit on the plate and the dividers push
              them), handing them to R3 (on hardware: they fall into its box).

A strip R2 has captured has its physics and collision shell removed. From then
on it is scenery that R2 moves; nothing can knock it, eject it or tunnel it.
"""

import math
import os
import re

import carousel_config as C
import carousel_geometry as G


def _m3(flat):
    return ((flat[0], flat[1], flat[2]),
            (flat[3], flat[4], flat[5]),
            (flat[6], flat[7], flat[8]))


class WebotsCarouselIO:
    def __init__(self, robot):
        self.robot = robot
        self.dt_ms = int(robot.getBasicTimeStep())

        # DEVICES ----------------------------------------------------------
        self.rotor = robot.getDevice(C.MOTOR_ROTOR)
        self.rotor_s = robot.getDevice(C.SENSOR_ROTOR)
        self.shutter = robot.getDevice(C.MOTOR_SHUTTER)
        self.shutter_s = robot.getDevice(C.SENSOR_SHUTTER)
        self.missing = [n for n, d in ((C.MOTOR_ROTOR, self.rotor),
                                       (C.SENSOR_ROTOR, self.rotor_s),
                                       (C.MOTOR_SHUTTER, self.shutter),
                                       (C.SENSOR_SHUTTER, self.shutter_s))
                        if d is None]
        if self.missing:
            raise RuntimeError("R2 devices missing from the PROTO: %s"
                               % ", ".join(self.missing))
        self.rotor_s.enable(self.dt_ms)
        self.shutter_s.enable(self.dt_ms)
        self.rotor.setVelocity(C.ROTOR_SPEED)
        self.shutter.setVelocity(C.SHUTTER_SPEED)
        # the servo's pinion, drawn meshing with the shutter's gear ring
        # (older R2 PROTOs do not have it; then there is nothing to turn)
        names = set(robot.getDeviceByIndex(i).getName()
                    for i in range(robot.getNumberOfDevices()))
        self.pinion = (robot.getDevice(C.MOTOR_PINION)
                       if C.MOTOR_PINION in names else None)
        if self.pinion is not None:
            self.pinion.setVelocity(C.SHUTTER_SPEED * C.GEAR_RATIO)

        # SUPERVISOR -------------------------------------------------------
        self.self_node = robot.getSelf()
        t = self.self_node.getField("translation").getSFVec3f()
        r = self.self_node.getField("rotation").getSFRotation()
        yaw = r[3] if r[1] >= 0 else -r[3]
        if abs(r[0]) > 1e-3 or abs(r[2]) > 1e-3:
            print("[R2] WARNING: R2 is tilted (rotation %s). The carousel "
                  "assumes it stands upright." % r, flush=True)
        G.set_station_pose(t, yaw)
        self.pose_t, self.pose_yaw = tuple(t), yaw

        self._root = robot.getRoot().getField("children")
        self._count = -1
        self._watch = {}                   # DEF -> node, not yet captured
        self._hot = set()
        self._taken = set()
        self._fields = {}                  # node id -> (translation, rotation)
        self._tick = 0
        self.r3 = robot.getFromDef(C.R3_DEF)
        self.test_container = robot.getFromDef(C.LEVEL3_CONTAINER_DEF)

        # Optional screenshots of the 3D view at given sim times, for headless
        # runs: R2_SNAPS="1.0,5.5" R2_SNAPDIR=/some/dir
        self._snaps = sorted(float(v) for v in
                             os.environ.get("R2_SNAPS", "").split(",") if v)
        self._snapdir = os.environ.get("R2_SNAPDIR", ".")
        self._quit_at = float(os.environ.get("R2_QUIT_AT", "0") or 0)

    # ── time ──────────────────────────────────────────────────────────
    def now(self):
        return self.robot.getTime()

    def dt(self):
        return self.dt_ms / 1000.0

    def step(self):
        self._tick += 1
        ok = self.robot.step(self.dt_ms) != -1
        if ok and self._snaps and self.robot.getTime() >= self._snaps[0]:
            t = self._snaps.pop(0)
            path = os.path.join(self._snapdir, "snap_%06.2f.jpg" % t)
            self.robot.exportImage(path, 85)
        if ok and self._quit_at and self.robot.getTime() >= self._quit_at:
            self.robot.simulationQuit(0)
        return ok

    # ── DEVICES ───────────────────────────────────────────────────────
    def rotor_angle(self):
        v = self.rotor_s.getValue()
        return 0.0 if math.isnan(v) else v

    def command_rotor(self, target):
        self.rotor.setPosition(target)

    def shutter_angle(self):
        v = self.shutter_s.getValue()
        return 0.0 if math.isnan(v) else v

    def command_shutter(self, target):
        self.shutter.setPosition(target)
        if self.pinion is not None:
            self.pinion.setPosition(-C.GEAR_RATIO * target)

    # ── SUPERVISOR: finding strips ────────────────────────────────────
    def _refresh(self):
        n = self._root.getCount()
        if n == self._count:
            return
        self._count = n
        for i in range(n):
            node = self._root.getMFNode(i)
            name = node.getDef()
            if name and name.startswith(C.STRIP_PREFIX) and \
                    name not in self._taken and name not in self._watch:
                self._watch[name] = node

    @staticmethod
    def strip_size(node):
        """(length, width, thickness) from the strip's own Box."""
        for field in ("boundingObject",):
            f = node.getField(field)
            b = f.getSFNode() if f is not None else None
            if b is not None and b.getTypeName() == "Box":
                return tuple(b.getField("size").getSFVec3f())
        text = node.exportString()
        m = re.search(r"Box\s*\{\s*size\s+([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)",
                      text)
        if m:
            return tuple(float(v) for v in m.groups())
        return (0.08, 0.026, 0.008)

    def pose_station(self, node):
        p = G.world_to_station(tuple(node.getPosition()))
        m = G.world_m_to_station(_m3(node.getOrientation()))
        return p, G.q_from_m(m)

    def new_strips_in_funnel(self):
        """Strips that have just entered the capture column (not yet taken)."""
        self._refresh()
        full = (self._tick % 10) == 0
        out = []
        for name, node in list(self._watch.items()):
            if not full and name not in self._hot:
                continue
            try:
                pw = tuple(node.getPosition())
            except Exception:                              # node deleted
                self._watch.pop(name, None)
                continue
            ps = G.world_to_station(pw)
            if math.hypot(ps[0] - C.FUNNEL_X, ps[2] - C.FUNNEL_Z) < 0.45:
                self._hot.add(name)
            else:
                self._hot.discard(name)
            if G.in_capture(ps):
                m = G.world_m_to_station(_m3(node.getOrientation()))
                out.append((name, node, ps, G.q_from_m(m),
                            self.strip_size(node)))
        return out

    def take(self, node):
        """R2 owns this strip now: no physics, no collision shell."""
        name = node.getDef()
        size = self.strip_size(node)
        for field in ("physics", "boundingObject"):
            f = node.getField(field)
            if f is not None and f.getSFNode() is not None:
                f.removeSF()
        # Removing the Physics node does NOT stop the body: measured, it
        # keeps the velocity it had and drifts at it forever (no gravity, no
        # floor). resetPhysics() zeroes that, after which the strip stays
        # exactly where R2 writes it.
        node.resetPhysics()
        self._taken.add(name)
        self._watch.pop(name, None)
        self._hot.discard(name)
        self._fields[node.getId()] = (node.getField("translation"),
                                      node.getField("rotation"))
        return size

    def set_strip_pose(self, node, pos, quat):
        tf, rf = self._fields[node.getId()]
        tf.setSFVec3f(list(G.station_to_world(pos)))
        rf.setSFRotation(list(G.m_to_axis_angle(
            G.station_m_to_world(G.q_to_m(quat)))))

    # ── SUPERVISOR: where to discharge ────────────────────────────────
    def container_station(self):
        """(inner floor centre, heading) of whatever sits at the dock, in the
        station frame -- R3's container from R3's REAL pose, so a robot
        parked 2 cm off still gets the strips in its box."""
        if self.r3 is not None:
            p = tuple(self.r3.getPosition())
            m = _m3(self.r3.getOrientation())
            floor = G.world_to_station(G.r3_container_world(p, m))
            heading = G.yaw_of_world_m(m) - self.pose_yaw
            return floor, heading
        if self.test_container is not None:
            p = G.world_to_station(tuple(self.test_container.getPosition()))
            m = _m3(self.test_container.getOrientation())
            return p, G.yaw_of_world_m(m) - self.pose_yaw
        return None

    def r3_pose_world(self):
        if self.r3 is None:
            return None
        return tuple(self.r3.getPosition()), _m3(self.r3.getOrientation())

    # ── SUPERVISOR: hand over to R3 ───────────────────────────────────
    def hand_over(self, nodes, poses, quats):
        """The strips are in the box. From here R3 carries them.

        R2 deliberately does NOTHING to the scene at this point. The first
        version re-created each strip inside R3 and deleted the loose copy,
        and Webots crashed (segfault in WbSupervisorUtilities) about one run
        in two, some time later, when the two controllers' requests about
        created and deleted nodes happened to interleave. So now nothing is
        created or deleted after capture: R2 stops writing the strips, says
        LOADED with their names, and R3 moves them with itself every tick.
        One writer at a time, no node ever changes owner by being re-made.
        """
        return

    # ── SUPERVISOR: inspection for the level checks ───────────────────
    def proto_node(self, defname):
        try:
            return self.self_node.getFromProtoDef(defname)
        except Exception:
            return None
