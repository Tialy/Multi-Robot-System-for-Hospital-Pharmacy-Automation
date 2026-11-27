"""
robot_io.py -- the hardware boundary, with ONE rule.
=====================================================

    Nothing above this module is allowed to know a sign convention.

Everything that goes wrong at this boundary goes wrong the same way: some piece
of code assumes that a positive number means "forward" or "left", the model
disagrees, and the symptom appears three layers up as "the robot ignores the
planner". So this file exposes raw wheel access to exactly one consumer --
`calib.py`, which measures what the signs actually are -- and everyone else
goes through `drive.py`, which applies the measurement.

    WebotsIO   the simulator
    SimIO      a headless differential-drive model, with deliberate `invert`
               and `swap` switches so the calibration can be tested against a
               robot that is known to be wired wrongly
    PiIO       the remaining hardware surface, enumerated
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

import config as C
import frames


@dataclass
class Pose:
    x: float
    y: float
    yaw: float

    def as_tuple(self):
        return self.x, self.y, self.yaw


@dataclass
class ScanGeometry:
    n_rays: int
    fov: float
    min_range: float
    max_range: float

    def __post_init__(self):
        # Webots returns a range image "from left to right": index 0 is the
        # LEFTMOST ray, at +fov/2, and the angle DECREASES with index. For a
        # 360 deg scanner that means ray 0 points backwards and ray n/2 points
        # forwards.
        #
        # I had this as an increasing linspace, which is the mirror image. The
        # symptom was a map that rotated with the robot and smeared into a
        # disc, because every sweep was integrated flipped left-for-right and
        # no two of them agreed. It also made reactive avoidance turn TOWARD
        # obstacles, since the sign of the mean obstacle angle decides which
        # way to swerve.
        self.angles = (self.fov / 2.0
                       - np.arange(self.n_rays, dtype=np.float64)
                       * (self.fov / self.n_rays))
        self.angles = np.arctan2(np.sin(self.angles), np.cos(self.angles))


@dataclass
class Scan:
    ranges: np.ndarray
    geometry: ScanGeometry
    stamp: float

    def finite(self):
        return np.isfinite(self.ranges)


class RobotIO(ABC):
    """The raw machine. Signs unknown and not assumed."""

    @abstractmethod
    def control_period(self) -> float: ...

    @abstractmethod
    def now(self) -> float: ...

    @abstractmethod
    def step(self) -> bool: ...

    @abstractmethod
    def get_pose(self) -> Pose: ...

    @abstractmethod
    def get_scan(self) -> Scan | None: ...

    @abstractmethod
    def set_wheels_raw(self, left: float, right: float) -> None:
        """Motor velocities exactly as commanded. Only calib.py should call
        this directly; everything else goes through drive.CalibratedDrive."""

    @abstractmethod
    def wheel_positions(self):
        """(fl, fr, rl, rr) encoder angles in radians, or None."""

    @abstractmethod
    def max_wheel_speed(self) -> float: ...

    @abstractmethod
    def nominal_wheel_radius(self) -> float: ...

    @abstractmethod
    def nominal_track_width(self) -> float: ...

    def stop(self):
        self.set_wheels_raw(0.0, 0.0)

    def clamp(self, v):
        m = self.max_wheel_speed()
        return m if v > m else (-m if v < -m else v)


# ═══════════════════════════════════════════════════════════════════════
#  Webots
# ═══════════════════════════════════════════════════════════════════════

class WebotsIO(RobotIO):
    """
    Supervisor-backed IO for the SkidBot in the hospital world.

    The pose is Webots ground truth. That is fine in simulation and impossible
    on a Pi, so every use of it is marked SUPERVISOR: to keep the porting
    surface visible.
    """

    def __init__(self, robot=None, lidar_name="LIDAR",
                 motor_names=("fl_motor", "fr_motor", "rl_motor", "rr_motor"),
                 sensor_names=("fl_sensor", "fr_sensor", "rl_sensor",
                               "rr_sensor"),
                 wheel_radius=0.04, track_width=0.22):
        from controller import Supervisor            # Webots only
        self.robot = robot or Supervisor()
        self._ts = int(self.robot.getBasicTimeStep())

        self.motors = []
        for n in motor_names:
            m = self.robot.getDevice(n)
            if m is None:
                have = [self.robot.getDeviceByIndex(i).getName()
                        for i in range(self.robot.getNumberOfDevices())]
                raise RuntimeError(
                    f"motor {n!r} not found. Devices on this robot: {have}")
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
            self.motors.append(m)
        self._max = min(m.getMaxVelocity() for m in self.motors)

        self.encoders = []
        for n in sensor_names:
            s = self.robot.getDevice(n)
            if s is not None:
                s.enable(self._ts)
                self.encoders.append(s)

        self.lidar = self.robot.getDevice(lidar_name)
        if self.lidar is None:
            raise RuntimeError(
                f"lidar {lidar_name!r} not found. Devices present: "
                f"{[self.robot.getDeviceByIndex(i).getName() for i in range(self.robot.getNumberOfDevices())]}")
        self.lidar.enable(self._ts)

        self.node = self.robot.getSelf()          # SUPERVISOR
        if self.node is None:
            raise RuntimeError(
                "getSelf() returned None: this controller needs the robot "
                "node's `supervisor` field set to TRUE. Select the SkidBot in "
                "the scene tree and tick it.")

        # One step BEFORE reading any sensor. Webots does not populate device
        # buffers until the first step, so getRangeImage() beforehand returns
        # nothing and anything derived from it is garbage or a crash. Cheap,
        # and it removes a whole class of start-up failure.
        self.robot.step(self._ts)

        self._geom = ScanGeometry(
            n_rays=self.lidar.getHorizontalResolution(),
            fov=self.lidar.getFov(),
            min_range=self.lidar.getMinRange(),
            max_range=self.lidar.getMaxRange())
        self._origin = None
        self._radius = wheel_radius
        self._track = track_width

        try:
            from controller import Keyboard
            self.kb = self.robot.getKeyboard()
            self.kb.enable(self._ts)
            self._K = Keyboard
        except Exception:                          # noqa: BLE001
            self.kb, self._K = None, None

    def control_period(self): return self._ts / 1000.0

    def now(self): return self.robot.getTime()

    def step(self): return self.robot.step(self._ts) != -1

    def max_wheel_speed(self): return self._max

    def nominal_wheel_radius(self): return self._radius

    def nominal_track_width(self): return self._track

    def get_pose(self) -> Pose:
        # SUPERVISOR: ground truth. Replace with encoder+IMU odometry on the Pi.
        p = self.node.getField("translation").getSFVec3f()
        r = self.node.getField("rotation").getSFRotation()
        x, y = frames.nav_xy(p)
        yaw = frames.nav_yaw(r)
        if C.FIX_WORLD_ANCHORED_FRAME:
            # True world pose. The grid is pinned to C.GRID_ANCHOR instead of
            # to the robot, so this is directly addressable by anything else in
            # the pipeline. Yaw was already world-frame either way, which made
            # the old pose a mixed frame: world heading, robot-relative
            # position.
            return Pose(x, y, yaw)
        if self._origin is None:
            self._origin = (x, y)
        return Pose(x - self._origin[0], y - self._origin[1], yaw)

    def world_pose(self):
        """Un-shifted pose, for calibration and for talking to other robots."""
        p = self.node.getField("translation").getSFVec3f()
        r = self.node.getField("rotation").getSFRotation()
        x, y = frames.nav_xy(p)
        return Pose(x, y, frames.nav_yaw(r))

    def get_scan(self):
        raw = self.lidar.getRangeImage()
        if not raw:
            return None
        a = np.asarray(raw, dtype=np.float64)
        a[a <= 0.0] = np.inf          # 0.0 means "no return" on real hardware
        return Scan(a, self._geom, self.now())

    def set_wheels_raw(self, left, right):
        left, right = self.clamp(left), self.clamp(right)
        self.motors[0].setVelocity(left)     # fl
        self.motors[1].setVelocity(right)    # fr
        self.motors[2].setVelocity(left)     # rl
        self.motors[3].setVelocity(right)    # rr

    def wheel_positions(self):
        if not self.encoders:
            return None
        return tuple(e.getValue() for e in self.encoders)

    def key(self):
        return self.kb.getKey() if self.kb else -1


# ═══════════════════════════════════════════════════════════════════════
#  Headless differential-drive model
# ═══════════════════════════════════════════════════════════════════════

class SimIO(RobotIO):
    """
    A deliberately mis-wireable robot.

    `invert=True`  -> a positive wheel command drives the robot BACKWARD
    `swap=True`    -> the "left" command reaches the right-hand wheels

    Those two switches are the whole point. They let the test suite build a
    robot that is wired the wrong way on purpose and prove that calibration
    detects it and that the stack drives correctly anyway. Every previous
    version of this project's simulator implemented only the intended
    convention, which is why the tests agreed with the code and both were
    wrong about the machine.
    """

    def __init__(self, world_map, res=0.05, origin_rc=None,
                 start=(0.0, 0.0, 0.0), n_rays=360, fov=2 * math.pi,
                 min_range=0.12, max_range=5.0, control_period=0.032,
                 max_wheel_speed=15.0, wheel_radius=0.04, track_width=0.22,
                 noise=0.0, seed=0, invert=False, swap=False, slip=1.0):
        self.map = np.asarray(world_map, dtype=bool)
        self.res = res
        self.origin_rc = origin_rc or (self.map.shape[0] // 2,
                                       self.map.shape[1] // 2)
        self.x, self.y, self.yaw = start
        self._t = 0.0
        self._period = control_period
        self._max = max_wheel_speed
        self._radius = wheel_radius
        self._track = track_width
        self._geom = ScanGeometry(n_rays, fov, min_range, max_range)
        self._rng = np.random.default_rng(seed)
        self._noise = noise
        self._l = self._r = 0.0
        self._enc = [0.0, 0.0, 0.0, 0.0]
        self.invert = invert
        self.swap = swap
        self.slip = slip                      # 1.0 = perfect rolling

    # ── raw interface ────────────────────────────────────────────────
    def control_period(self): return self._period

    def now(self): return self._t

    def max_wheel_speed(self): return self._max

    def nominal_wheel_radius(self): return self._radius

    def nominal_track_width(self): return self._track

    def get_pose(self): return Pose(self.x, self.y, self.yaw)

    def world_pose(self): return Pose(self.x, self.y, self.yaw)

    def set_wheels_raw(self, left, right):
        self._l, self._r = self.clamp(left), self.clamp(right)

    def wheel_positions(self): return tuple(self._enc)

    def step(self) -> bool:
        l, r = self._l, self._r
        if self.swap:
            l, r = r, l
        if self.invert:
            l, r = -l, -r

        dt = self._period
        vl = l * self._radius * self.slip
        vr = r * self._radius * self.slip
        v = (vl + vr) / 2.0
        w = (vr - vl) / self._track

        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw = frames.wrap(self.yaw + w * dt)

        # Encoders read the commanded shaft, not the corrected one.
        self._enc[0] += self._l * dt
        self._enc[1] += self._r * dt
        self._enc[2] += self._l * dt
        self._enc[3] += self._r * dt

        self._t += dt
        return True

    # ── raycast ──────────────────────────────────────────────────────
    def get_scan(self):
        g = self._geom
        # DELIBERATELY derived here rather than read from g.angles.
        #
        # If the fake sensor casts its rays using the same array the mapper
        # uses to interpret them, a mirrored convention cancels out exactly and
        # every headless test passes while Webots is wrong. That is how the
        # flipped scan survived a green test suite. This models the DEVICE --
        # index 0 leftmost, angle decreasing -- and leaves the mapper to agree
        # with it or fail.
        idx = np.arange(g.n_rays, dtype=np.float64)
        angles = self.yaw + (g.fov / 2.0 - idx * (g.fov / g.n_rays))
        steps = np.arange(0.0, g.max_range, self.res * 0.5)
        px = self.x + np.outer(np.cos(angles), steps)
        py = self.y + np.outer(np.sin(angles), steps)
        rr = (self.origin_rc[0] - np.round(py / self.res)).astype(int)
        cc = (self.origin_rc[1] + np.round(px / self.res)).astype(int)
        inb = ((rr >= 0) & (rr < self.map.shape[0]) &
               (cc >= 0) & (cc < self.map.shape[1]))
        hit = np.zeros(rr.shape, dtype=bool)
        hit[inb] = self.map[rr[inb], cc[inb]]
        hit |= ~inb
        first = np.argmax(hit, axis=1)
        any_hit = hit.any(axis=1)
        rng = np.where(any_hit, steps[np.clip(first, 0, len(steps) - 1)],
                       np.inf)
        rng = np.where(rng < g.min_range, np.inf, rng)
        if self._noise:
            f = np.isfinite(rng)
            rng[f] += self._rng.normal(0.0, self._noise, f.sum())
        return Scan(rng, g, self._t)

    def key(self): return -1


class PiIO(RobotIO):
    """
    Not implemented. The remaining hardware surface, enumerated so it is a
    countable list rather than a surprise:

      1. Motor driver with signed velocity control (TB6612 + PWM/PID).
      2. Four quadrature encoders -> wheel_positions().
      3. IMU (gyro) for yaw; encoder-only yaw on a skid platform drifts tens
         of degrees per minute of turning.
      4. RPLIDAR A1 driver -> get_scan(); note 5.5 Hz, not 31 Hz.
      5. A monotonic clock for now(), and an explicit rate limiter: nothing
         paces the loop once robot.step() is gone.
      6. Bumper switches, because the LiDAR cannot see inside 0.12 m, which is
         smaller than the robot's own radius.
      7. A hardware E-stop that cuts motor power without asking Python.

    get_pose() is deliberately absent from that list: it does not port. It has
    to be rebuilt as encoder + gyro odometry, and calibration matters even more
    there than it does here.
    """

    def __init__(self, *a, **k):
        raise NotImplementedError(PiIO.__doc__)

    def control_period(self): raise NotImplementedError
    def now(self): raise NotImplementedError
    def step(self): raise NotImplementedError
    def get_pose(self): raise NotImplementedError
    def get_scan(self): raise NotImplementedError
    def set_wheels_raw(self, l, r): raise NotImplementedError
    def wheel_positions(self): raise NotImplementedError
    def max_wheel_speed(self): raise NotImplementedError
    def nominal_wheel_radius(self): raise NotImplementedError
    def nominal_track_width(self): raise NotImplementedError
