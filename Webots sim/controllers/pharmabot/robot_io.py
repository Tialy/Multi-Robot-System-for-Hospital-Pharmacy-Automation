"""
robot_io.py — the hardware abstraction layer.
==============================================

THE IDEA
--------
Right now your navigation logic calls Webots directly:

    pos = robot_node.getField("translation").getSFVec3f()
    ranges = lidar.getRangeImage()
    motors[0].setVelocity(lv)

None of those three lines exist on a Raspberry Pi. If you port by editing the
controller, you end up maintaining two ~1000-line files that slowly drift apart,
and every bug fix has to be applied twice. That is how capstone projects die.

Instead we define ONE interface that says what a robot must be able to do:

    get_pose()  get_scan()  set_wheel_velocities()  step()  now()  get_command()

and write one small implementation per platform:

    WebotsIO  -> talks to the Webots simulator      (works today)
    SimIO     -> a tiny pure-Python fake robot      (for tests, no Webots needed)
    PiIO      -> talks to real hardware             (Phase 3, stub for now)

The navigation logic then imports NONE of them. It receives a RobotIO object and
calls the interface. Swapping platforms becomes a one-line change.

WHAT THIS BOUGHT US ALREADY
---------------------------
Writing this file forced us to answer "which way is positive rotation?" — a
question the original code never answered consistently. That immediately exposed
a real bug in vel_to_wheels(). Abstraction layers are not just about swapping
hardware; they force you to *name your conventions*, and unnamed conventions are
where bugs hide.

CONVENTIONS -- fixed here, once, for the whole project
------------------------------------------------------
Frame       : right-handed 2D ground frame. +x forward at yaw=0, +y to the LEFT.
Yaw         : radians, CCW positive, wrapped to [-pi, pi].
Angular vel : CCW positive == turning LEFT.
Wheel vel   : rad/s. Positive drives the robot forward.
Scan angles : robot-frame radians, CCW positive, so +angle is on the LEFT.
Invalid ray : np.inf. Drivers MUST NOT report 0.0 for "no measurement".
              (Webots already returns inf below minRange; real RPLIDARs return
              0.0, so PiIO has to convert. Getting this wrong makes the robot
              blind to the closest obstacles -- see notes in nav_core.safety.)
"""

from __future__ import annotations

import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np

import config as C

from config import MANUAL_SPEED_FRAC, MANUAL_TURN_FRAC


# ═══════════════════════════════════════════════════════════════════════
#  DATA CARRIED ACROSS THE INTERFACE
# ═══════════════════════════════════════════════════════════════════════

@dataclass
class Pose:
    """Robot pose in the map frame. Metres and radians."""
    x: float
    y: float
    yaw: float

    def as_tuple(self):
        return self.x, self.y, self.yaw


@dataclass
class ScanGeometry:
    """
    Fixed properties of a laser scanner, plus the pre-computed ray angles.

    The original code recomputed `FOV/2 - i*(FOV/N_RAYS)` in four different
    places. Four copies of a formula is four chances to get it wrong. Here it is
    computed once, at startup, into an array -- which is also exactly what the
    vectorised mapping in Phase 3 needs.
    """
    n_rays: int
    fov: float
    min_range: float
    max_range: float
    angles: np.ndarray = field(init=False, repr=False)

    def __post_init__(self):
        # Webots returns range images "from left to right", so index 0 is the
        # LEFTMOST ray at +fov/2 and angles decrease with index.
        # For a 360 deg scanner this means ray 0 points BACKWARDS and ray
        # n_rays/2 points forwards. (The original docstring said "ray 0 =
        # forward", which is wrong -- though the arithmetic was right.)
        self.angles = (self.fov / 2.0
                       - np.arange(self.n_rays, dtype=np.float64)
                       * (self.fov / self.n_rays))
        # Wrap into [-pi, pi] so callers can compare against a cone directly.
        self.angles = np.arctan2(np.sin(self.angles), np.cos(self.angles))


@dataclass
class Scan:
    """One laser sweep."""
    ranges: np.ndarray        # float64, metres. np.inf == no measurement.
    geometry: ScanGeometry
    stamp: float              # seconds

    @property
    def finite(self) -> np.ndarray:
        """Boolean mask of rays that returned a usable distance."""
        return np.isfinite(self.ranges)

    def as_list(self):
        """Compatibility shim for code still expecting a plain Python list."""
        return self.ranges.tolist()


@dataclass
class Command:
    """Operator input, whatever the source (keyboard, socket, joystick)."""
    quit: bool = False
    toggle_auto: bool = False
    replan: bool = False
    save_map: bool = False
    teleop: tuple | None = None   # (left_frac, right_frac), each in [-1, 1]


# ═══════════════════════════════════════════════════════════════════════
#  THE INTERFACE
# ═══════════════════════════════════════════════════════════════════════

class RobotIO(ABC):
    """
    Everything the navigation stack is allowed to know about a robot.

    If you ever find yourself wanting to add a Webots-only concept here
    (getFromDef, simulationResetPhysics, a Supervisor handle), stop: that is a
    sign the logic above is leaking platform assumptions again.
    """

    # ── Platform facts ────────────────────────────────────────────────
    # These were module-level constants in fused_controller.py. They belong to
    # the *robot*, not to the algorithm, so the driver owns them. A real chassis
    # will have different numbers and the navigation code should not care.

    @property
    @abstractmethod
    def control_period(self) -> float:
        """Nominal seconds between control iterations."""

    @property
    @abstractmethod
    def max_wheel_speed(self) -> float:
        """rad/s"""

    @property
    @abstractmethod
    def wheel_radius(self) -> float:
        """m"""

    @property
    @abstractmethod
    def track_width(self) -> float:
        """m, left wheel centre to right wheel centre"""

    @property
    @abstractmethod
    def scan_geometry(self) -> ScanGeometry:
        ...

    # ── Lifecycle ─────────────────────────────────────────────────────

    @abstractmethod
    def step(self) -> bool:
        """Advance one control period. Return False when it is time to exit."""

    @abstractmethod
    def now(self) -> float:
        """Seconds. Monotonic. Simulated time in sim, wall clock on hardware."""

    # ── Sensing ───────────────────────────────────────────────────────

    @abstractmethod
    def get_pose(self) -> Pose:
        ...

    @abstractmethod
    def get_scan(self) -> Scan | None:
        """Latest scan, or None if no new data this iteration."""

    def get_wheel_positions(self) -> tuple | None:
        """
        (fl, fr, rl, rr) wheel angles in radians, or None if unavailable.
        Unused in Phase 1 -- this is the hook Phase 3 uses to build real
        odometry. The encoders already exist in SkidBot.proto.
        """
        return None

    def get_imu(self) -> tuple | None:
        """(yaw, yaw_rate) radians, or None. Phase 3. No IMU in the PROTO yet."""
        return None

    # ── Actuation ─────────────────────────────────────────────────────

    @abstractmethod
    def set_wheel_velocities(self, left: float, right: float) -> None:
        """rad/s, clamped by the driver to the platform limit."""

    def stop(self) -> None:
        self.set_wheel_velocities(0.0, 0.0)

    # ── Operator input ────────────────────────────────────────────────

    @abstractmethod
    def get_command(self) -> Command:
        ...

    # ── Provided helpers (same for every platform) ────────────────────

    def body_to_wheels(self, v_lin: float, v_ang: float,
                       fix_sign: bool = False) -> tuple:
        """
        (v_lin m/s, v_ang rad/s) -> (left rad/s, right rad/s).

        The correct differential-drive kinematics, given "+omega = CCW = left":

            v_left  = (v_lin - omega * track/2) / wheel_radius
            v_right = (v_lin + omega * track/2) / wheel_radius

        The original vel_to_wheels() had these two swapped, which makes the
        reactive avoidance steer INTO obstacles instead of away from them.
        `fix_sign=False` reproduces that original (buggy) behaviour so Phase 1
        stays a pure refactor. config.FIX_ANGULAR_SIGN flips it in Phase 2.
        """
        half = v_ang * self.track_width / 2.0
        if fix_sign:
            vl = (v_lin - half) / self.wheel_radius
            vr = (v_lin + half) / self.wheel_radius
        else:
            vl = (v_lin + half) / self.wheel_radius   # legacy: swapped
            vr = (v_lin - half) / self.wheel_radius
        return vl, vr

    def clamp(self, v: float) -> float:
        m = self.max_wheel_speed
        return m if v > m else (-m if v < -m else v)


# ═══════════════════════════════════════════════════════════════════════
#  WEBOTS IMPLEMENTATION
# ═══════════════════════════════════════════════════════════════════════

class WebotsIO(RobotIO):
    """
    Wraps the Webots Supervisor API.

    `from controller import ...` happens inside __init__, not at module import
    time, so that this file can be imported on a machine with no Webots at all
    (which is what makes the headless tests possible).
    """

    MOTOR_NAMES = ("fl_motor", "fr_motor", "rl_motor", "rr_motor")
    ENCODER_NAMES = ("fl_sensor", "fr_sensor", "rl_sensor", "rr_sensor")

    def __init__(self, lidar_name="LIDAR",
                 max_wheel_speed=15.0, wheel_radius=0.04, track_width=0.22,
                 enable_encoders=True):
        from controller import Supervisor, Keyboard

        self._Keyboard = Keyboard
        self.robot = Supervisor()
        self._timestep = int(self.robot.getBasicTimeStep())

        self._max_wheel_speed = max_wheel_speed
        self._wheel_radius = wheel_radius
        self._track_width = track_width

        # Motors: velocity control mode
        self.motors = [self.robot.getDevice(n) for n in self.MOTOR_NAMES]
        for m in self.motors:
            m.setPosition(float('inf'))
            m.setVelocity(0.0)

        # Wheel encoders. Not used yet, but enabling them now means Phase 3 can
        # build odometry without touching the PROTO or this constructor again.
        self.encoders = []
        if enable_encoders:
            for n in self.ENCODER_NAMES:
                try:
                    d = self.robot.getDevice(n)
                    d.enable(self._timestep)
                    self.encoders.append(d)
                except Exception:
                    self.encoders = []
                    break

        # LiDAR
        self.lidar = self.robot.getDevice(lidar_name)
        self.lidar.enable(self._timestep)
        # NOTE: enablePointCloud() was in the original and is never read.
        # It costs CPU and has no hardware analogue, so it is gone.
        self._geometry = ScanGeometry(
            n_rays=self.lidar.getHorizontalResolution(),
            fov=self.lidar.getFov(),
            min_range=self.lidar.getMinRange(),
            max_range=self.lidar.getMaxRange(),
        )

        # Keyboard
        self.kb = self.robot.getKeyboard()
        self.kb.enable(self._timestep)

        # Supervisor pose.
        #
        # THIS IS THE THING THAT DOES NOT EXIST ON HARDWARE. It is isolated here,
        # behind get_pose(), precisely so that Phase 3 can replace the body of
        # one method instead of hunting through the navigation code.
        self.robot_node = self.robot.getSelf()
        self._origin = None    # (x, y) of wherever the robot started

        print(f"[WebotsIO] LiDAR {self._geometry.n_rays} rays, "
              f"FOV {math.degrees(self._geometry.fov):.0f} deg, "
              f"range {self._geometry.min_range}-{self._geometry.max_range} m")
        print(f"[WebotsIO] control period {self._timestep} ms, "
              f"encoders {'on' if self.encoders else 'unavailable'}")

    # ── Platform facts ────────────────────────────────────────────────
    @property
    def control_period(self): return self._timestep / 1000.0
    @property
    def max_wheel_speed(self): return self._max_wheel_speed
    @property
    def wheel_radius(self): return self._wheel_radius
    @property
    def track_width(self): return self._track_width
    @property
    def scan_geometry(self): return self._geometry

    # ── Lifecycle ─────────────────────────────────────────────────────
    def step(self) -> bool:
        return self.robot.step(self._timestep) != -1

    def now(self) -> float:
        return self.robot.getTime()

    # ── Sensing ───────────────────────────────────────────────────────
    def get_pose(self) -> Pose:
        """
        Ground-truth pose from the Supervisor, converted into our 2D frame.

        Webots world here is NUE (Y is up), so the ground plane is X/Z. We use
        (x, -z) to get a right-handed 2D frame in which yaw increases CCW.

        The yaw extraction assumes the rotation axis is very close to +/-Y. That
        holds while the robot is flat. A real skid-steer robot pitches and rolls,
        at which point this returns nonsense -- another reason it must be
        replaced with encoder + IMU odometry rather than "ported".
        """
        pos = self.robot_node.getField("translation").getSFVec3f()
        rot = self.robot_node.getField("rotation").getSFRotation()

        x = pos[0]
        y = -pos[2]

        if C.FIX_YAW_FROM_FORWARD:
            # Rotate the robot's own +X axis into world coordinates
            # (Rodrigues) and read the heading off it. Exact for any
            # orientation, and it does not care which way the axis-angle
            # representation happens to be signed.
            ax, ay, az, th = rot
            n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
            ax, ay, az = ax / n, ay / n, az / n
            c, s_ = math.cos(th), math.sin(th)
            # v = (1,0,0);  k x v = (0, az, -ay);  k.v = ax
            fx = c + ax * ax * (1 - c)
            fz = -ay * s_ + az * ax * (1 - c)
            yaw = math.atan2(-fz, fx)          # pose frame is (x, -z)
        else:
            # LEGACY, and it is fragile. Taking the sign from rot[1] assumes
            # the rotation axis is essentially +/-Y. The world file had the
            # robot at axis (0.00056, 1.1e-07, -0.99999) -- rot[1] was 1e-07,
            # so a nudge of numerical noise flips the reported yaw by its
            # whole sign. It survives only while the robot is perfectly flat,
            # and a skid-steer on real wheels is not.
            yaw = rot[3] if rot[1] > 0 else -rot[3]

        # Map origin = wherever the robot happened to start.
        if self._origin is None:
            self._origin = (x, y)
        x -= self._origin[0]
        y -= self._origin[1]

        # Deliberately NOT offsetting yaw: the map is built in the world
        # orientation, so LiDAR rays must be projected with world yaw.
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        return Pose(x, y, yaw)

    def get_scan(self) -> Scan | None:
        raw = self.lidar.getRangeImage()
        if not raw:
            return None
        r = np.asarray(raw, dtype=np.float64)
        # Webots returns inf below minRange and above maxRange. Our contract
        # says inf means "no measurement", so this already conforms. We only
        # guard against a driver ever handing us 0.0.
        r[r <= 0.0] = np.inf
        return Scan(ranges=r, geometry=self._geometry, stamp=self.now())

    def get_wheel_positions(self):
        if not self.encoders:
            return None
        return tuple(e.getValue() for e in self.encoders)

    # ── Actuation ─────────────────────────────────────────────────────
    def set_wheel_velocities(self, left: float, right: float) -> None:
        left = self.clamp(left)
        right = self.clamp(right)
        self.motors[0].setVelocity(left)    # fl
        self.motors[1].setVelocity(right)   # fr
        self.motors[2].setVelocity(left)    # rl
        self.motors[3].setVelocity(right)   # rr

    # ── Operator input ────────────────────────────────────────────────
    def get_command(self) -> Command:
        key = self.kb.getKey()
        K = self._Keyboard
        cmd = Command()
        if key == ord('Q'):
            cmd.quit = True
            cmd.save_map = True
        elif key == ord('P'):
            cmd.toggle_auto = True
        elif key == ord('R'):
            cmd.replan = True

        f, t = MANUAL_SPEED_FRAC, MANUAL_TURN_FRAC
        if key in (ord('W'), K.UP):
            cmd.teleop = (f, f)
        elif key in (ord('S'), K.DOWN):
            cmd.teleop = (-f, -f)
        elif key in (ord('A'), K.LEFT):
            cmd.teleop = (-f * t, f * t)
        elif key in (ord('D'), K.RIGHT):
            cmd.teleop = (f * t, -f * t)
        elif key == ord(' '):
            cmd.teleop = (0.0, 0.0)
        return cmd


# ═══════════════════════════════════════════════════════════════════════
#  HEADLESS SIMULATION IMPLEMENTATION
# ═══════════════════════════════════════════════════════════════════════

class SimIO(RobotIO):
    """
    A ~100-line fake robot. No Webots, no hardware, no graphics.

    This is the most useful thing in Phase 1 and it only exists *because* of the
    interface. It lets you run the entire navigation stack in a unit test, in
    under a second, on any machine. You can:

      - check a refactor changed nothing (run before and after, diff the path)
      - reproduce a bug deterministically instead of driving around hoping
      - measure how long the control loop actually takes
      - test failure paths (no path found, robot stuck) that are painful to
        stage in a real simulator

    The physics are deliberately crude: perfect differential-drive integration
    and a grid raycast. It is not here to be realistic, it is here to exercise
    the *logic*.
    """

    def __init__(self, world_map: np.ndarray, res: float = 0.05,
                 origin_rc: tuple = None,
                 start: tuple = (0.0, 0.0, 0.0),
                 n_rays: int = 360, fov: float = 2 * math.pi,
                 min_range: float = 0.12, max_range: float = 12.0,
                 control_period: float = 0.032,
                 max_wheel_speed: float = 15.0,
                 wheel_radius: float = 0.04, track_width: float = 0.22,
                 noise: float = 0.0, seed: int = 0):
        self._map = world_map.astype(bool)      # True = occupied
        self._res = res
        self._origin_rc = origin_rc or (world_map.shape[0] // 2,
                                        world_map.shape[1] // 2)
        self._x, self._y, self._yaw = start
        self._vl = self._vr = 0.0
        self._t = 0.0
        self._period = control_period
        self._max_wheel_speed = max_wheel_speed
        self._wheel_radius = wheel_radius
        self._track_width = track_width
        self._rng = np.random.default_rng(seed)
        self._noise = noise
        self._geometry = ScanGeometry(n_rays, fov, min_range, max_range)
        self._queue: list = []      # scripted Commands
        self._max_steps = None
        self._steps = 0

        # Pre-computed sample offsets along a ray, for the raycast.
        self._samples = np.arange(min_range, max_range, res * 0.5)

    # ── Platform facts ────────────────────────────────────────────────
    @property
    def control_period(self): return self._period
    @property
    def max_wheel_speed(self): return self._max_wheel_speed
    @property
    def wheel_radius(self): return self._wheel_radius
    @property
    def track_width(self): return self._track_width
    @property
    def scan_geometry(self): return self._geometry

    # ── Test control ──────────────────────────────────────────────────
    def script(self, commands: list):
        """Queue Commands to be returned by successive get_command() calls."""
        self._queue = list(commands)

    def run_for(self, steps: int):
        self._max_steps = steps

    @property
    def true_pose(self):
        return self._x, self._y, self._yaw

    # ── Lifecycle ─────────────────────────────────────────────────────
    def step(self) -> bool:
        # Integrate differential-drive kinematics using the CORRECT convention:
        # +omega is CCW, so the right wheel running faster turns us left.
        dt = self._period
        v = (self._vl + self._vr) * 0.5 * self._wheel_radius
        w = (self._vr - self._vl) * self._wheel_radius / self._track_width

        self._x += v * math.cos(self._yaw) * dt
        self._y += v * math.sin(self._yaw) * dt
        self._yaw = math.atan2(math.sin(self._yaw + w * dt),
                               math.cos(self._yaw + w * dt))
        self._t += dt
        self._steps += 1
        if self._max_steps is not None and self._steps > self._max_steps:
            return False
        return True

    def now(self) -> float:
        return self._t

    # ── Sensing ───────────────────────────────────────────────────────
    def get_pose(self) -> Pose:
        return Pose(self._x, self._y, self._yaw)

    def get_scan(self) -> Scan | None:
        """Raycast by sampling each ray until it lands in an occupied cell."""
        ang = self._geometry.angles + self._yaw            # (R,)
        t = self._samples                                  # (S,)
        hx = self._x + np.outer(np.cos(ang), t)            # (R, S)
        hy = self._y + np.outer(np.sin(ang), t)

        cc = (self._origin_rc[1] + hx / self._res).astype(np.int32)
        rr = (self._origin_rc[0] - hy / self._res).astype(np.int32)
        inb = ((rr >= 0) & (rr < self._map.shape[0]) &
               (cc >= 0) & (cc < self._map.shape[1]))

        hit = np.zeros(hx.shape, dtype=bool)
        hit[inb] = self._map[rr[inb], cc[inb]]
        # Out of bounds counts as a wall so rays always terminate.
        hit |= ~inb

        any_hit = hit.any(axis=1)
        first = hit.argmax(axis=1)
        ranges = np.where(any_hit, t[first], np.inf)
        if self._noise:
            ranges = np.where(np.isfinite(ranges),
                              ranges + self._rng.normal(0, self._noise,
                                                        ranges.shape),
                              ranges)
        return Scan(ranges=ranges, geometry=self._geometry, stamp=self._t)

    # ── Actuation ─────────────────────────────────────────────────────
    def set_wheel_velocities(self, left: float, right: float) -> None:
        self._vl = self.clamp(left)
        self._vr = self.clamp(right)

    # ── Operator input ────────────────────────────────────────────────
    def get_command(self) -> Command:
        if self._queue:
            return self._queue.pop(0)
        return Command()


# ═══════════════════════════════════════════════════════════════════════
#  RASPBERRY PI IMPLEMENTATION  (Phase 3 -- deliberately not written yet)
# ═══════════════════════════════════════════════════════════════════════

class PiIO(RobotIO):
    """
    Skeleton for the real robot. Every method below is a Phase 3 task.

    It is here now, unimplemented, for one reason: it makes the remaining work
    concrete and finite. This is the complete list of things that must exist on
    hardware. Nothing else in the navigation stack needs to change.
    """

    def __init__(self, *args, **kwargs):
        raise NotImplementedError(
            "PiIO is a Phase 3 deliverable. Remaining work:\n"
            "  1. LiDAR driver (rplidar / rplidar_ros) -> Scan\n"
            "     - convert the 0.0 'invalid' return to np.inf\n"
            "     - re-index rays so index 0 is the LEFTMOST, matching Webots,\n"
            "       accounting for how the unit is physically mounted\n"
            "  2. Motor driver: rad/s -> PWM, per-wheel calibration + PID\n"
            "  3. Wheel encoder reads -> get_wheel_positions()\n"
            "  4. IMU (BNO055 / MPU6050) -> get_imu()   [NOT in the BOM yet]\n"
            "  5. get_pose(): fuse encoder distance + IMU yaw.\n"
            "     Do NOT derive yaw from the wheel difference: a skid-steer\n"
            "     turns by slipping, so the wheels lie to you about rotation.\n"
            "  6. step(): a real rate limiter. In Webots, robot.step() paces the\n"
            "     loop for free. On hardware NOTHING does, and a loop that runs\n"
            "     late is a loop that has already crashed the robot.\n"
            "  7. A watchdog: no fresh command within 200 ms -> motors to zero.\n"
            "  8. get_command(): socket or ROS 2 teleop; there is no keyboard."
        )

    @property
    def control_period(self): raise NotImplementedError
    @property
    def max_wheel_speed(self): raise NotImplementedError
    @property
    def wheel_radius(self): raise NotImplementedError
    @property
    def track_width(self): raise NotImplementedError
    @property
    def scan_geometry(self): raise NotImplementedError
    def step(self): raise NotImplementedError
    def now(self): raise NotImplementedError
    def get_pose(self): raise NotImplementedError
    def get_scan(self): raise NotImplementedError
    def set_wheel_velocities(self, left, right): raise NotImplementedError
    def get_command(self): raise NotImplementedError
