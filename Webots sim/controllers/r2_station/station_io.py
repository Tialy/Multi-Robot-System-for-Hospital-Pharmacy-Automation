"""
station_io.py -- the hardware boundary for R2.
===============================================

Exactly the same idea that made the pharmabot refactor work: `station_core.py`
must never learn which platform it is on. It is handed a `StationIO` and calls
a small fixed set of methods.

    WebotsStationIO  -- motors, position sensors, a Connector, a Supervisor
    SimStationIO     -- no Webots at all; runs the whole station in memory
    PiStationIO      -- stepper drivers, limit switches, an electromagnet

`SimStationIO` is the reason this file exists. It is not a stub: it tracks
where every container physically is, and it REFUSES to pretend an impossible
thing happened. Latch with nothing under the head, release a container into
thin air, slide the gantry across the deck while it is still lowered, discharge
medicine into a slot with no container in it -- each of those is recorded as a
violation instead of quietly succeeding.

That distinction matters. A simulator that just echoes your commands back will
happily confirm a state machine that would wreck the real machine. The tests
assert `io.violations == []`, so the sim has to be able to say no.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import config as C
import geometry as G

# The five prismatic axes, by short name.
# ct = turntable angle (rad), cr = radial reach of the belt tip (m).
# Renamed from cx/cz when the cartesian conveyor became a rotating
# platform: an axis called "cx" that is actually an angle is the kind of
# name that survives a refactor and then costs a day.
AXES = ("gx", "gz", "lift", "ct", "cr")

_AXIS_SPEED = {
    "gx": C.GANTRY_XZ_SPEED,
    "gz": C.GANTRY_XZ_SPEED,
    "lift": C.GANTRY_LIFT_SPEED,
    "ct": C.TURNTABLE_SPEED,
    "cr": C.CONVEYOR_SPEED,
}

_AXIS_LIMITS = {
    "gx": (C.GANTRY_X_MIN, C.GANTRY_X_MAX),
    "gz": (C.GANTRY_Z_MIN, C.GANTRY_Z_MAX),
    "lift": (0.0, C.GANTRY_LIFT_MAX),
    "ct": (C.TURNTABLE_MIN, C.TURNTABLE_MAX),
    "cr": (C.REACH_MIN, C.REACH_MAX),
}

_AXIS_MOTOR = {
    "gx": C.MOTOR_GANTRY_X,
    "gz": C.MOTOR_GANTRY_Z,
    "lift": C.MOTOR_GANTRY_LIFT,
    "ct": C.MOTOR_TURNTABLE,
    "cr": C.MOTOR_CONVEYOR_REACH,
}

_AXIS_SENSOR = {
    "gx": C.SENSOR_GANTRY_X,
    "gz": C.SENSOR_GANTRY_Z,
    "lift": C.SENSOR_GANTRY_LIFT,
    "ct": C.SENSOR_TURNTABLE,
    "cr": C.SENSOR_CONVEYOR_REACH,
}


@dataclass
class DockState:
    """
    What the station knows about the robot in its bay.

    `slots` is what R3 REPORTS it is carrying, keyed by (row, col) -> container
    id or None. On hardware this arrives over the message bus, not from a
    sensor, so it is a claim rather than an observation -- which is why the
    station probes before it picks.

    `dyaw` is R3's frame rotation relative to the station -- the TOTAL, not an
    error. A correctly parked nose-in robot reads pi, not zero. Keeping the raw
    value here means geometry.slot_xz() can stay dumb and just rotate by what it
    is given, and the convention lives in exactly one place (C.R3_DOCK_YAW).
    """
    present: bool = False
    dx: float = 0.0
    dz: float = 0.0
    dyaw: float = 0.0
    slots: dict = field(default_factory=dict)
    robot: str = ""

    @property
    def yaw_error(self) -> float:
        """How far off the expected docking heading R3 actually is."""
        e = self.dyaw - C.R3_DOCK_YAW
        return math.atan2(math.sin(e), math.cos(e))

    def well_aligned(self) -> bool:
        return (math.hypot(self.dx, self.dz) <= C.DOCK_POS_TOL and
                abs(self.yaw_error) <= C.DOCK_YAW_TOL)


class StationIO(ABC):
    """Everything R2's logic is allowed to know about its own hardware."""

    # ── Clock and stepping ────────────────────────────────────────────
    @abstractmethod
    def control_period(self) -> float: ...

    @abstractmethod
    def now(self) -> float: ...

    @abstractmethod
    def step(self) -> bool:
        """Advance one control period. False means shut down."""

    # ── Axes ──────────────────────────────────────────────────────────
    @abstractmethod
    def axis(self, name: str) -> float:
        """Current position of a prismatic axis, in metres."""

    @abstractmethod
    def command_axis(self, name: str, target: float) -> None:
        """Command an axis to an absolute position."""

    @abstractmethod
    def set_belt(self, speed: float) -> None: ...

    # ── End effector ──────────────────────────────────────────────────
    @abstractmethod
    def latch(self) -> None: ...

    @abstractmethod
    def unlatch(self) -> None: ...

    @abstractmethod
    def is_latched(self) -> bool: ...

    @abstractmethod
    def head_presence(self) -> bool:
        """Is there something latchable directly below the head, right now?"""

    # ── Sensing ───────────────────────────────────────────────────────
    @abstractmethod
    def funnel_take(self) -> str | None:
        """Pop one item that has fallen through the funnel, or None."""

    @abstractmethod
    def probe_slot(self, slot: G.Slot) -> bool | None:
        """
        True/False if the hardware can sense whether the slot holds a
        container; None if it cannot sense this slot at all.
        """

    @abstractmethod
    def dock_state(self) -> DockState: ...

    def accept_item(self, item_id: str) -> None:
        """
        Tell the backend an item has entered the conveyor.

        In Webots and on real hardware this is a no-op -- gravity already put
        the item on the belt and the station is only being informed. The
        headless model overrides it, because it has no gravity and needs to be
        told. Not abstract, so a backend that does not care can ignore it.
        """

    # ── Convenience shared by every backend ───────────────────────────
    def at(self, name: str, target: float) -> bool:
        return abs(self.axis(name) - target) <= C.AXIS_TOL

    def lift_is_stowed(self) -> bool:
        return self.axis("lift") <= C.LIFT_TRAVEL_SAFE + C.AXIS_TOL

    @staticmethod
    def clamp_axis(name: str, value: float) -> float:
        lo, hi = _AXIS_LIMITS[name]
        return lo if value < lo else (hi if value > hi else value)


# ═══════════════════════════════════════════════════════════════════════
#  SimStationIO -- the whole station, in memory, with a conscience
# ═══════════════════════════════════════════════════════════════════════

# Where a container can be.
AT_SLOT = "slot"
AT_HEAD = "head"


@dataclass
class _Container:
    cid: str
    place: str          # AT_SLOT or AT_HEAD
    slot: G.Slot | None
    items: int = 0


class SimStationIO(StationIO):
    """
    A headless model of R2 accurate enough to catch sequencing mistakes.

    Deliberately NOT a physics engine. Axes move at constant speed toward their
    target, containers are point objects at slot centres, and nothing has mass.
    What it does model is *legality*: which operations are physically possible
    from the current configuration.
    """

    XZ_TOL = 0.010      # m -- how close the head must be over a container
    Y_TOL = 0.006       # m -- how close in height to make a latch

    def __init__(self, containers=None, seed_items=None, quiet=False):
        self._t = 0.0
        self._period = C.CONTROL_PERIOD
        # Home each axis inside its own limits. `cr` is a radius, so its home
        # is REACH_MIN, not zero -- zero is not a position the belt can be in,
        # and starting outside the limits made the first commanded move look
        # like a huge travel.
        self._pos = {a: max(_AXIS_LIMITS[a][0], min(0.0, _AXIS_LIMITS[a][1]))
                     for a in AXES}
        self._target = dict(self._pos)
        self._belt = 0.0
        self._latched = False
        self._quiet = quiet

        self.violations: list[str] = []
        self.log: list[str] = []

        # Container inventory. containers = {"c1": Slot(...), ...}
        self.containers: dict[str, _Container] = {}
        for cid, slot in (containers or {}).items():
            self.containers[cid] = _Container(cid, AT_SLOT, slot,
                                              (seed_items or {}).get(cid, 0))

        # Items queued to fall through the funnel: list of (time, item_id).
        self._pending_items: list[tuple[float, str]] = []
        self._dock = DockState()

        # Set True by the scenario when the belt should actually discharge.
        self._belt_run_since: float | None = None

    # ── Scenario setup, used by tests ─────────────────────────────────

    def schedule_item(self, at_time: float, item_id: str):
        self._pending_items.append((at_time, item_id))
        self._pending_items.sort()

    def dock_robot(self, robot="R3", dx=0.0, dz=0.0, yaw_error=0.0, slots=None):
        """Park a robot in the bay. `yaw_error` is the deviation from the
        expected docking heading, because that is what a test wants to say --
        "20 degrees crooked", not "pi plus 20 degrees"."""
        self._dock = DockState(True, dx, dz, C.R3_DOCK_YAW + yaw_error,
                               dict(slots or {}), robot)

    def undock_robot(self):
        self._dock = DockState()

    def container_at(self, slot: G.Slot) -> str | None:
        for c in self.containers.values():
            if c.place == AT_SLOT and c.slot == slot:
                return c.cid
        return None

    def held(self) -> str | None:
        for c in self.containers.values():
            if c.place == AT_HEAD:
                return c.cid
        return None

    def snapshot(self):
        """Ground truth, for assertions."""
        return {c.cid: (c.place, str(c.slot) if c.slot else None, c.items)
                for c in sorted(self.containers.values(), key=lambda c: c.cid)}

    # ── Internal helpers ──────────────────────────────────────────────

    def _violate(self, what: str):
        msg = f"[t={self._t:6.2f}] {what}"
        self.violations.append(msg)
        if not self._quiet:
            print("  !! VIOLATION", msg)

    def _note(self, what: str):
        self.log.append(f"[t={self._t:6.2f}] {what}")

    def _head_xz(self):
        return self._pos["gx"], self._pos["gz"]

    def _head_y(self):
        return C.GANTRY_RAIL_Y - self._pos["lift"]

    def _slot_world(self, slot: G.Slot):
        return G.slot_xz(slot, self._dock.dx, self._dock.dz, self._dock.dyaw)

    def _slot_under_head(self, require_height_for: str | None = None):
        """
        Which slot is the head currently over? Optionally also require the head
        to be at the correct latch height for that slot's grid.
        """
        hx, hz = self._head_xz()
        for grid in (G.R2, G.R3):
            if grid == G.R3 and not self._dock.present:
                continue
            for slot in G.all_slots(grid):
                sx, sz = self._slot_world(slot)
                if abs(hx - sx) <= self.XZ_TOL and abs(hz - sz) <= self.XZ_TOL:
                    if require_height_for is None:
                        return slot
                    if abs(self._head_y() - G.latch_y(slot.grid)) <= self.Y_TOL:
                        return slot
                    return None
        return None

    # ── StationIO ─────────────────────────────────────────────────────

    def control_period(self): return self._period

    def now(self): return self._t

    def axis(self, name): return self._pos[name]

    def command_axis(self, name, target):
        if name not in AXES:
            raise KeyError(name)
        self._target[name] = self.clamp_axis(name, target)

    def set_belt(self, speed):
        if speed != 0.0 and self._belt == 0.0:
            self._belt_run_since = self._t
        elif speed == 0.0:
            self._belt_run_since = None
        self._belt = speed

    def latch(self):
        if self._latched:
            return
        slot = self._slot_under_head(require_height_for="latch")
        if slot is None:
            self._violate("latch() with the head not aligned over any slot "
                          f"at latch height (x={self._pos['gx']:+.3f} "
                          f"z={self._pos['gz']:+.3f} y={self._head_y():.3f})")
            return
        cid = self.container_at(slot)
        if cid is None:
            self._violate(f"latch() over {slot}, which is empty")
            return
        self._latched = True
        self.containers[cid].place = AT_HEAD
        self.containers[cid].slot = None
        self._note(f"latched {cid} from {slot}")

    def unlatch(self):
        if not self._latched:
            return                            # unlatching twice is benign
        cid = self.held()
        slot = self._slot_under_head(require_height_for="release")
        if slot is None:
            self._violate(f"unlatch() released {cid} in mid-air "
                          f"(x={self._pos['gx']:+.3f} z={self._pos['gz']:+.3f} "
                          f"y={self._head_y():.3f})")
            # The container still has to go somewhere. It falls, and is gone.
            self.containers.pop(cid, None)
            self._latched = False
            return
        occupant = self.container_at(slot)
        if occupant is not None:
            self._violate(f"unlatch() dropped {cid} onto {slot}, "
                          f"already holding {occupant}")
        self._latched = False
        self.containers[cid].place = AT_SLOT
        self.containers[cid].slot = slot
        self._note(f"released {cid} into {slot}")

    def is_latched(self): return self._latched

    def head_presence(self):
        slot = self._slot_under_head(require_height_for="presence")
        return slot is not None and self.container_at(slot) is not None

    def funnel_take(self):
        if not self._pending_items:
            return None
        t, item = self._pending_items[0]
        if t <= self._t:
            self._pending_items.pop(0)
            self._note(f"funnel delivered {item}")
            return item
        return None

    def probe_slot(self, slot):
        # The sim models a presence sensor in every R2 slot, and none on R3 --
        # which mirrors reality: you own R2's hardware, R3's slot state is a
        # message you have to trust.
        if slot.grid == G.R2:
            return self.container_at(slot) is not None
        return None

    def dock_state(self):
        return self._dock

    # ── The step ──────────────────────────────────────────────────────

    def step(self) -> bool:
        dt = self._period

        # Interlock check BEFORE moving: is a horizontal move being attempted
        # while the lift is down?
        lowered = self._pos["lift"] > C.LIFT_TRAVEL_SAFE + C.AXIS_TOL
        wants_horizontal = (
            abs(self._target["gx"] - self._pos["gx"]) > C.AXIS_TOL or
            abs(self._target["gz"] - self._pos["gz"]) > C.AXIS_TOL)
        if lowered and wants_horizontal:
            self._violate(
                f"horizontal gantry move commanded with lift extended "
                f"{self._pos['lift']:.3f} m "
                f"(gx {self._pos['gx']:+.3f}->{self._target['gx']:+.3f}, "
                f"gz {self._pos['gz']:+.3f}->{self._target['gz']:+.3f})")

        # The belt lives at CONVEYOR_Y and the gantry head descends straight
        # through that plane. Measured: at reach 0.150 the belt tip clashed
        # with the head over row 0 by 17 mm. The station must park the
        # platform before it lowers anywhere the belt can be.
        head_y = C.GANTRY_RAIL_Y - self._pos["lift"]
        if head_y <= C.CONVEYOR_Y + 0.005:
            if self._belt_footprint_contains(self._pos["gx"], self._pos["gz"]):
                self._violate(
                    "gantry head lowered to y=%.3f at (%+.3f, %+.3f) while the "
                    "belt was there -- park the platform first (%.0f deg, "
                    "reach %.3f)"
                    % (head_y, self._pos["gx"], self._pos["gz"],
                       math.degrees(C.TURNTABLE_PARK), C.REACH_PARK))

        # Descending onto an occupied slot while already carrying something.
        if self._latched and self._target["lift"] > self._pos["lift"]:
            slot = self._slot_under_head()
            if slot is not None and self.container_at(slot) is not None:
                self._violate(f"descending onto {slot}, which is occupied by "
                              f"{self.container_at(slot)}, while holding "
                              f"{self.held()}")

        # Move every axis toward its target at its own speed.
        for a in AXES:
            delta = self._target[a] - self._pos[a]
            limit = _AXIS_SPEED[a] * dt
            if abs(delta) <= limit:
                self._pos[a] = self._target[a]
            else:
                self._pos[a] += math.copysign(limit, delta)

        # Belt discharge: after the belt has run long enough, whatever it is
        # carrying falls into the grid cell under its lip.
        if self._belt_run_since is not None and \
                self._t - self._belt_run_since >= C.BELT_DISCHARGE_TIME:
            self._discharge()
            self._belt_run_since = None
            self._belt = 0.0

        self._t += dt
        return True

    def _belt_footprint_contains(self, x, z):
        """Is (x, z) under the belt, at its current angle and extension?"""
        th, reach = self._pos["ct"], self._pos["cr"]
        # Into the belt's own frame: along the radius, and across it.
        dx, dz = x - C.TURNTABLE_X, z - C.TURNTABLE_Z
        c, s = math.cos(th), math.sin(th)
        along = dx * c + dz * s
        across = -dx * s + dz * c
        return (reach - C.BELT_LEN <= along <= reach
                and abs(across) <= C.BELT_WIDTH / 2)

    def _discharge(self):
        """The conveyor tips its load into whatever is below its lip."""
        if self._carrying is None:
            self._violate("belt discharged with nothing on it")
            return
        # Where the belt tip is, in station-local (x, z), from the polar pair.
        th, rr = self._pos["ct"], self._pos["cr"]
        cx = C.TURNTABLE_X + rr * math.cos(th)
        cz = C.TURNTABLE_Z + rr * math.sin(th)
        target = None
        for slot in G.all_slots(G.R2):
            sx, sz = G.slot_xz(slot)
            if abs(cx - sx) <= self.XZ_TOL and abs(cz - sz) <= self.XZ_TOL:
                target = slot
                break
        if target is None:
            self._violate(f"belt discharged {self._carrying} at "
                          f"{math.degrees(th):+.1f} deg r={rr:.3f} "
                          f"-> x={cx:+.3f} z={cz:+.3f}, over no slot")
            self._carrying = None
            return
        cid = self.container_at(target)
        if cid is None:
            self._violate(f"belt discharged {self._carrying} into {target}, "
                          f"which has no container -- medicine on the floor")
            self._carrying = None
            return
        self.containers[cid].items += 1
        self._note(f"discharged {self._carrying} into {cid} at {target}")
        self._carrying = None

    # The conveyor's payload is set by the state machine when it accepts an
    # item from the funnel. Kept as a plain attribute so a test can inspect it.
    _carrying: str | None = None

    def accept_item(self, item_id: str):
        if self._carrying is not None:
            self._violate(f"conveyor already carrying {self._carrying}, "
                          f"cannot accept {item_id}")
            return
        self._carrying = item_id


# ═══════════════════════════════════════════════════════════════════════
#  WebotsStationIO
# ═══════════════════════════════════════════════════════════════════════

# ═══════════════════════════════════════════════════════════════════════
#  The station transform, defined once
# ═══════════════════════════════════════════════════════════════════════
#
# Placing a container and recognising a strip that has landed are the same
# transform in opposite directions. They lived as two hand-written copies in
# two files, which is exactly how you get a funnel watcher that is silently
# 40 cm out and reads as "the sensor never fires".
#
# A rotation of `yaw` about +Y in Webots' NUE frame is the standard R_y:
#
#     wx =  x cos(t) + z sin(t)
#     wz = -x sin(t) + z cos(t)
#
# The minus sign is on the wz term, and it is the whole ballgame. The version
# this replaced had it on wx instead, which is the mirror image. That is
# correct at yaw 0 and at yaw pi and wrong everywhere else, so a station tried
# only at those two angles looks fine; at the -90 deg the merged world uses,
# it put four containers 46 cm off the deck and onto the floor.
#
# A round-trip test does NOT catch this. Mirror-and-unmirror round-trips
# perfectly. The test below anchors on a known pair instead: R2's funnel and
# R1's chute are built to be the same point in the world, so the transform has
# to map one onto the other.

def station_to_world(local, station_p, station_yaw):
    x, y, z = local
    ca, sa = math.cos(station_yaw), math.sin(station_yaw)
    return (station_p[0] + x * ca + z * sa,
            station_p[1] + y,
            station_p[2] - x * sa + z * ca)


def world_to_station(world, station_p, station_yaw):
    dx, dz = world[0] - station_p[0], world[2] - station_p[2]
    ca, sa = math.cos(station_yaw), math.sin(station_yaw)
    return (dx * ca - dz * sa,
            world[1] - station_p[1],
            dx * sa + dz * ca)


class WebotsStationIO(StationIO):
    """
    The real thing, in simulation. Requires R2SortingStation.proto and a
    Supervisor, because slot occupancy and R3's dock pose are read from the
    scene tree rather than from sensors that do not exist yet.

    Everything Supervisor-derived here is marked SUPERVISOR: in the comments.
    That is the same discipline the Pi audit asked for on R3 -- the ground
    truth you can use in Webots and cannot use on hardware should be visible at
    a glance, so the port knows what it must replace.
    """

    def __init__(self, robot=None, dock_robot_def="R3_DELIVERY"):
        from controller import Supervisor  # noqa: F401  (Webots only)
        self.robot = robot or Supervisor()
        self._timestep = int(self.robot.getBasicTimeStep())

        self.motors = {}
        self.sensors = {}
        for a in AXES:
            m = self.robot.getDevice(_AXIS_MOTOR[a])
            s = self.robot.getDevice(_AXIS_SENSOR[a])
            if m is None or s is None:
                raise RuntimeError(
                    f"R2 axis {a!r} missing: motor {_AXIS_MOTOR[a]!r} or "
                    f"sensor {_AXIS_SENSOR[a]!r} not found in the PROTO")
            s.enable(self._timestep)
            self.motors[a] = m
            self.sensors[a] = s

        self.belt = self.robot.getDevice(C.MOTOR_BELT)
        if self.belt is not None:
            self.belt.setPosition(float("inf"))
            self.belt.setVelocity(0.0)

        self.connector = self.robot.getDevice(C.CONNECTOR_HEAD)
        if self.connector is None:
            raise RuntimeError(f"connector {C.CONNECTOR_HEAD!r} not found")
        self.connector.enablePresence(self._timestep)

        self.funnel = self.robot.getDevice(C.FUNNEL_DETECTOR)
        if self.funnel is not None:
            self.funnel.enable(self._timestep)
        self._funnel_was_blocked = False
        self._item_counter = 0

        # SUPERVISOR: the funnel watcher. See funnel_take().
        self._root_children = self.robot.getRoot().getField("children")
        self._watch: dict[str, object] = {}     # DEF name -> node
        self._watch_count = -1                  # root child count when last scanned
        self._funnel_seen: set[str] = set()     # DEF names already consumed
        self._funnel_queue: list[str] = []      # detected, not yet taken

        # SUPERVISOR: the docked robot's node, for reading its true pose.
        self._dock_def = dock_robot_def
        self._dock_node = self.robot.getFromDef(dock_robot_def)
        self._self_node = self.robot.getSelf()

    def control_period(self): return self._timestep / 1000.0

    def now(self): return self.robot.getTime()

    def step(self) -> bool:
        ok = self.robot.step(self._timestep) != -1
        # Sample the funnel EVERY tick, not only when the state machine happens
        # to ask. funnel_take() is called from _tick_receiving, and only when no
        # conveyor job is in flight -- so a strip arriving mid-job sat in the
        # throat for seconds. A sensor that only reads when the logic is ready
        # to hear from it is not a sensor.
        if ok:
            self._scan_funnel_volume()
        return ok

    def axis(self, name): return self.sensors[name].getValue()

    def command_axis(self, name, target):
        self.motors[name].setPosition(self.clamp_axis(name, target))

    def set_belt(self, speed):
        if self.belt is not None:
            self.belt.setVelocity(speed)

    def latch(self): self.connector.lock()

    def unlatch(self): self.connector.unlock()

    def is_latched(self): return self.connector.isLocked()

    def head_presence(self): return self.connector.getPresence() == 1

    # ── The funnel ────────────────────────────────────────────────────
    #
    # Two independent triggers, deduplicated, because in simulation neither is
    # sufficient alone:
    #
    #   beam       the through-beam in the PROTO. This is the sensor the real
    #              station will have, so it stays. Edge-triggered, not level-
    #              triggered: a beam that stays broken because something is
    #              stuck must not read as an endless stream of medicines.
    #              It tunnels — a 10 mm tablet crosses a zero-width ray in less
    #              than one 8 ms tick.
    #
    #   supervisor a capture volume around the throat, checked against every
    #              loose strip and tablet in the world. Cannot tunnel, and it
    #              knows WHICH item arrived rather than just that one did —
    #              which is what lets the station route a named medicine
    #              instead of a fabricated `item3`.
    #
    # SUPERVISOR: the volume check is scene-tree ground truth. On hardware it
    # is replaced by the beam plus whatever identifies the item — a barcode
    # read on the belt, or simply trusting R1's report of what it dropped.

    _FUNNEL_PREFIXES = ("STRIP_", "MED_")

    def _refresh_watch(self):
        """Rebuild the watch list when the scene tree has gained or lost a
        top-level node. Scanning 237 root children every tick would cost more
        than the rest of the station put together; scanning them when the count
        changes costs nothing on the ticks where nothing happened."""
        n = self._root_children.getCount()
        if n == self._watch_count:
            return
        self._watch_count = n
        self._watch = {}
        for i in range(n):
            node = self._root_children.getMFNode(i)
            name = node.getDef()
            if name and name.startswith(self._FUNNEL_PREFIXES) \
                    and name not in self._funnel_seen:
                self._watch[name] = node

    def _world_to_station(self, p):
        sp = self._self_node.getField("translation").getSFVec3f()
        sr = self._self_node.getField("rotation").getSFRotation()
        return world_to_station(p, sp, sr[3] if sr[1] > 0 else -sr[3])

    def funnel_debug(self, now):
        """
        Say where every loose strip is, in R2's own frame, and why it has not
        been taken.

        Because "the funnel did not catch it" has at least five causes that all
        look identical from the console: the node was never created, it was
        created outside the mouth, it is resting on a wall above the capture
        band, it fell through to the floor, or the watcher is not looking at it
        at all. Guessing between them from a screenshot is how the last two
        days went.
        """
        self._refresh_watch()
        if not self._watch:
            return ("[funnel] t=%6.1f  watching NOTHING. Either no strip has "
                    "been created, or its DEF does not start with %s"
                    % (now, " / ".join(self._FUNNEL_PREFIXES)))
        lines = ["[funnel] t=%6.1f  watching %d" % (now, len(self._watch))]
        for name, node in self._watch.items():
            try:
                x, y, z = self._world_to_station(node.getPosition())
            except Exception:
                lines.append("    %-22s node is gone" % name)
                continue
            r = math.hypot(x - C.FUNNEL_X, z)
            in_y = C.FUNNEL_CAPTURE_Y_LO <= y <= C.FUNNEL_CAPTURE_Y_HI
            in_r = r <= C.FUNNEL_CAPTURE_R
            why = ("in the band" if in_y and in_r else
                   "too high, still falling" if y > C.FUNNEL_CAPTURE_Y_HI else
                   "BELOW the band -- it went past, or through"
                   if y < C.FUNNEL_CAPTURE_Y_LO else
                   "in the Y band but %.0f mm off axis (limit %.0f)"
                   % (r * 1000, C.FUNNEL_CAPTURE_R * 1000))
            lines.append("    %-22s local (%+.3f, %.3f, %+.3f)  r=%.3f  %s"
                         % (name, x, y, z, r, why))
        return "\n".join(lines)

    def _scan_funnel_volume(self):
        if self._self_node is None:
            return
        self._refresh_watch()
        landed = []
        for name, node in self._watch.items():
            try:
                p = node.getPosition()
            except Exception:
                landed.append(name)          # node is gone; stop watching it
                continue
            x, y, z = self._world_to_station(p)
            if not (C.FUNNEL_CAPTURE_Y_LO <= y <= C.FUNNEL_CAPTURE_Y_HI):
                continue
            if math.hypot(x - C.FUNNEL_X, z) > C.FUNNEL_CAPTURE_R:
                continue
            landed.append(name)
            # A strip keeps R1's DEF name, which is the id R1 logged against
            # the order. The stand-in tablets are DEF'd MED_<item id> because
            # a DEF has to be a single token; the item id is what the station
            # is waiting for, so hand back the id, not the DEF.
            self._funnel_queue.append(
                name[4:] if name.startswith("MED_") else name)
            # It is on the belt now, and the belt is modelled, not simulated.
            # Leaving the mesh in the throat would let it be counted again by
            # the beam and would eventually build a plug of stale tablets.
            try:
                node.remove()
            except Exception:
                pass
        for name in landed:
            self._watch.pop(name, None)
            self._funnel_seen.add(name)

    def funnel_take(self):
        """Pop one item that has fallen through the funnel, or None."""
        self._scan_funnel_volume()   # cheap; step() has usually done it already

        if self.funnel is not None:
            blocked = self.funnel.getValue() < self.funnel.getMaxValue() * 0.5
            if blocked and not self._funnel_was_blocked:
                # A beam edge with nothing queued means the supervisor missed
                # it — keep the item rather than lose it, even nameless.
                if not self._funnel_queue:
                    self._item_counter += 1
                    self._funnel_queue.append(f"item{self._item_counter}")
            self._funnel_was_blocked = blocked

        return self._funnel_queue.pop(0) if self._funnel_queue else None

    def probe_slot(self, slot):
        # SUPERVISOR: no per-slot sensor exists in the PROTO yet, so occupancy
        # comes from the scene tree. Replacing this with real slot sensors (an
        # IR pair per cell, ~Rs 40 each) is a BOM item for the R2 prototype.
        if slot.grid != G.R2 or self._self_node is None:
            return None
        return None    # not yet wired; state machine falls back to bookkeeping

    def dock_state(self):
        # SUPERVISOR: R3's true pose. On hardware this becomes a fiducial read
        # from R2's camera, or a docking switch pair, or a pose message from R3.
        if self._dock_node is None:
            self._dock_node = self.robot.getFromDef(self._dock_def)
        if self._dock_node is None or self._self_node is None:
            return DockState()

        rp = self._dock_node.getField("translation").getSFVec3f()
        sp = self._self_node.getField("translation").getSFVec3f()
        rr = self._dock_node.getField("rotation").getSFRotation()
        sr = self._self_node.getField("rotation").getSFRotation()

        # World is NUE; the station's local frame is (x, z) with +X forward.
        s_yaw = sr[3] if sr[1] > 0 else -sr[3]
        r_yaw = rr[3] if rr[1] > 0 else -rr[3]

        # World -> station-local, via the one shared definition. This method
        # already had the sign right; the container placer did not, and the two
        # sat in different files disagreeing for weeks. Now there is one.
        lx, _, lz = world_to_station(rp, sp, s_yaw)

        dyaw = math.atan2(math.sin(r_yaw - s_yaw), math.cos(r_yaw - s_yaw))
        present = abs(lx - C.R3_DOCK_CX) < 0.5 and abs(lz - C.R3_DOCK_CZ) < 0.5
        return DockState(present=present,
                         dx=lx - C.R3_DOCK_CX,
                         dz=lz - C.R3_DOCK_CZ,
                         dyaw=dyaw,
                         slots={},
                         robot=self._dock_def)


# ═══════════════════════════════════════════════════════════════════════
#  PiStationIO -- the remaining hardware surface, enumerated
# ═══════════════════════════════════════════════════════════════════════

class PiStationIO(StationIO):
    """
    Not implemented. Listed so the hardware scope is a fixed, countable list
    rather than a surprise, exactly as PiIO does for R3.

    To build R2 for real you need:
      1. Three stepper drivers (gantry X, Z, lift) + homing limit switches.
         Position feedback is open-loop step counting; homing on every power-up
         is mandatory, there is no absolute encoder.
      2. Two more steppers or servos for the conveyor X/Z positioning.
      3. One DC gearmotor for the belt.
      4. An electromagnet or vacuum cup on the head, plus a current/pressure
         sense line so is_latched() reports reality instead of intent.
      5. A through-beam sensor in the funnel throat (funnel_take()).
      6. Nine slot-occupancy sensors, one per R2 cell (probe_slot()).
      7. Docking detection for R3: a fiducial marker + camera, or two
         micro-switches on the bay rails.
      8. An emergency stop that cuts motor power in hardware, not in Python.

    Items 4 and 6 are the ones the simulation currently lets you skip, and the
    ones that will hurt if you skip them on the bench.
    """

    def __init__(self, *args, **kwargs):
        raise NotImplementedError(PiStationIO.__doc__)

    def control_period(self): raise NotImplementedError
    def now(self): raise NotImplementedError
    def step(self): raise NotImplementedError
    def axis(self, name): raise NotImplementedError
    def command_axis(self, name, target): raise NotImplementedError
    def set_belt(self, speed): raise NotImplementedError
    def latch(self): raise NotImplementedError
    def unlatch(self): raise NotImplementedError
    def is_latched(self): raise NotImplementedError
    def head_presence(self): raise NotImplementedError
    def funnel_take(self): raise NotImplementedError
    def probe_slot(self, slot): raise NotImplementedError
    def dock_state(self): raise NotImplementedError
