"""
station_core.py -- R2's logic. Imports no Webots, no GPIO, no hardware.
========================================================================

Structure mirrors nav_core.py:

    SlotBook     -- what the station believes is in each slot
    plan_swap()  -- a PURE function: given two grids, what transfers happen?
    Transfer     -- one container, one pick, one place, as a sub-state machine
    ConveyorJob  -- one item, positioned and discharged
    SortingStation -- the top-level machine that owns the others

TWO HABITS CARRIED OVER FROM THE R3 WORK
----------------------------------------

1. *Exactly one actuator write per tick.* Every tick builds a complete command
   for all six actuators, defaulting to "hold position, belt stopped", and
   writes it once at the bottom of tick(). pharmabot learned this the hard way:
   a branch that issues no command leaves the hardware running on its last one.
   On R3 that meant wheels that would not stop. On a gantry it means a head
   that keeps descending.

2. *Gate the action, not the state.* The travel interlock vetoes a horizontal
   MOVE while the lift is down. It does not veto being in a lowered state, and
   it never blocks retracting the lift -- because retracting is the manoeuvre
   that resolves the situation. A safety rule that removes your escape route is
   how the R3 safety layer deadlocked itself in Phase 2, four times.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import config as C
import geometry as G
from station_io import AXES, StationIO


# ═══════════════════════════════════════════════════════════════════════
#  Inventory bookkeeping
# ═══════════════════════════════════════════════════════════════════════

EMPTY = "empty"
PARTIAL = "partial"
FULL = "full"


@dataclass
class Record:
    """One container, as the station understands it."""
    cid: str
    items: int = 0

    @property
    def state(self):
        if self.items <= 0:
            return EMPTY
        if self.items >= C.ITEMS_PER_CONTAINER:
            return FULL
        return PARTIAL


class SlotBook:
    """
    Occupancy of one grid. Deliberately a thin wrapper rather than a raw dict,
    so that "is this slot free" has exactly one definition.
    """

    def __init__(self, grid: str):
        self.grid = grid
        self._slots: dict[G.Slot, Record | None] = {
            s: None for s in G.all_slots(grid)}

    # ── queries ───────────────────────────────────────────────────────
    def get(self, slot): return self._slots[slot]

    def occupied(self, slot): return self._slots[slot] is not None

    def slots(self): return list(self._slots.keys())

    def free_slots(self):
        return [s for s, r in self._slots.items() if r is None]

    def occupied_slots(self):
        return [s for s, r in self._slots.items() if r is not None]

    def slots_in_state(self, state):
        return [s for s, r in self._slots.items()
                if r is not None and r.state == state]

    def find(self, cid):
        for s, r in self._slots.items():
            if r is not None and r.cid == cid:
                return s
        return None

    def count(self): return len(self.occupied_slots())

    # ── mutation ──────────────────────────────────────────────────────
    def put(self, slot, record: Record):
        if self._slots[slot] is not None:
            raise ValueError(f"{slot} already holds {self._slots[slot].cid}")
        self._slots[slot] = record

    def take(self, slot) -> Record:
        r = self._slots[slot]
        if r is None:
            raise ValueError(f"{slot} is empty")
        self._slots[slot] = None
        return r

    def summary(self):
        parts = []
        for s in self.slots():
            r = self._slots[s]
            parts.append(f"{s.row}{s.col}:{'-' if r is None else r.cid}"
                         f"{'' if r is None else '/' + r.state[0]}")
        return " ".join(parts)


# ═══════════════════════════════════════════════════════════════════════
#  The swap plan -- a pure function, so it can be tested without a machine
# ═══════════════════════════════════════════════════════════════════════

@dataclass
class Move:
    src: G.Slot
    dst: G.Slot
    why: str

    def __str__(self):
        return f"{self.why}: {self.src} -> {self.dst}"


@dataclass
class SwapPlan:
    moves: list = field(default_factory=list)
    error: str | None = None
    notes: list = field(default_factory=list)

    @property
    def ok(self): return self.error is None


def plan_swap(r2: SlotBook, r3: SlotBook) -> SwapPlan:
    """
    Work out the full sequence of container moves for one R3 visit.

    The ordering rule is Ganesh's: R3 arrives carrying empty containers, and
    the gantry clears those into R2 BEFORE loading anything full. That is not
    just politeness -- R3's grid is 2x2 and usually arrives full of empties, so
    without unloading first there is nowhere to put a full container.

    Returns a plan rather than performing anything, so the caller can reject an
    impossible visit before the gantry moves a millimetre.
    """
    plan = SwapPlan()

    empties = sorted(r3.slots_in_state(EMPTY), key=lambda s: (s.row, s.col))
    free_r2 = sorted(r2.free_slots(), key=lambda s: (s.row, s.col))

    if len(empties) > len(free_r2):
        plan.error = (
            f"R3 is carrying {len(empties)} empty container(s) but R2 has only "
            f"{len(free_r2)} free slot(s). Refusing the visit rather than "
            f"stranding containers.")
        return plan

    for src, dst in zip(empties, free_r2):
        plan.moves.append(Move(src, dst, "unload empty"))

    # After unloading, these R3 slots are available.
    r3_free_after = sorted(
        set(r3.free_slots()) | set(empties), key=lambda s: (s.row, s.col))

    full = sorted(r2.slots_in_state(FULL), key=lambda s: (s.row, s.col))
    n = min(len(full), len(r3_free_after))

    if len(full) > n:
        # No silent caps: say out loud what is being left behind.
        plan.notes.append(
            f"{len(full) - n} full container(s) stay at R2 -- R3 has room for "
            f"{n} this trip.")
    if n == 0 and not plan.moves:
        plan.notes.append("nothing to do: no empties to clear, nothing staged.")

    for src, dst in zip(full[:n], r3_free_after[:n]):
        plan.moves.append(Move(src, dst, "load full"))

    return plan


# ═══════════════════════════════════════════════════════════════════════
#  Actuator command -- built fresh each tick, written once
# ═══════════════════════════════════════════════════════════════════════

class Command:
    """
    The complete actuator state for one tick.

    Constructed as "hold everything where it is, belt off, latch unchanged",
    then modified by whichever sub-machine is active. Nothing touches the
    hardware until SortingStation.tick() writes this at the very bottom.
    """

    def __init__(self, io: StationIO):
        self.axis = {a: io.axis(a) for a in AXES}
        self.belt = 0.0
        self.latch = io.is_latched()
        self.vetoed = None

    def move(self, name, target):
        self.axis[name] = target

    def apply(self, io: StationIO):
        # Travel interlock. Checked HERE, at the single write point, so no
        # sub-machine can route around it.
        if C.FIX_GANTRY_TRAVEL_INTERLOCK:
            lowered = io.axis("lift") > C.LIFT_TRAVEL_SAFE + C.AXIS_TOL
            moving_x = abs(self.axis["gx"] - io.axis("gx")) > C.AXIS_TOL
            moving_z = abs(self.axis["gz"] - io.axis("gz")) > C.AXIS_TOL
            if lowered and (moving_x or moving_z):
                self.axis["gx"] = io.axis("gx")
                self.axis["gz"] = io.axis("gz")
                self.vetoed = "horizontal move blocked: lift extended"

        if C.FIX_ALWAYS_COMMAND_ACTUATORS:
            for a in AXES:
                io.command_axis(a, self.axis[a])
            io.set_belt(self.belt)
        else:
            # Legacy path, kept only so the characterisation test can show what
            # the bug looks like: command nothing unless it changed.
            for a in AXES:
                if abs(self.axis[a] - io.axis(a)) > C.AXIS_TOL:
                    io.command_axis(a, self.axis[a])
            if self.belt != 0.0:
                io.set_belt(self.belt)

        if self.latch != io.is_latched():
            io.latch() if self.latch else io.unlatch()


# ═══════════════════════════════════════════════════════════════════════
#  Transfer -- move one container from src to dst
# ═══════════════════════════════════════════════════════════════════════

RUNNING, DONE, FAILED = "running", "done", "failed"


class Transfer:
    """
    Pick a container from `src`, place it in `dst`.

    Eleven steps, and every one of them exists:

        GOTO_SRC   travel above the source, lift stowed
        DESCEND    lower to latch height
        LATCH      command the latch
        SETTLE_ON  wait LATCH_SETTLE_TIME -- a real magnet is not instant
        VERIFY_ON  confirm the latch actually took
        ASCEND     retract fully before any horizontal motion
        GOTO_DST   travel above the destination
        LOWER      descend to placement height
        RELEASE    command the release
        SETTLE_OFF wait, then retract
        RETRACT    back to stowed, done

    VERIFY_ON is the one people leave out. Without it, a failed pick sails
    through the rest of the sequence and "places" nothing, and the bookkeeping
    then says a container is somewhere it is not. Wrong inventory is worse than
    a stopped machine, because a stopped machine tells you.
    """

    GOTO_SRC = "goto_src"
    DESCEND = "descend"
    LATCH = "latch"
    SETTLE_ON = "settle_on"
    VERIFY_ON = "verify_on"
    ASCEND = "ascend"
    GOTO_DST = "goto_dst"
    LOWER = "lower"
    RELEASE = "release"
    SETTLE_OFF = "settle_off"
    RETRACT = "retract"
    FINISHED = "finished"

    def __init__(self, move: Move, dock, started_at: float):
        self.move = move
        self.dock = dock
        self.state = self.GOTO_SRC
        self.started_at = started_at
        self._mark = started_at
        self.error = None

    # ── target helpers ────────────────────────────────────────────────
    def _xz(self, slot):
        return G.slot_xz(slot, self.dock.dx, self.dock.dz, self.dock.dyaw)

    def _lift(self, slot):
        return G.lift_for_slot(slot)

    # ── the tick ──────────────────────────────────────────────────────
    def tick(self, io: StationIO, cmd: Command) -> str:
        now = io.now()
        if now - self.started_at > C.MAX_TRANSFER_TIME:
            self.error = (f"transfer {self.move} exceeded "
                          f"{C.MAX_TRANSFER_TIME:.0f} s in state {self.state}")
            return FAILED

        s = self.state

        if s == self.GOTO_SRC:
            cmd.move("lift", 0.0)
            if io.lift_is_stowed():
                sx, sz = self._xz(self.move.src)
                cmd.move("gx", sx)
                cmd.move("gz", sz)
                if io.at("gx", sx) and io.at("gz", sz):
                    self.state = self.DESCEND
            return RUNNING

        if s == self.DESCEND:
            target = self._lift(self.move.src)
            cmd.move("lift", target)
            if io.at("lift", target):
                self.state = self.LATCH
            return RUNNING

        if s == self.LATCH:
            cmd.move("lift", self._lift(self.move.src))
            if C.FIX_VERIFY_SLOT_STATE and not io.head_presence():
                self.error = (f"nothing detected under the head at "
                              f"{self.move.src}; refusing to latch")
                return FAILED
            cmd.latch = True
            self._mark = now
            self.state = self.SETTLE_ON
            return RUNNING

        if s == self.SETTLE_ON:
            cmd.move("lift", self._lift(self.move.src))
            cmd.latch = True
            if now - self._mark >= C.LATCH_SETTLE_TIME:
                self.state = self.VERIFY_ON
            return RUNNING

        if s == self.VERIFY_ON:
            cmd.move("lift", self._lift(self.move.src))
            cmd.latch = True
            if not io.is_latched():
                self.error = f"latch did not engage at {self.move.src}"
                return FAILED
            self.state = self.ASCEND
            return RUNNING

        if s == self.ASCEND:
            cmd.latch = True
            cmd.move("lift", 0.0)
            if io.lift_is_stowed():
                self.state = self.GOTO_DST
            return RUNNING

        if s == self.GOTO_DST:
            cmd.latch = True
            cmd.move("lift", 0.0)
            dx, dz = self._xz(self.move.dst)
            cmd.move("gx", dx)
            cmd.move("gz", dz)
            if io.at("gx", dx) and io.at("gz", dz):
                self.state = self.LOWER
            return RUNNING

        if s == self.LOWER:
            cmd.latch = True
            target = self._lift(self.move.dst)
            cmd.move("lift", target)
            if io.at("lift", target):
                self.state = self.RELEASE
            return RUNNING

        if s == self.RELEASE:
            cmd.move("lift", self._lift(self.move.dst))
            cmd.latch = False
            self._mark = now
            self.state = self.SETTLE_OFF
            return RUNNING

        if s == self.SETTLE_OFF:
            cmd.move("lift", self._lift(self.move.dst))
            cmd.latch = False
            if now - self._mark >= C.LATCH_SETTLE_TIME:
                self.state = self.RETRACT
            return RUNNING

        if s == self.RETRACT:
            cmd.latch = False
            cmd.move("lift", 0.0)
            if io.lift_is_stowed():
                self.state = self.FINISHED
                return DONE
            return RUNNING

        return DONE


# ═══════════════════════════════════════════════════════════════════════
#  ConveyorJob -- put one item into one container
# ═══════════════════════════════════════════════════════════════════════

class ConveyorJob:
    """Aim the turntable at `slot`, extend the belt to it, run, discharge."""

    GOTO = "goto"
    RUN = "run"
    FINISHED = "finished"

    def __init__(self, item_id: str, slot: G.Slot, started_at: float):
        self.item_id = item_id
        self.slot = slot
        self.state = self.GOTO
        self.started_at = started_at
        self._mark = started_at
        self.error = None

    def tick(self, io: StationIO, cmd: Command) -> str:
        now = io.now()
        x, z = G.slot_xz(self.slot)

        if not G.conveyor_reaches(x, z):
            self.error = f"the turntable cannot reach {self.slot}"
            return FAILED

        # Aim and extend. Rotating chooses the column, extending the row.
        theta, reach = G.slot_polar(self.slot)

        if self.state == self.GOTO:
            cmd.move("ct", theta)
            cmd.move("cr", reach)
            if io.at("ct", theta) and io.at("cr", reach):
                self._mark = now
                self.state = self.RUN
            return RUNNING

        if self.state == self.RUN:
            cmd.move("ct", theta)
            cmd.move("cr", reach)
            cmd.belt = C.BELT_SPEED
            if now - self._mark >= C.BELT_DISCHARGE_TIME + io.control_period():
                self.state = self.FINISHED
                return DONE
            return RUNNING

        return DONE


# ═══════════════════════════════════════════════════════════════════════
#  SortingStation
# ═══════════════════════════════════════════════════════════════════════

IDLE = "IDLE"
RECEIVING = "RECEIVING"
STAGED = "STAGED"
SWAPPING = "SWAPPING"
RELEASING = "RELEASING"
FAULT = "FAULT"


class SortingStation:
    """
    R2's top-level machine.

    Owns two SlotBooks (its own grid and its belief about R3's), one optional
    ConveyorJob, and one optional Transfer. Runs at the control period and
    never blocks: no loops that wait, no sleeps, no planning that takes more
    than a tick. That constraint is inherited straight from the R3 audit, where
    a synchronous A* call froze the control loop for seconds at a time.
    """

    def __init__(self, io: StationIO, verbose=True):
        self.io = io
        self.verbose = verbose

        self.r2 = SlotBook(G.R2)
        self.r3 = SlotBook(G.R3)

        self.state = IDLE
        self.fault_reason = None

        self.order: list[str] = []
        self.order_started = None
        self._job: ConveyorJob | None = None
        self._transfer: Transfer | None = None
        self._queue: list[Move] = []
        self._dock_seen = False      # R3 is in the bay
        self._dock_rejected = False  # ...and we already said it is crooked
        self._handled_dock = False   # ...and this visit has been planned
        self._last_cmd: Command | None = None

        self.ticks = 0
        self.events: list[str] = []

    # ── external interface ────────────────────────────────────────────

    def load_container(self, slot: G.Slot, cid: str, items: int = 0):
        """Place a container into a grid at startup (or after a manual reload)."""
        book = self.r2 if slot.grid == G.R2 else self.r3
        book.put(slot, Record(cid, items))

    def start_order(self, item_ids: list[str]):
        if self.state == FAULT:
            return False
        self.order = list(item_ids)
        self.order_started = self.io.now()
        self.state = RECEIVING
        self._say(f"order started: {len(self.order)} item(s)")
        return True

    def reset_fault(self):
        self.state = IDLE
        self.fault_reason = None
        self._transfer = None
        self._job = None
        self._queue = []
        self._say("fault cleared")

    # ── internals ─────────────────────────────────────────────────────

    def _say(self, msg):
        line = f"[R2 t={self.io.now():6.2f} {self.state:<9}] {msg}"
        self.events.append(line)
        if self.verbose:
            print(line)

    def _fault(self, reason):
        self.fault_reason = reason
        self.state = FAULT
        self._transfer = None
        self._job = None
        self._queue = []
        self._say(f"FAULT: {reason}")

    def _target_container_for_item(self):
        """
        Which container should the next item go into?

        Fill partially-filled containers before starting a new one. With
        ITEMS_PER_CONTAINER == 1 this is trivially "the first empty", but the
        rule is written for the general case so raising that constant does not
        silently change behaviour.
        """
        for slot in sorted(self.r2.slots_in_state(PARTIAL),
                           key=lambda s: (s.row, s.col)):
            return slot
        for slot in sorted(self.r2.slots_in_state(EMPTY),
                           key=lambda s: (s.row, s.col)):
            return slot
        return None

    # ── the tick ──────────────────────────────────────────────────────

    def tick(self) -> bool:
        """One control period. Returns False when the station should stop."""
        self.ticks += 1
        cmd = Command(self.io)

        if self.state == FAULT:
            # Everything holds position. The belt stops. Nothing self-clears:
            # a fault that quietly resolves itself is a fault you never fix.
            cmd.apply(self.io)
            self._last_cmd = cmd
            return self.io.step()

        if self.state == RECEIVING:
            self._tick_receiving(cmd)
        elif self.state in (STAGED, IDLE):
            self._tick_waiting(cmd)
        elif self.state == SWAPPING:
            self._tick_swapping(cmd)
        elif self.state == RELEASING:
            self._tick_releasing(cmd)

        cmd.apply(self.io)
        self._last_cmd = cmd
        return self.io.step()

    # ── RECEIVING ─────────────────────────────────────────────────────

    def _tick_receiving(self, cmd):
        if self.order_started is not None and \
                self.io.now() - self.order_started > C.MAX_ORDER_TIME:
            self._fault(f"order timed out after {C.MAX_ORDER_TIME:.0f} s "
                        f"with {len(self.order)} item(s) outstanding")
            return

        # An item in flight takes priority over accepting a new one.
        if self._job is not None:
            status = self._job.tick(self.io, cmd)
            if status == FAILED:
                self._fault(self._job.error)
                return
            if status == DONE:
                slot = self._job.slot
                rec = self.r2.get(slot)
                if rec is None:
                    self._fault(f"discharged into {slot} but the book says it "
                                f"is empty")
                    return
                rec.items += 1
                self._say(f"{self._job.item_id} -> {rec.cid} at {slot} "
                          f"({rec.items}/{C.ITEMS_PER_CONTAINER})")
                self._job = None
            return

        item = self.io.funnel_take()
        if item is not None:
            slot = self._target_container_for_item()
            if slot is None:
                self._fault("an item arrived but every container in R2 is "
                            "full or missing -- nowhere to put it")
                return
            self.io.accept_item(item)
            self._job = ConveyorJob(item, slot, self.io.now())
            if item in self.order:
                self.order.remove(item)
            return

        if not self.order:
            self.state = STAGED
            self._say(f"order staged. R2: {self.r2.summary()}")

    # ── IDLE / STAGED: watch for R3 ───────────────────────────────────

    def _tick_waiting(self, cmd):
        dock = self.io.dock_state()

        if not dock.present:
            if self._dock_seen:
                self._say("R3 departed")
            self._dock_seen = False
            self._dock_rejected = False
            self._handled_dock = False
            return

        if not self._dock_seen:
            self._dock_seen = True
            self._say(f"R3 docked  dx={dock.dx:+.3f} dz={dock.dz:+.3f} "
                      f"yaw_err={dock.yaw_error:+.3f}")

        if not self._handled_dock:
            # Alignment is re-checked every tick until it settles. R3 arrives
            # still rotating -- the first Webots run showed dyaw coming in at
            # 0.21 rad and decaying over about a second -- so rejecting the
            # visit outright would refuse a robot that is a moment away from
            # being parked perfectly well.
            #
            # But do NOT re-announce it every tick. The first version cleared
            # _dock_seen on rejection, so the next tick logged "R3 docked"
            # again, then rejected again: two lines of console at 31 Hz. Noise
            # like that is not cosmetic -- it buries the one line that matters.
            if not dock.well_aligned():
                if not self._dock_rejected:
                    self._dock_rejected = True
                    self._say(f"waiting for R3 to settle "
                              f"(yaw_err={dock.yaw_error:+.3f} rad, tol "
                              f"{C.DOCK_YAW_TOL:.3f})")
                return
            if self._dock_rejected:
                self._say(f"R3 settled  dx={dock.dx:+.3f} dz={dock.dz:+.3f} "
                          f"yaw_err={dock.yaw_error:+.3f}")
                self._dock_rejected = False
            self._handled_dock = True

            # Sync our belief about R3's grid from what it reports.
            self.r3 = SlotBook(G.R3)
            for (r, c), cid in (dock.slots or {}).items():
                if cid is not None:
                    self.r3.put(G.Slot(G.R3, r, c), Record(cid, 0))

            plan = plan_swap(self.r2, self.r3)
            for note in plan.notes:
                self._say(note)
            if not plan.ok:
                self._fault(plan.error)
                return
            if not plan.moves:
                self._say("no moves required; releasing R3")
                self.state = RELEASING
                return

            self._queue = list(plan.moves)
            self._say(f"swap plan: {len(self._queue)} move(s)")
            for m in self._queue:
                self._say(f"    {m}")
            self.state = SWAPPING

    # ── SWAPPING ──────────────────────────────────────────────────────

    def _tick_swapping(self, cmd):
        dock = self.io.dock_state()
        if not dock.present:
            self._fault("R3 left the bay mid-transfer")
            return

        if self._transfer is None:
            if not self._queue:
                self.state = RELEASING
                self._say(f"swap complete. R2: {self.r2.summary()}")
                self._say(f"                R3: {self.r3.summary()}")
                return
            move = self._queue.pop(0)
            if not self._validate(move):
                return
            self._transfer = Transfer(move, dock, self.io.now())
            self._say(f"begin {move}")

        status = self._transfer.tick(self.io, cmd)
        if status == FAILED:
            self._fault(self._transfer.error)
            return
        if status == DONE:
            move = self._transfer.move
            src_book = self.r2 if move.src.grid == G.R2 else self.r3
            dst_book = self.r2 if move.dst.grid == G.R2 else self.r3
            rec = src_book.take(move.src)
            dst_book.put(move.dst, rec)
            self._say(f"done  {move}  ({rec.cid})")
            self._transfer = None

    def _validate(self, move: Move) -> bool:
        src_book = self.r2 if move.src.grid == G.R2 else self.r3
        dst_book = self.r2 if move.dst.grid == G.R2 else self.r3

        if not src_book.occupied(move.src):
            self._fault(f"{move}: source is empty")
            return False
        if dst_book.occupied(move.dst):
            self._fault(f"{move}: destination already holds "
                        f"{dst_book.get(move.dst).cid}")
            return False

        if C.FIX_VERIFY_SLOT_STATE:
            # Trust, then verify. probe_slot returns None where the hardware
            # genuinely cannot see, and a disagreement is a real fault: it
            # means the book and the world have diverged, and continuing would
            # make it worse.
            probe_src = self.io.probe_slot(move.src)
            if probe_src is False:
                self._fault(f"{move}: sensor says source {move.src} is empty, "
                            f"book says it holds "
                            f"{src_book.get(move.src).cid}")
                return False
            probe_dst = self.io.probe_slot(move.dst)
            if probe_dst is True:
                self._fault(f"{move}: sensor says destination {move.dst} is "
                            f"occupied, book says it is free")
                return False
        return True

    # ── RELEASING ─────────────────────────────────────────────────────

    def _tick_releasing(self, cmd):
        cmd.move("lift", 0.0)
        if not self.io.lift_is_stowed():
            return
        # Park the gantry clear of the bay so R3 can drive out without
        # clipping the head.
        cmd.move("gx", C.GANTRY_X_MIN)
        if self.io.at("gx", C.GANTRY_X_MIN):
            self._say("gantry parked; R3 clear to depart")
            self._handled_dock = True
            self.state = STAGED if self.r2.slots_in_state(FULL) else IDLE
            self._dock_seen = True   # stay quiet until it actually leaves

    # ── reporting ─────────────────────────────────────────────────────

    def report(self):
        return {
            "state": self.state,
            "fault": self.fault_reason,
            "ticks": self.ticks,
            "r2": self.r2.summary(),
            "r3": self.r3.summary(),
            "queued_moves": len(self._queue),
        }
