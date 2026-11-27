#!/usr/bin/env python3
"""
test_station.py -- run the whole R2 station with no Webots and no hardware.
============================================================================

    python3 test_station.py

Needs nothing but the standard library. Takes a couple of seconds.

The same two kinds of test as the pharmabot rig:

  ASSERTIONS          must always hold. A failure means something broke.
  CHARACTERISATION    lock in behaviour we know is wrong, so that flipping the
                      matching FIX_ flag visibly flips the test.

And one thing the pharmabot rig did not have: the simulator itself objects.
`SimStationIO.violations` collects every physically impossible thing the state
machine asked for -- latching air, releasing a container in mid-flight, sliding
the gantry across the deck while lowered. Most tests end by asserting that list
is empty, which catches whole classes of sequencing bug without anyone having
to think of the specific case.
"""

import sys
import time

sys.path.insert(0, ".")

import config as C            # noqa: E402
import geometry as G          # noqa: E402
import station_core as SC     # noqa: E402
from station_io import SimStationIO   # noqa: E402

PASS = FAIL = 0
_t0 = time.time()


def check(cond, label, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {label}" + (f"  [{detail}]" if detail else ""))
    else:
        FAIL += 1
        print(f"  FAIL  {label}" + (f"  [{detail}]" if detail else ""))


def section(title):
    print(f"\n{title}")


def r2(r, c): return G.Slot(G.R2, r, c)
def r3(r, c): return G.Slot(G.R3, r, c)


def build(r2_contents=None, r3_contents=None, quiet=True, verbose=False):
    """
    Create a station and a matching simulator.

    Both are seeded from the SAME dict, which is the point: if the state
    machine's book and the simulated world start out agreeing, any later
    disagreement was caused by the code under test.
    """
    r2_contents = r2_contents or {}
    r3_contents = r3_contents or {}

    containers, seed = {}, {}
    for slot, (cid, items) in {**r2_contents, **r3_contents}.items():
        containers[cid] = slot
        seed[cid] = items

    io = SimStationIO(containers=containers, seed_items=seed, quiet=quiet)
    st = SC.SortingStation(io, verbose=verbose)
    for slot, (cid, items) in r2_contents.items():
        st.load_container(slot, cid, items)
    return io, st


def run(st, io, seconds, until=None):
    steps = int(seconds / C.CONTROL_PERIOD)
    for _ in range(steps):
        st.tick()
        if until and until(st, io):
            return True
    return False


# ═══════════════════════════════════════════════════════════════════════
print("=" * 70)
print("R2 SORTING STATION -- headless checks")
print("=" * 70)

# ─────────────────────────────────────────────────────────────────────
section("1. Geometry: can the machine actually reach its own grids?")

bad, report = G.reachability_report()
check(bad == 0, "every slot is inside the gantry envelope",
      f"{bad} out of range")
if bad:
    print(report)

_, r2sz = G.slot_xz(r2(2, 2))
check(G.conveyor_reaches(*G.slot_xz(r2(0, 0))) and
      G.conveyor_reaches(*G.slot_xz(r2(2, 2))),
      "conveyor spans the full R2 grid")

check(abs(G.lift_for_y(C.GANTRY_RAIL_Y)) < 1e-9,
      "lift extension is zero at rail height (sign convention)")
check(G.lift_for_slot(r3(0, 0)) > G.lift_for_slot(r2(0, 0)),
      "reaching R3's low deck extends the lift further than R2's",
      f"R3 {G.lift_for_slot(r3(0,0)):.3f} m vs R2 {G.lift_for_slot(r2(0,0)):.3f} m")

# ─────────────────────────────────────────────────────────────────────
section("2. plan_swap() -- pure logic, no machine involved")

# 2a. The normal visit: R3 turns up with four empties, R2 has three full.
b2 = SC.SlotBook(G.R2)
for i, s in enumerate([r2(0, 0), r2(0, 1), r2(0, 2)]):
    b2.put(s, SC.Record(f"f{i}", 1))
b3 = SC.SlotBook(G.R3)
for i, s in enumerate([r3(0, 0), r3(0, 1), r3(1, 0), r3(1, 1)]):
    b3.put(s, SC.Record(f"e{i}", 0))

plan = SC.plan_swap(b2, b3)
check(plan.ok, "a normal visit plans without error")
check(len(plan.moves) == 7, "four empties out, three full in",
      f"{len(plan.moves)} moves")

unload_idx = [i for i, m in enumerate(plan.moves) if m.why == "unload empty"]
load_idx = [i for i, m in enumerate(plan.moves) if m.why == "load full"]
check(max(unload_idx) < min(load_idx),
      "EVERY empty is cleared before ANY full container is loaded",
      f"unloads at {unload_idx}, loads at {load_idx}")

check(all(m.src.grid == G.R3 and m.dst.grid == G.R2
          for m in plan.moves if m.why == "unload empty"),
      "unload moves go R3 -> R2")
check(all(m.src.grid == G.R2 and m.dst.grid == G.R3
          for m in plan.moves if m.why == "load full"),
      "load moves go R2 -> R3")

dsts = [m.dst for m in plan.moves]
check(len(dsts) == len(set(dsts)), "no two moves target the same slot")

# 2b. Capacity: R3 brings four empties, R2 has only two free slots.
b2full = SC.SlotBook(G.R2)
for i, s in enumerate(b2full.slots()[:7]):
    b2full.put(s, SC.Record(f"x{i}", 1))
plan2 = SC.plan_swap(b2full, b3)
check(not plan2.ok, "refuses a visit it cannot physically absorb")
check("4 empty" in (plan2.error or "") and "2 free" in (plan2.error or ""),
      "and the error says exactly why", plan2.error)

# 2c. Partial load is reported, not silently truncated.
b2many = SC.SlotBook(G.R2)
for i, s in enumerate(b2many.slots()[:6]):
    b2many.put(s, SC.Record(f"g{i}", 1))
b3empty = SC.SlotBook(G.R3)
b3empty.put(r3(0, 0), SC.Record("e0", 0))
plan3 = SC.plan_swap(b2many, b3empty)
check(plan3.ok, "partial load is allowed")
check(any("stay at R2" in n for n in plan3.notes),
      "and the containers left behind are announced", "; ".join(plan3.notes))

# 2d. Nothing to do.
plan4 = SC.plan_swap(SC.SlotBook(G.R2), SC.SlotBook(G.R3))
check(plan4.ok and not plan4.moves, "an empty visit plans zero moves")

# ─────────────────────────────────────────────────────────────────────
section("3. One transfer, end to end")

io, st = build(r2_contents={r2(0, 0): ("c1", 1)})
st.state = SC.SWAPPING
st._queue = [SC.Move(r2(0, 0), r2(2, 2), "test move")]
io.dock_robot(dx=0.0, dz=0.0)

done = run(st, io, 30.0, until=lambda s, i: s.state == SC.RELEASING)
check(done, "the transfer completed", f"state={st.state}")
check(io.container_at(r2(2, 2)) == "c1",
      "the simulated container really moved", str(io.snapshot()))
check(io.container_at(r2(0, 0)) is None, "and left its old slot")
check(st.r2.find("c1") == r2(2, 2), "the book agrees with the world")
check(not io.violations, "no physically impossible operations",
      "; ".join(io.violations))
check(not io.is_latched(), "the head let go at the end")

# ─────────────────────────────────────────────────────────────────────
section("4. Travel interlock  [CHARACTERISATION]")

# With the interlock ON, the gantry cannot slide while lowered.
io, st = build(r2_contents={r2(0, 0): ("c1", 1)})
st.state = SC.SWAPPING
st._queue = [SC.Move(r2(0, 0), r2(2, 2), "test move")]
io.dock_robot()
run(st, io, 30.0, until=lambda s, i: s.state == SC.RELEASING)
check(not any("horizontal gantry move" in v for v in io.violations),
      "FIX on: never travels with the lift extended")

# With it OFF, drive the head down and then command a slide directly, which is
# what a naive sequencer does.
C.FIX_GANTRY_TRAVEL_INTERLOCK = False
io2, st2 = build(r2_contents={r2(0, 0): ("c1", 1)})
cmd = SC.Command(io2)
cmd.move("lift", G.lift_for_slot(r2(0, 0)))
cmd.apply(io2)
for _ in range(200):
    io2.step()
cmd = SC.Command(io2)
cmd.move("gx", 0.1)
cmd.apply(io2)
io2.step()
check(any("horizontal gantry move" in v for v in io2.violations),
      "FIX off: BUG present -- the head drags across the deck",
      f"{len(io2.violations)} violation(s)")
C.FIX_GANTRY_TRAVEL_INTERLOCK = True

# ─────────────────────────────────────────────────────────────────────
section("5. Refusing to latch nothing -- two independent guards")

# A "phantom" is a container the book believes in and the world does not: an
# operator lifted it out by hand, or a previous transfer silently failed. There
# are two guards against it, and they cover different blind spots.
#
# GUARD 1 -- the slot probe, before the gantry moves. Only works where sensors
# exist, which in this design is R2's own grid.
io, st = build(r2_contents={r2(0, 0): ("c1", 1)})
st.load_container(r2(1, 1), "ghost", 1)      # book only -- not in the sim
st.state = SC.SWAPPING
st._queue = [SC.Move(r2(1, 1), r2(2, 2), "phantom")]
x0 = io.axis("gx")
io.dock_robot()
run(st, io, 30.0, until=lambda s, i: s.state == SC.FAULT)
check(st.state == SC.FAULT, "a phantom in R2 faults the station",
      f"state={st.state}")
check("sensor says source" in (st.fault_reason or ""),
      "caught by the slot probe, before any motion", st.fault_reason)
check(abs(io.axis("gx") - x0) < 1e-6, "the gantry never left its park")

# GUARD 2 -- head presence, at the moment of latching. This is the one that
# matters for R3's grid, where probe_slot() returns None because the station
# has no sensor inside somebody else's robot and is working from a message.
io, st = build(r2_contents={r2(0, 0): ("f1", 1)})
st.state = SC.STAGED
io.dock_robot(slots={(0, 0): "ghost"})       # R3 claims a container it lacks
run(st, io, 60.0, until=lambda s, i: s.state == SC.FAULT)
check(st.state == SC.FAULT, "a phantom on R3 also faults",
      f"state={st.state}")
check("nothing detected under the head" in (st.fault_reason or ""),
      "caught at the head, since R3's slots cannot be probed",
      st.fault_reason)
check(not io.violations, "and it never actually latched air",
      "; ".join(io.violations))

# ─────────────────────────────────────────────────────────────────────
section("6. Sorting: funnel -> conveyor -> containers")

io, st = build(r2_contents={r2(0, 0): ("c1", 0),
                            r2(0, 1): ("c2", 0),
                            r2(0, 2): ("c3", 0)})
for i in range(3):
    io.schedule_item(0.5 + i * 4.0, f"med{i}")
st.start_order(["med0", "med1", "med2"])

reached = run(st, io, 60.0, until=lambda s, i: s.state == SC.STAGED)
check(reached, "the order reached STAGED", f"state={st.state}")
counts = {r.cid: r.items for r in
          [st.r2.get(s) for s in st.r2.occupied_slots()]}
check(sorted(counts.values()) == [1, 1, 1],
      "each container received exactly one item", str(counts))
check(all(st.r2.get(s).state == SC.FULL for s in st.r2.occupied_slots()),
      "and all three are marked full")
sim_counts = {cid: v[2] for cid, v in io.snapshot().items()}
check(counts == sim_counts, "the book matches the simulated world",
      f"book={counts} world={sim_counts}")
check(not io.violations, "nothing was discharged onto the floor",
      "; ".join(io.violations))

# ─────────────────────────────────────────────────────────────────────
section("7. Full visit: three full staged, R3 arrives with four empties")

io, st = build(r2_contents={r2(0, 0): ("f1", 1),
                            r2(0, 1): ("f2", 1),
                            r2(0, 2): ("f3", 1)},
               r3_contents={r3(0, 0): ("e1", 0), r3(0, 1): ("e2", 0),
                            r3(1, 0): ("e3", 0), r3(1, 1): ("e4", 0)})
st.state = SC.STAGED
io.dock_robot(slots={(0, 0): "e1", (0, 1): "e2", (1, 0): "e3", (1, 1): "e4"})

t_start = time.time()
finished = run(st, io, 400.0,
               until=lambda s, i: s.state in (SC.STAGED, SC.IDLE)
               and not s._queue and s.ticks > 50)
wall = time.time() - t_start

on_r3 = {io.container_at(s) for s in G.all_slots(G.R3)} - {None}
on_r2 = {io.container_at(s) for s in G.all_slots(G.R2)} - {None}
check(on_r3 == {"f1", "f2", "f3"},
      "R3 leaves carrying exactly the three full containers", str(sorted(on_r3)))
check(on_r2 == {"e1", "e2", "e3", "e4"},
      "R2 keeps all four empties", str(sorted(on_r2)))
check(st.state != SC.FAULT, "no fault during the visit", str(st.fault_reason))
check(not io.violations, "no impossible operations across the whole visit",
      "; ".join(io.violations[:3]))
check(io.held() is None, "the gantry is not still holding anything")
check(io.axis("lift") <= C.LIFT_TRAVEL_SAFE + C.AXIS_TOL,
      "and it parked with the lift stowed", f"lift={io.axis('lift'):.3f} m")

sim_time = io.now()
print(f"      seven transfers took {sim_time:.1f} s of simulated time "
      f"({wall*1000:.0f} ms of real time)")

# ─────────────────────────────────────────────────────────────────────
section("8. A visit R2 cannot absorb is refused before anything moves")

io, st = build(r2_contents={s: (f"x{i}", 1)
                            for i, s in enumerate(G.all_slots(G.R2)[:8])},
               r3_contents={r3(0, 0): ("e1", 0), r3(0, 1): ("e2", 0)})
st.state = SC.STAGED
x0, z0 = io.axis("gx"), io.axis("gz")
io.dock_robot(slots={(0, 0): "e1", (0, 1): "e2"})
run(st, io, 5.0, until=lambda s, i: s.state == SC.FAULT)
check(st.state == SC.FAULT, "the station faults", f"state={st.state}")
check(abs(io.axis("gx") - x0) < 1e-6 and abs(io.axis("gz") - z0) < 1e-6,
      "and the gantry never moved")
check(not io.violations, "no violations")

# ─────────────────────────────────────────────────────────────────────
section("9. A fault latches; it does not quietly clear")

before = st.state
run(st, io, 10.0)
check(st.state == SC.FAULT == before, "still faulted ten seconds later")
st.reset_fault()
check(st.state == SC.IDLE, "and clears only when told to")

# ─────────────────────────────────────────────────────────────────────
section("10. One actuator command per tick  [CHARACTERISATION]")


class CountingIO(SimStationIO):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.writes = 0
        self.belt_writes = 0

    def command_axis(self, name, target):
        self.writes += 1
        super().command_axis(name, target)

    def set_belt(self, speed):
        self.belt_writes += 1
        super().set_belt(speed)


io = CountingIO(quiet=True)
st = SC.SortingStation(io, verbose=False)
for _ in range(10):
    st.tick()
check(io.writes == 50, "FIX on: all five axes commanded every tick",
      f"{io.writes} writes over 10 ticks")
check(io.belt_writes == 10, "and the belt too", f"{io.belt_writes}")

C.FIX_ALWAYS_COMMAND_ACTUATORS = False
io = CountingIO(quiet=True)
st = SC.SortingStation(io, verbose=False)
for _ in range(10):
    st.tick()
check(io.writes == 0,
      "FIX off: BUG present -- idle ticks command nothing at all",
      f"{io.writes} writes")
C.FIX_ALWAYS_COMMAND_ACTUATORS = True

# ─────────────────────────────────────────────────────────────────────
section("11. Docking tolerance")

io, st = build(r2_contents={r2(0, 0): ("f1", 1)},
               r3_contents={r3(0, 0): ("e1", 0)})
st.state = SC.STAGED
io.dock_robot(dx=0.20, dz=0.0, slots={(0, 0): "e1"})   # 20 cm short
run(st, io, 2.0)
check(st.state == SC.STAGED, "a badly parked R3 does not start a swap",
      f"state={st.state}")
check(not io.violations, "and nothing moved")

# A small offset IS handled, by shifting the gantry targets.
io, st = build(r2_contents={r2(0, 0): ("f1", 1)},
               r3_contents={r3(0, 0): ("e1", 0)})
st.state = SC.STAGED
io.dock_robot(dx=0.012, dz=-0.009, yaw_error=0.05, slots={(0, 0): "e1"})
run(st, io, 200.0, until=lambda s, i: s.state in (SC.IDLE, SC.STAGED)
    and not s._queue and s.ticks > 50)
check(io.container_at(r3(0, 0)) == "f1",
      "a slightly misparked R3 is still served correctly",
      str(io.snapshot()))
check(not io.violations, "with no violations", "; ".join(io.violations[:2]))

# ─────────────────────────────────────────────────────────────────────
section("11b. Docking heading convention")

# R3 parks NOSE-IN: its own +X points back along the station's -X, so its frame
# is rotated by pi relative to the station. Measuring that against zero -- which
# the first version did -- makes every correct arrival look 180 degrees wrong,
# and R2 refuses to dock forever. The real world file caught this, not the tests.
from station_io import DockState   # noqa: E402

good = DockState(True, 0.0, 0.0, C.R3_DOCK_YAW)
check(good.well_aligned(), "a correctly parked nose-in robot is accepted",
      f"dyaw={good.dyaw:+.3f} yaw_err={good.yaw_error:+.3f}")

backwards = DockState(True, 0.0, 0.0, 0.0)
check(not backwards.well_aligned(),
      "a robot facing the wrong way is rejected",
      f"yaw_err={backwards.yaw_error:+.3f}")

# And the consequence that is easy to miss: a 2x2 grid turned through 180
# degrees maps (0,0) onto (1,1). If the station ignored the convention it would
# reach for the diagonally opposite container -- confidently, and silently.
nose_in_00 = G.slot_xz(r3(0, 0), dock_dyaw=C.R3_DOCK_YAW)
nominal_11 = G.slot_xz(r3(1, 1), dock_dyaw=0.0)
check(abs(nose_in_00[0] - nominal_11[0]) < 1e-9 and
      abs(nose_in_00[1] - nominal_11[1]) < 1e-9,
      "nose-in puts slot [0,0] where [1,1] would be -- the diagonal swap",
      f"{nose_in_00} vs {nominal_11}")

# Yaw sign: rotating the grid the wrong way does not cancel a park error, it
# doubles it. Pin the direction with an explicit expected value.
rot = G.slot_xz(r3(1, 1), dock_dyaw=0.10)
check(rot[0] > 0.0375 + C.R3_DOCK_CX - 1e-9 and rot[1] < 0.0375,
      "a +yaw rotation moves +Z toward +X (NUE right-hand rule)",
      f"x={rot[0]-C.R3_DOCK_CX:+.4f} z={rot[1]:+.4f}")

section("11c. The console does not scream")

# The first Webots run printed "R3 docked" and "out of tolerance" on alternating
# ticks -- two lines at 31 Hz -- because rejecting the pose cleared the
# "already announced" flag. Log noise is not cosmetic: it buries the one line
# that matters.
io, st = build(r2_contents={r2(0, 0): ("f1", 1)},
               r3_contents={r3(0, 0): ("e1", 0)})
st.state = SC.STAGED
io.dock_robot(yaw_error=0.6, slots={(0, 0): "e1"})    # badly crooked, stays so
run(st, io, 20.0)
docked_lines = sum("R3 docked" in e for e in st.events)
settle_lines = sum("waiting for R3 to settle" in e for e in st.events)
check(docked_lines == 1, "arrival is announced exactly once",
      f"{docked_lines} lines over {st.ticks} ticks")
check(settle_lines == 1, "and the tolerance complaint exactly once",
      f"{settle_lines} lines over {st.ticks} ticks")

# It must still recover when the robot straightens up.
io.dock_robot(yaw_error=0.0, slots={(0, 0): "e1"})
run(st, io, 200.0, until=lambda s, i: s.state in (SC.IDLE, SC.STAGED)
    and not s._queue and s.ticks > 700)
check(io.container_at(r3(0, 0)) == "f1",
      "and serves the robot once it settles", str(io.snapshot()))
check(not io.violations, "with no violations", "; ".join(io.violations[:2]))

section("12. Loop cost")

io, st = build(r2_contents={r2(0, 0): ("f1", 1)},
               r3_contents={r3(0, 0): ("e1", 0)})
st.state = SC.STAGED
io.dock_robot(slots={(0, 0): "e1"})
t0 = time.perf_counter()
n = 0
for _ in range(4000):
    st.tick()
    n += 1
    if st.state in (SC.IDLE, SC.STAGED) and not st._queue and n > 100:
        break
elapsed = time.perf_counter() - t0
mean_ms = elapsed / n * 1000.0
print(f"      ticks={n}  mean={mean_ms:.3f} ms  budget={C.CONTROL_PERIOD*1000:.0f} ms")
print(f"      Estimated Pi 4 tick: {mean_ms*3.5:.2f} ms "
      f"({1000/(mean_ms*3.5):.0f} Hz)")
check(mean_ms < C.CONTROL_PERIOD * 1000 / 4,
      "control loop has ample headroom", f"{mean_ms:.3f} ms")

# ═══════════════════════════════════════════════════════════════════════
print("\n" + "=" * 70)
print(f"{PASS}/{PASS+FAIL} checks passed" +
      (f"   ({FAIL} FAILED)" if FAIL else ""))
print(f"took {time.time()-_t0:.1f} s")
print("=" * 70)
sys.exit(1 if FAIL else 0)
