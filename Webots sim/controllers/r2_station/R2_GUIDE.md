# R2 — Sorting station, built in isolation

`python3 test_station.py` → **53/53 passed**, in 0.1 s, with no Webots and no
hardware.

Nothing in `pharmabot/` or `fused_controller/` was touched.

---

## 1. What R2 is

Your spec, turned into a machine:

```
   R1 drops medicine
          |
          v
      [ funnel ]                     gantry rail  ----------------->
          |                                                   |
      [ conveyor ]  --------> [ 3x3 container grid ]      [ R3 bay ]
       2 axes + belt              deck at Y=0.300         2x2 grid
```

Six actuators, all real joints in the PROTO:

| device | type | range |
|---|---|---|
| `gantry_x_motor` | linear | −0.220 … +0.440 m |
| `gantry_z_motor` | linear | −0.130 … +0.130 m |
| `gantry_lift_motor` | linear | 0 … 0.530 m, extends **down** |
| `conveyor_x_motor` | linear | −0.230 … +0.020 m |
| `conveyor_z_motor` | linear | −0.110 … +0.110 m |
| `belt_motor` | rotational | velocity |

The joint chain is arranged so **each axis position *is* the station-local
coordinate of the head**. `gantry_x = -0.100` puts the head over the middle
column. There is no offset arithmetic anywhere in the controller, which removes
an entire family of bugs rather than making them easier to find.

---

## 2. Files

| file | job |
|---|---|
| `config.py` | every number, plus the `FIX_*` flags |
| `geometry.py` | slot ↔ coordinate mapping, and `reachability_report()` |
| `station_io.py` | `StationIO`, `SimStationIO`, `WebotsStationIO`, `PiStationIO` |
| `station_core.py` | `SlotBook`, `plan_swap()`, `Transfer`, `SortingStation` |
| `r2_station.py` | Webots entry point, ~150 lines of wiring |
| `gen_proto.py` | writes `protos/R2SortingStation.proto` from `config.py` |
| `test_station.py` | the 53 checks |

Plus `protos/R2SortingStation.proto` and `protos/MedicineContainer.proto`.

---

## 3. Run it

**Logic, right now, anywhere:**

```
cd controllers/r2_station
python3 test_station.py
```

**In Webots:** open `worlds/hospital_fast.wbt`. R2 is already placed in a new
pharmacy room and starts its own controller. Click the 3D view, then:

```
O   start an order  (three tablets fall through the funnel)
C   re-spawn the container set
R   clear a fault
P   print a status report
```

---

## 4. The three things worth reading the code for

### `plan_swap()` is a pure function

Given R2's grid and R3's grid, it returns a list of moves and nothing else — no
motion, no side effects. That makes the hardest logic in the station testable
with four lines and no machine, and it means an impossible visit is **refused
before the gantry moves at all**:

```
R3 is carrying 4 empty container(s) but R2 has only 2 free slot(s).
Refusing the visit rather than stranding containers.
```

Your empties-first rule is enforced there and asserted in the tests: every
unload is ordered before every load, because R3 arrives with a full 2×2 of
empties and otherwise there is nowhere to put anything.

### The simulator argues back

`SimStationIO` is not a stub that echoes commands. It tracks where every
container physically is and **records a violation** when the state machine asks
for something impossible:

- latching with nothing under the head
- releasing a container in mid-air
- sliding the gantry across the deck while the lift is down
- descending onto an occupied slot while already carrying something
- discharging medicine into a slot with no container in it

Most tests end with `assert io.violations == []`. That catches whole classes of
sequencing bug without anyone having to think of the specific case first — which
matters, because the specific case you did not think of is the one that happens.

### Two habits carried over from R3

**One actuator write per tick.** Every tick builds a complete `Command` for all
six actuators — defaulting to *hold position, belt off* — and writes it once at
the bottom of `tick()`. This is `FIX_ALWAYS_COMMAND_MOTORS` from Phase 2, in a
new body. On R3 the missing `else` meant wheels that would not stop; on a gantry
it means a head that keeps descending.

**Gate the action, not the state.** The travel interlock vetoes a horizontal
*move* while the lift is extended. It never blocks *retracting* the lift, because
retracting is the manoeuvre that resolves the situation. That is the lesson the
R3 safety layer had to learn across four attempts in Phase 2.

---

## 5. What the tests found while building it

**The lift was 15 mm too short.** `GANTRY_LIFT_MAX` was 0.480 m in the first
draft. `reachability_report()` printed all four R3 slots as `OUT OF RANGE`:
reaching R3's deck needs 0.495 m. In a hand-written world file that error is
invisible until you watch the gantry stop just above the robot and start
suspecting the controller.

**Two guards against a phantom container, and they cover different blind
spots.** My first test asserted the wrong one and failed. The station caught a
phantom in R2 via the *slot probe*, before any motion — earlier and better than
the latch-time check I had in mind. Which meant the latch-time guard was never
being exercised, so I added a second case: a phantom on **R3's** grid, where
`probe_slot()` returns `None` because the station has no sensor inside somebody
else's robot and is working from a message it was sent. That one is caught at
the head:

```
PASS  caught by the slot probe, before any motion
PASS  caught at the head, since R3's slots cannot be probed
```

A failing test that turns out to be wrong is still worth having — it was the
thing that showed one of the two guards was untested.

---

## 6. Decisions you should know I made

**Connectors, not a friction gripper.** A gripper in Webots at a 32 ms timestep
is a coin flip — small objects squirt out of the jaws, intermittently. A
`Connector` is declarative: `lock()` welds, `unlock()` frees. Deterministic, so
the tests are testing your logic rather than the contact solver's mood.

The honest cost: a real electromagnet or vacuum cup *does* fail to pick up.
`Transfer` therefore still verifies the latch engaged (`VERIFY_ON`) even though
in Webots it always will. Simulating a mechanism you do not have is fine.
Simulating away a failure mode you *will* have is not.

**The belt is cosmetic.** The roller spins; transport along it is handled
kinematically. Belt friction at 32 ms is not something to bet a demo on. Said
out loud in the PROTO rather than hidden.

**The rail is cantilevered.** Posts at both ends would plant a column exactly
where R3 has to drive in. Rear-supported only, cantilevered 0.70 m, leaves the
bay open on three sides so R3 can approach from any heading. For a 20 g payload
a 20×20 extrusion deflects under a millimetre, so this is not a cheat.

**Floor paint has no `boundingObject`.** The bay outline and R1's reserved
footprint are visual only. A kerb there would sit below R3's LiDAR at 0.08 m —
invisible to the occupancy grid, and it would wedge the robot with no
explanation.

---

## 7. Where R2 sits in the world

A pharmacy room was added to `hospital_fast.wbt`, at the 9 × 7 m patch of floor
nearest R3's spawn that is clear of every existing wall, bed, table and shelf.
I found it by parsing the world file rather than by eye.

```
room     x −10.0 … −1.0    z 2.5 … 9.5
door     east wall, 1.4 m wide, centred at z = 6.0
R2       (−8.5, 6.0) facing +X;  dock point at x = −8.14
R1       footprint reserved, x −9.9 … −8.8 (paint only)
```

R1's bay is generously sized and marked. When team8 delivers, moving R2 is one
`translation` edit — every gantry target is computed relative to the station.

The existing `SkidBot` node is now `DEF R3_DELIVERY`, so R2's dock detection can
find it. It still has no container grid; that is the next round.

---

## 8. What is NOT done

1. **`DeliveryBot.proto` does not exist yet.** R3 has no container grid, no
   docking fiducial, and its LiDAR at 0.08 m would be occluded by a payload. You
   chose a new PROTO rather than editing `SkidBot.proto`, so the Phase 1–3a
   timing baselines stay valid — that copy is the first job next round.
2. **R2 and R3 do not talk.** `DockState.slots` is what R3 *reports* it is
   carrying, and nothing populates it yet. This is where the message bus
   decision (ROS 2 topics vs. the existing socket layer) has to be made.
3. **Nobody has run this in Webots.** I cannot — same limitation as Phase 1.
   Everything is verified against `SimStationIO`. Please open the world and
   check that R2 appears intact, the gantry jogs, and the connector latches
   before trusting any of it.
4. **`probe_slot()` returns `None` in Webots.** The nine slot sensors are not
   wired; the station falls back to its own bookkeeping there. On the bench they
   are a BOM item (~₹40 each, IR pairs).
5. **The map-origin problem is still open.** `WebotsIO.get_pose()` anchors R3's
   grid to wherever it happened to start. With a fixed station at a fixed world
   coordinate, R1, R2 and R3 need a shared origin before any handoff works.
   Small change, touches the goal-setting path, worth doing deliberately.
