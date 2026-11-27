# Phase 3a — Vectorised mapping

`python3 test_headless.py` → **33/33 passed.**

---

## 1. Where we are

| | mean tick (my box) | est. Pi 4 rate |
|---|---|---|
| Original `fused_controller` | 30.4 ms | 7.4 Hz *(measured 38.8 ms on yours)* |
| After Phase 2 | 10.2 ms | ~22 Hz |
| **After Phase 3a** | **3.2 ms** | **~85 Hz** |

Against a 31 Hz control budget, with headroom for the planner. The mapping loop
that was 87% of the tick is now roughly 40% of a much smaller tick.

Standalone, mapper against mapper on the same data: **9.0 ms → 2.1 ms (4.3×)**.
Against the *original* (`np.clip`, 12 m rays): **~30×**.

---

## 2. How the vectorised mapper works

Three ideas, in order of how much they matter.

**Sample, don't walk.** Instead of Bresenham per ray, evaluate all 360 rays at
fixed distances simultaneously — one `(n_rays, n_steps)` array. One NumPy
expression replaces ~100,000 interpreter iterations.

**Dedupe consecutive cells.** Half-cell sampling puts ~2 samples in each cell,
which would apply `L_FREE` twice. A ray is a straight line, so samples inside one
cell are always *consecutive* — comparing each sample's cell index with the
previous one removes duplicates exactly, vectorised.

**Work in a window.** The robot sees 6 m, so only a 242×242 window can change.
Touching that instead of the full 1200×1000 grid is ~20× less memory traffic —
and `np.clip` then runs **once, on an array**, which is what it's actually for.

Two deliberate asymmetries, both safety-motivated:

- **Hits accumulate per ray; walls latch.** 20 beams on a wall give +17 log-odds,
  saturating immediately. An occupancy grid used for collision avoidance should
  fail toward "there is something there".
- **The free trace stops one cell short of the return.** Near the return there is
  genuine uncertainty from beam width and range noise, so "definitely free" is
  not a claim worth making there.

---

## 3. The part worth actually reading

I spent four rounds "fixing" a mapper that was already correct.

The equivalence test disagreed with the reference on one goal out of four — and
in the dangerous direction: the new map found a 127-cell path where the old one
said *no path*. So I went looking, and each round I found a plausible cause:

1. **Coordinate bias** — building cell indices from the robot's cell plus an
   integer offset drops the fractional part of the robot's position within its
   own cell. Real bug, worth fixing, *didn't fix the disagreement.*
2. **Free-evidence accounting** — I changed free space from per-ray to per-scan
   because per-ray has a genuine range bias (a cell 0.5 m away is crossed by ~30×
   more beams than one at 5 m, so it gains confidence 30× faster for no physical
   reason). Better model. *Didn't fix it.*
3. **Occupancy latching** — reverted hits to per-ray so walls saturate. Correct
   and worth keeping. *Didn't fix it.*
4. **Guard band** — stop the free trace one cell short. Standard practice, kept.
   *Didn't fix it.*

Then I finally looked at the test.

My synthetic scans held the walls at a **fixed distance from the robot while the
pose moved**. That is not a world; it is a smear. The accumulated map's cells sat
right on `L_THRESH` and flipped on noise. There was never a real disagreement to
find.

Rebuilt on `SimIO`'s actual raycast against an actual world, feeding both mappers
identical `(pose, scan)` pairs:

```
occupied-cell IoU              96.2%   (naive 230, vec 239)
planner decisions              4/4 identical
```

> **When a test disagrees with you, check the test before you change the code.**

Three of those four "fixes" were genuine improvements and I kept them, so the
detour wasn't wasted. But I changed four things while hunting one symptom —
which is the exact mistake Phase 1 was written to prevent, committed by the
person who wrote Phase 1. Being able to state the principle is not the same as
following it under pressure.

---

## 4. Equivalence: what to test and what not to

Cell-by-cell equality is the **wrong** test here. Sampling and Bresenham are
different rasterisations and will never match exactly — Bresenham's zero-width
lines leave gaps between beams at range (5.2 cm apart at 3 m, wider than a 5 cm
cell) that sampling legitimately fills.

The map exists to be planned on. So the test asserts **the planner reaches the
same decision on both maps** — same reachability, path lengths within 5%. That
is the property that actually has to hold.

Picking the right equivalence relation is most of the work in validating an
optimisation. "Bit-identical" is usually too strong and will send you chasing
noise; "it still runs" is too weak.

---

## 5. Flags

```python
FIX_VECTORISED_MAPPING = True    # on
MAP_MAX_RAY_FAST       = 6.0     # was 12.0
MAP_FREE_PER_SCAN      = False   # off — the tuning change, kept separate
```

`MAP_MAX_RAY_FAST = 6.0` is not only cheaper, it is **better**: a 12 m ray
projects your accumulated odometry error 12 m from the robot, exactly where you
least want it. Near cells get re-observed constantly as you drive; distant ones
are written once, wrongly, and stay.

`MAP_FREE_PER_SCAN` is the principled model (removes the range bias, and makes
the map independent of ray count — so swapping a 360-point LiDAR for a 456-point
LD06 no longer silently retunes it). It is off because it is a *behaviour*
change, not a speed change, and needs `L_OCC`/`L_FREE` retuned with the planner
test watching. Turn it on deliberately, on its own.

---

## 6. Still to do in Phase 3b

1. **Encoder + IMU odometry** — the biggest remaining sim-to-real gap. Needs
   `InertialUnit` + `Gyro` added to `SkidBot.proto`.
2. **Async bounded A\*** — still blocks the control loop; an unreachable goal
   still means ~67 s of frozen control on a Pi.
3. **Coarse planning grid + cached inflation.**
4. **Sensor realism in `SimIO` and the world** — 5.5 Hz scans not 31 Hz, range
   noise, dropouts, wheel slip. Until this lands, the simulation is easier than
   reality and will tell you you're finished when you aren't.

Item 4 should arguably come first, because 1 and 2 both need to be validated
against a *realistic* sensor to mean anything.
