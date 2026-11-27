# Phase 2 — Flip the flags, drop the dependency

All Phase 1 files are updated in place. `fused_controller/` is still untouched.

Run `python3 test_headless.py` — you should see **30/30 passed**.

---

## 1. Results

| | before Phase 2 | after |
|---|---|---|
| mean tick (my box) | 30.4 ms | **10.2 ms** |
| mean tick (your box) | 38.8 ms | ~13 ms expected |
| est. Pi 4 control rate | 7.4 Hz | **~22 Hz** |
| RAM for the policy | 493 MB (PyTorch) | **61 MB** (NumPy) |
| policy file | 1.95 MB | **0.45 MB** |
| telemetry bandwidth | 48 Mbit/s | **2.7 Mbit/s** |
| telemetry blocking the control loop | yes | no |

Five of six flags are on. `FIX_RL_STATE_SCALING` stays off — it changes what the
network sees, and validating that needs Webots and the real policy, not `SimIO`.

---

## 2. What each fix did

### `FIX_SCALAR_CLIP` — 3× for two lines

```python
g[fr, fc] = np.clip(g[fr, fc] + L_FREE, L_MIN, L_MAX)     # ~4 µs
v = g[fr, fc] + L_FREE                                     # ~0.1 µs
g[fr, fc] = L_MIN if v < L_MIN else (L_MAX if v > L_MAX else v)
```

`np.clip` on a *scalar* pays NumPy's full dispatch cost. You call it ~22,000
times per step. **Worth internalising: NumPy is fast on arrays and slow on
scalars.** Any `np.something()` inside a per-element Python loop is a bug.

### `FIX_ALWAYS_COMMAND_MOTORS` — the one-line `else`

Every tick now ends in exactly one motor command. Previously `MODE == 'AUTO'`
with an empty path issued nothing and the wheels kept their last value.

### `FIX_ANGULAR_SIGN` — stop steering into obstacles

`body_to_wheels` now uses the standard convention. Obstacle on the left → robot
turns right.

### `FIX_SAFETY_DISTANCES` — this one needed a redesign, twice

**Attempt 1** (in the Phase 1 audit): treat unmeasurable front rays as
obstacles. The test rig showed the robot hard-stopping forever in an empty
corridor. `inf` means *both* "too close" and "too far" — it is unusable.

**Attempt 2**: raise the thresholds, keep `min()` over all 360 rays. Then I
checked the geometry:

```
chassis            0.25 m long × 0.18 m wide
with wheels        ~0.25 m wide
inscribed radius   0.125 m
LiDAR minRange     0.12 m      ← smaller than the robot's own radius
```

A 0.9 m doorway leaves ~0.30 m clearance per side. An omnidirectional 0.30 m
stop makes doorways impassable. **The threshold was wrong, but so was the
shape.** A differential robot only moves along its heading; a wall beside it is
not on the collision path.

**Attempt 3** (shipped): check a ±35° cone around the *direction of travel*.
Forward commands check ahead, reverse checks behind, spins check the full swept
circle.

**Then that deadlocked too.** Stopped robot → last command is zero → reads as
"spinning" → all-round check vetoes it → wheels stay at zero → reads as spinning
forever. Stuck next to a wall it drove past safely two ticks earlier.

**Attempt 4** (`SafetyGate`): gate the command being *proposed*, not the state.
A blocked direction vetoes only commands in that direction, so turning away from
a wall you cannot drive into stays legal — which is the whole point, since that
is the manoeuvre that frees you.

> **Gate the action, not the state.** A safety layer that removes your escape
> route is not a safety layer.

Four attempts, three caught by tests in seconds rather than by a robot hitting a
wall. Regression tests for all of them are in `test_headless.py` §3c.

### NumPy policy — 430 MB gone

`export_policy.py` converts `skidbot_best.pth` → `skidbot_policy.npz`. Already
run on your checkpoint: **119,816 params, max |ΔQ| = 3.8e-05, 0/2000 action
mismatches.** Identical decisions, no PyTorch.

The export script *verifies before it writes*. A hand-written forward pass that
silently disagrees with the framework is a nasty bug — LayerNorm normalising
over the wrong axis is the classic one — and you would only notice as "the robot
drives a bit oddly".

Re-run it whenever you retrain:

```
python3 export_policy.py ../fused_controller/skidbot_best.pth skidbot_policy.npz
```

### Telemetry — off the control loop

`SEND_IV` 0.2 s → 1.0 s, zlib level 1 (3.5× on a 3-valued grid), and a **1-deep
drop-oldest queue** with the blocking `sendall` on its own thread. 48 → 2.7
Mbit/s, and a Wi-Fi stall can no longer stall the robot.

Use `pharmabot/visualizer.py` (updated to decompress). Your original still works
with the original controller.

---

## 3. Where the time actually goes now

Profiled over a full run:

```
427 ticks   8.73 s total
  update_from_scan   7.63 s   87%     ← 4.18 M list appends
    bresenham        2.84 s
  get_scan           0.91 s   10%     (SimIO only — not real)
  everything else    0.2  s    2%
```

The safety gate, the policy, the planner and the state machine are **collectively
2% of the loop**. Phase 3's windowed vectorised mapping targets that 87%.

This is why you profile before optimising. Reasonable-sounding targets — "the
neural network", "A\*" — are not where the time is.

---

## 4. Run it on the actual Pi 4 — you already can

`test_headless.py` needs **no motors, no LiDAR, no chassis**. Just the Pi, an SD
card and power:

```bash
sudo apt install python3-numpy
python3 test_headless.py
```

That replaces every "estimated Pi 4" number in these documents — including my
×3.5 multiplier, which is an educated guess — with a measurement from your
actual silicon. Do this before Phase 3, and while you are there:

```bash
vcgencmd measure_temp        # thermal state
vcgencmd get_throttled       # 0x0 = healthy; anything else = undervoltage/throttling
```

A Pi 4 under sustained load without a heatsink throttles, and your control rate
drops with no warning. Better to find that out on a desk than in a corridor.

---

## 5. What is still broken

- **`FIX_RL_STATE_SCALING` is off.** `d1` and `d2` are still pinned at 1.0 — the
  policy is queried outside its training distribution on every step. Needs
  Webots validation.
- **The checkpoint is under-trained** — episode 660, ε = 0.365. The policy was
  still 37% random when saved. The loader now warns about this at startup.
- **The blind spot is unfixed and unfixable in software.** Nothing can be seen
  inside 0.12 m, which is *larger than the robot's own inscribed radius*. Needs
  a bumper. **BOM item.**
- **Odometry is still Supervisor ground truth.** Phase 3.
- **A\* still blocks the control loop.** Phase 3.
