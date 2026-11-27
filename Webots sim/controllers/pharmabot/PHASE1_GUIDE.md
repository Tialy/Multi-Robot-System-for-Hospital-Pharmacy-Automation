# Phase 1 — Hardware Abstraction Layer

Your original `fused_controller.py` still exists and still works. Nothing was
deleted. This is a **new, parallel controller** in `controllers/pharmabot/`.

---

## 1. What actually changed, and why

One 917-line file became seven small ones. That is not tidying for its own sake —
each split has a specific job.

| File | What it owns | Why it is separate |
|---|---|---|
| `config.py` | every constant + the `FIX_*` flags | Sim and real hardware need different *numbers* for the *same* logic |
| `robot_io.py` | `RobotIO`, `WebotsIO`, `SimIO`, `PiIO` | **The whole point.** Isolates every platform-specific call |
| `nav_core.py` | grid, planner, avoidance, state machine | Imports no Webots, no torch, no GPIO — runs anywhere |
| `policy.py` | RL state vector + network | So the Pi can swap PyTorch for NumPy in one line |
| `telemetry.py` | visualiser sockets | So tests can use `NullTelemetry` and touch no network |
| `pharmabot.py` | wiring only (~70 lines) | The Webots entry point |
| `test_headless.py` | the test rig | Runs the whole stack with no Webots and no robot |

The central idea: `nav_core.py` never learns which platform it is on. It is
handed a `RobotIO` and calls six methods:

```
get_pose()   get_scan()   set_wheel_velocities()   step()   now()   get_command()
```

Porting to the Pi later is **one line** in `pharmabot.py`:

```python
io = WebotsIO(...)     # today
io = PiIO(...)         # Phase 3
```

Without this, you would maintain two diverging 1000-line files and fix every bug
twice.

---

## 2. Run it

**In Webots.** Open `worlds/hospital.wbt`, click the `SkidBot` node, and change
its `controller` field from `fused_controller` to `pharmabot`. Controls are
unchanged: WASD, `P` for AUTO, `R` replan, `Q` save+quit. It finds
`skidbot_best.pth` in the old folder automatically — no need to copy it.

**Without Webots, right now**, from inside `controllers/pharmabot/`:

```
python3 test_headless.py
```

Takes about 15 seconds and needs only NumPy.

---

## 3. The most valuable thing here is `SimIO`

`SimIO` is a ~100-line fake robot: differential-drive integration plus a grid
raycast. It only became possible *because* the interface exists — `Navigator`
cannot tell it apart from `WebotsIO`.

What that buys you:

- **Refactor safely.** Run the tests before and after a change.
- **Reproduce bugs on demand** instead of driving around hoping.
- **Measure the control loop** — the whole reason we are here.
- **Test failure paths** (A\* fails, robot stuck) that are painful to stage in a
  real simulator.
- **Work on the report on a train** with no Webots installed.

Current output on a desktop:

```
18/18 checks passed
timing: ticks=427  mean=30.37 ms  p95=36.46 ms  max=119.22 ms  budget=32 ms
Estimated Pi 4 control rate: 9.4 Hz  (budget is 31 Hz)
```

That last line is the whole project in one number.

---

## 4. Characterisation tests — the habit worth stealing

`test_headless.py` has two kinds of test.

**Assertions** must always be true. If one fails, you broke something.

**Characterisation tests** lock in behaviour we *know is wrong*:

```
PASS  BUG present: legacy kinematics steer INTO the left obstacle
PASS  BUG present: 18 cm obstacle does not trip the 6 cm hard stop
PASS  BUG present: no command issued, wheels keep spinning
```

They pass **because the bug is there**. When you flip the matching `FIX_*` flag
in Phase 2, the test flips with it.

Why bother? Because "I fixed it" and "I proved I changed the thing I meant to
change" are different claims. Characterisation tests turn the second into
something you can run. Reproduce the bug on demand first; only then fix it.

This is also free material for your report — you can state exactly what was
wrong and show the test that demonstrates it.

---

## 5. Phase 1 fixed nothing on purpose

Every `FIX_*` flag in `config.py` is `False`. The refactored controller behaves
**identically to the original, bugs included**.

If you reorganise *and* fix at the same time and the robot misbehaves, you cannot
tell which change caused it. Change one variable at a time. Phase 2 flips these
flags one by one and you watch the effect of each.

Verified — every flag individually and all together, 18/18 each time:

| Flag on | mean tick | est. Pi 4 rate | reaches goal |
|---|---|---|---|
| none (baseline) | 32.5 ms | 8.8 Hz | yes |
| `FIX_SCALAR_CLIP` | **6.5 ms** | **44 Hz** | yes |
| `FIX_ALWAYS_COMMAND_MOTORS` | 32.5 ms | 8.8 Hz | yes |
| `FIX_ANGULAR_SIGN` | 32.1 ms | 8.9 Hz | yes |
| `FIX_SAFETY_DISTANCES` | 32.9 ms | 8.7 Hz | yes |
| all | 6.6 ms | 43 Hz | yes |

`FIX_SCALAR_CLIP` — replacing `np.clip()` on a scalar with a plain `if/else` —
is a **5× end-to-end speedup from a two-line change**. `np.clip` on a single
number pays NumPy's whole dispatch cost (~4 µs) and we call it ~22,000 times per
step.

---

## 6. New bug found while writing this

Defining the interface forced one question the original never answered: **which
way is positive rotation?**

Conventions are now fixed in one place, at the top of `robot_io.py`: `+y` is
left, yaw is CCW-positive, `+omega` turns left.

Applying that consistently exposed this:

```python
# original vel_to_wheels()
vl = (v_lin + v_ang * B / 2) / R      # this is the RIGHT wheel's formula
vr = (v_lin - v_ang * B / 2) / R
```

The two terms are swapped. Consequences:

- `reactive_avoid()` sees an obstacle on the left and correctly asks for a right
  turn (`v_ang < 0`) — and the robot **turns left, into the obstacle**.
- Your escape code (`escape_vl = bv - tv`, `escape_vr = bv + tv`) uses the
  *opposite*, correct pattern. Two conflicting conventions in one file.

This is why abstraction layers are worth the effort. They are not really about
swapping hardware — they force you to **name your conventions**, and unnamed
conventions are where bugs hide.

One thing deliberately **not** "fixed": `ACTION_KINEMATICS` records a left spin
as `omega = -1.0`, which is backwards. But `env.py` used that exact table during
training, so the network learned it. Changing it would silently invalidate
`skidbot_best.pth`. It is documented in `config.py` with a warning instead.

**Lesson:** a convention that is *wrong but consistent* is survivable. A
convention that is *inconsistent* is a bug. Fix the second, document the first.

---

## 7. The test rig disproved one of my own audit recommendations

My audit said: treat unmeasurable rays in the front cone as "assume something is
very close".

I implemented that. The robot then hard-stopped forever in an empty corridor and
never reached its goal. The test caught it on the first run.

The reason is that **infinity is ambiguous**. Webots returns `inf` for a
too-close reading *and* for a beyond-max-range reading. A real RPLIDAR returns
`0.0` for too-close, too-dark, *and* too-shiny. From the range value alone you
cannot tell "wall at 5 cm" from "clear to the horizon".

So your LiDAR blind spot is **not solvable in software**. `FIX_SAFETY_DISTANCES`
now only raises the thresholds so that *measurable* obstacles trigger properly.
There is a test locking this in:

```
PASS  blind spot is NOT solvable in software -- needs a bumper (Phase 4)
```

The near field needs a sensor that can see it: bumper switches, IR, or
ultrasonic. **That is a BOM item, not a code change** — add it before the
chassis is finalised.

Worth noticing: I was confidently wrong, and a 15-second test caught it. Do not
trust a recommendation — including mine — that has not been run.

---

## 8. What is next

**Phase 2** (hours, not days) — flip flags one at a time, run the tests after
each:

1. `FIX_ALWAYS_COMMAND_MOTORS` — the one-line `else` that stops runaway wheels
2. `FIX_SCALAR_CLIP` — 5× for free
3. `FIX_ANGULAR_SIGN` — stop steering into obstacles
4. `FIX_SAFETY_DISTANCES` — thresholds above the sensor floor
5. NumPy policy backend — drops ~430 MB of RAM and the PyTorch dependency
6. `SEND_IV = 1.0` + non-blocking telemetry

**Phase 3** (the real work) — encoder + IMU odometry, windowed vectorised
mapping, async bounded planner, coarse planning grid, `PiIO`.

**Phase 4** (needs you at the bench) — hardware E-stop, bumpers, thermal
throttling checks, logging for the paper.

`PiIO` in `robot_io.py` raises `NotImplementedError` with the complete list of
what Phase 3 must build. That is the entire remaining hardware surface — eight
items. Nothing else in the navigation stack has to change.

---

## 9. Honest limitations

- **I could not run Webots.** Everything is verified against `SimIO`, whose
  physics are deliberately crude. Please run `pharmabot` in Webots and confirm
  it behaves like `fused_controller` before trusting the refactor.
- **`SimIO` has perfect odometry**, so it cannot show you drift — which is the
  main thing that will hurt on hardware.
- **The RL path is under-tested.** The headless tests use `HeadingPolicy`, so
  `TorchPolicy` is only exercised inside Webots.
- The out-of-distribution RL state problem (audit §3.2) is **not fixed** — the
  flag exists but changing waypoint geometry needs validation against the real
  policy, which needs Webots.
