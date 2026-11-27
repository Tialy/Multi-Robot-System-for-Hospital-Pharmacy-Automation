# r3_nav — the rebuilt R3 controller

`pharmabot/` and `fused_controller/` are untouched. This is a parallel
controller; switch between them with the SkidBot's `controller` field.

```
python3 test_calibration.py     -> 30/30    the drive layer
python3 test_nav.py             -> 18/18    the whole stack
python3 frames.py               -> 14/14    the coordinate conventions
```

---

## Why it was rebuilt

I broke your robot by editing `SkidBot.proto` on the strength of a derivation
that was wrong. That file is now reverted byte-for-byte; nothing here touches
it.

The deeper problem was structural. Every convention in the old stack — which
way a positive wheel command turns, which way yaw increases, how far the robot
travels per radian — was **assumed in code and never checked against the
robot**. The headless simulator implemented the same assumptions, so the tests
agreed with the code and both were wrong about the machine. 33/33 passed while
the robot could not follow a path.

This controller measures instead.

---

## The correction I owed you

**Webots geometry primitives are +Z aligned, not +Y.** `Cylinder`, `Capsule`
and `Cone` have their axis along local **+Z** in R2022a and later. I used the
pre-2022 VRML convention (+Y) and applied a 90° rotation that laid four
correctly-aligned wheels flat.

Your own file proves it twice:

- the LiDAR housing uses `rotation 1 0 0 -1.5708`, which maps **+Z → +Y** —
  that is what makes the red puck sit flat on the roof, exactly as rendered;
- the wheels use `axis 0 0 1` with an identity rotation, so the cylinder's
  default +Z already lay along the axle. They were right as built.

The comment in that PROTO claiming the identity rotation "rotates Y→Z" is
wrong, but the geometry it produced was correct. I trusted the comment over
the render.

`frames.py` now states the whole coordinate model with a 14-check self-test.

---

## Architecture

```
frames.py     NUE world frame, the (x, -z) nav frame, exact yaw extraction
robot_io.py   WebotsIO / SimIO / PiIO.  Raw wheels, no interpretation
calib.py      MEASURES the drive conventions in the running simulator
drive.py      the only writer of wheel velocities; RL policy adapter
nav.py        occupancy grid, A*, safety gate, pure pursuit
navigator.py  the mode machine.  Emits (v, omega) and nothing else
config.py     the numbers, with check() enforcing their relationships
r3_nav.py     Webots entry point
```

**One rule: nothing above `drive.py` may express a sign.** The navigator asks
for metres per second and radians per second. `drive.py` converts using the
measured model. There is exactly one place a wheel sign appears, and its value
comes from an experiment.

---

## Calibration

On every start the controller drives four short motions and reads off:

| | |
|---|---|
| `invert` | does a positive command move it forward or backward? |
| `swap` | does the "left" command reach the left-hand wheels? |
| `k_v` | metres per radian of wheel rotation (effective radius) |
| `k_w` | radians of yaw per radian of wheel differential |

About eight seconds of simulated time. It **refuses** to report a result it
does not trust — no traction, sideways drag, or a robot that ignores the sign
of its command all raise instead of returning a plausible-looking model. If
calibration fails, AUTO is disabled and the controller says why. A robot that
will not drive beats one that drives confidently the wrong way.

`invert` and `swap` span every wiring mistake that keeps the drive
differential: negating both commands negates both the linear and the angular
term, and exchanging them fixes a transposition.

**This is proven, not asserted.** `SimIO` has `invert` and `swap` switches that
wire the robot wrongly on purpose. `test_calibration.py` builds all four robots
and requires that calibration identifies each one and that the stack then
drives each one correctly. `test_nav.py` section 4 drives the same goal on all
four and requires all four to arrive:

```
   robot                     arrived   ticks   end err
   invert=False swap=False      True     716     14.5c
   invert=False swap=True       True     978     14.9c
   invert=True  swap=False      True     716     14.5c
   invert=True  swap=True       True     978     14.9c
```

So if the real SkidBot's sign is the opposite of whatever I would have guessed,
it no longer matters.

Pass `cache` in `controllerArgs` to reuse the stored calibration once the model
has stopped changing. Until then, re-measuring every run is the safe default —
a stale calibration is exactly the failure this exists to prevent.

---

## Fixes carried across

Each of these was diagnosed with a measurement earlier in this work and is
retained here, with the reasoning in the source:

- **RL waypoint geometry.** Training put the waypoint ≤ ~1 m away in a 2×2 m
  arena, so `d1` lived in [0, 0.53]. Deployment asked for 2 m and clipped,
  pinning two of eleven inputs at a constant 1.0 the network had never seen;
  its argmax became a fixed "spin right". Measured: 15.6 m of cross-track
  error, goal never reached. Now 0.5 m / 1.0 m, unclipped, and `config.check()`
  fails if anyone moves it back outside the training range.
- **A\* rescues a blocked start.** The old planner spiralled out for a blocked
  goal and not for a blocked start, so a robot 18 cm from a wall — touching
  nothing — could not plan and simply stopped.
- **Avoidance hysteresis and a time bound.** A bare threshold against a LiDAR
  with 1 cm of noise chattered 208 times in 400 ticks; leaving the mode needed
  a continuous clear window, so it locked on forever. Enter at 0.267 m, leave
  at 0.347 m, hard cap of 6 s, and the stuck watchdog now runs in every mode
  instead of only while driving.
- **A two-phase escape.** The old one reversed 4 cm — on a 25 cm robot — while
  turning, which wedges it diagonally. Now: straight back 0.31 m, then turn.
- **One actuator write per tick,** always, defaulting to zero.
- **Clearances derived from one number.** `INFLATE_R`, `SAFETY_STOP`,
  `AVOID_DIST` and `PATH_TOL` all come from `ROBOT_RADIUS`, and `check()`
  refuses to start if they stop being mutually consistent. They had drifted
  into a state where A\* routed paths the safety gate was obliged to refuse.
- **Exact yaw.** Extracted by rotating the robot's +X into the world, not from
  the sign of the rotation axis — which was reading `rot[1] = 1e-07` in your
  world file and would invert on numerical noise.

---

## First run

1. Set the SkidBot's `controller` to `r3_nav`.
2. Watch the console. You want, in order:

```
[config] clearance relationships consistent
[calib] measuring drive conventions
[calib]   +4.5/+4.5 -> moved 0.xxx m, +0.xxx along heading
[calib]   canonical spin-left -> yaw +xx.x deg
[calib]   verify: +0.15 m/s -> +0.xxx m,  +0.8 rad/s -> +xx.x deg
[calib] invert=? swap=? k_v=0.0xxx ... [measured]
```

3. **Tell me what that `invert=` / `swap=` line says.** That is the ground
   truth about your robot's wiring that I have been guessing at, and it also
   tells us whether `FIX_ANGULAR_SIGN` in the old stack was a real fix or a
   compensation for the model.
4. If `k_v` comes out far below 0.04 m/rad, the robot is sliding rather than
   rolling, and that is a PROTO or ride-height question — the console says so.
5. Then press `G` for a goal 4 m ahead, or click one in the visualiser.

## Not done

- No `DeliveryBot.proto` yet — R3 still has no container grid for the R2
  handoff.
- Telemetry is the old socket protocol, so your existing visualiser works
  unchanged.
- The checkpoint is still episode 660 at ε = 0.365: 37% random when saved. It
  drives, but it is not a finished policy, and the honest comparison for the
  paper is still planner+RL against planner+pure-pursuit.
