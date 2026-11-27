"""
calib.py -- measure the drive conventions. Do not derive them.
===============================================================

This module is the direct answer to how this project lost days.

Twice now, a sign or an axis was worked out on paper, written into the code,
and believed. Once it was the Webots geometry axis (+Z, not +Y) and a
"correction" laid all four wheels flat. The derivations were plausible and one
of them was wrong, and nothing in the test suite could tell, because the
headless simulator implemented the convention the code *intended* rather than
the one the robot *has*.

So this module does not reason about the robot. It drives it and watches.

WHAT IT MEASURES

    invert   does a positive wheel command move the robot forward or backward?
    swap     does the "left" command reach the left-hand wheels?
    k_v      metres travelled per radian of wheel rotation (effective radius)
    k_w      radians of yaw per radian of wheel differential (effective track)

WHY invert AND swap ARE SUFFICIENT

For a differential drive, commanding (l, r) gives
    v     proportional to (l + r)
    omega proportional to (r - l)
Negating both commands negates BOTH, so a globally inverted robot is corrected
exactly by sending (-l, -r): the linear term comes back and so does the
angular one. Exchanging the two corrects a left/right transposition. Those two
bits span every wiring mistake that keeps the drive differential.

k_v and k_w are not needed to get the signs right, but they turn the
feedforward from a guess into a measurement, and a large gap between the
measured and nominal radius is itself a diagnosis: it means the robot is
sliding rather than rolling.

USAGE

    model = load_or_measure(io, path)      # measures once, caches to JSON
    drive = CalibratedDrive(io, model)     # everything else uses this

The measurement takes about eight seconds of simulated time and needs a couple
of metres of clear space. It refuses to report a result it does not trust.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import asdict, dataclass

import frames


@dataclass
class DriveModel:
    invert: bool = False
    swap: bool = False
    k_v: float = 0.04           # m per rad of wheel rotation
    k_w: float = 0.1818         # rad of yaw per rad of wheel differential
    #                             = wheel_radius / track_width, since
    #                             Omega = R*(w_r - w_l)/track
    nominal_k_v: float = 0.04
    nominal_k_w: float = 0.1818
    confidence: str = "assumed"  # "measured" | "assumed" | "failed"
    note: str = ""

    # ── the only two lines in the project allowed to fix a wheel sign ──
    def apply(self, left: float, right: float):
        if self.swap:
            left, right = right, left
        if self.invert:
            left, right = -left, -right
        return left, right

    def body_to_wheels(self, v: float, omega: float):
        """(m/s, rad/s) -> canonical (left, right) wheel rad/s.

        Canonical means "as if the robot were wired the way the code expects".
        `apply()` then turns that into what this particular robot needs."""
        mean = v / self.k_v if self.k_v else 0.0
        diff = omega / self.k_w if self.k_w else 0.0
        return mean - diff / 2.0, mean + diff / 2.0

    def wheels_to_body(self, left: float, right: float):
        return (left + right) / 2.0 * self.k_v, (right - left) * self.k_w

    def effective_track(self):
        """Track width implied by the measurement, not by the drawing.

        A four-wheel skid-steer scrubs its tyres to turn, so it yaws LESS than
        ideal differential-drive kinematics predict. That shows up here as an
        effective track wider than the geometric one -- typically 1.3x to 1.8x.
        It is a real property of the platform, not an error."""
        return self.k_v / self.k_w if self.k_w else float("nan")

    def summary(self):
        geo = self.nominal_k_v / self.nominal_k_w if self.nominal_k_w else 0.0
        return (f"invert={self.invert} swap={self.swap} "
                f"k_v={self.k_v:.4f} m/rad (nominal {self.nominal_k_v:.4f}) "
                f"k_w={self.k_w:.4f} rad/rad (nominal {self.nominal_k_w:.4f}) "
                f"eff_track={self.effective_track():.3f} m vs {geo:.3f} m built "
                f"({self.effective_track()/geo:.2f}x scrub) "
                f"[{self.confidence}]")


class CalibrationError(RuntimeError):
    pass


def _drive_raw(io, left, right, seconds):
    io.set_wheels_raw(left, right)
    n = max(1, int(seconds / io.control_period()))
    for _ in range(n):
        if not io.step():
            raise CalibrationError("simulator stopped during calibration")
    io.set_wheels_raw(0.0, 0.0)
    for _ in range(max(1, int(0.4 / io.control_period()))):
        io.step()


def _pose(io):
    p = io.world_pose() if hasattr(io, "world_pose") else io.get_pose()
    return p.x, p.y, p.yaw


def measure(io, speed_frac=0.3, straight_s=1.6, spin_s=1.6, verbose=True):
    """
    Drive four short motions and read the conventions off the result.

    Returns a DriveModel with confidence="measured", or raises
    CalibrationError if the robot did not move enough to be sure.
    """
    say = print if verbose else (lambda *a, **k: None)
    w = speed_frac * io.max_wheel_speed()
    nom_kv = io.nominal_wheel_radius()
    nom_kw = io.nominal_wheel_radius() / io.nominal_track_width()

    say("[calib] measuring drive conventions "
        f"({w:.1f} rad/s, {straight_s:.1f} s per motion)")

    for _ in range(max(1, int(0.5 / io.control_period()))):
        io.step()

    # ── 1. straight, positive ────────────────────────────────────────
    x0, y0, yaw0 = _pose(io)
    e0 = io.wheel_positions()
    _drive_raw(io, w, w, straight_s)
    x1, y1, yaw1 = _pose(io)
    e1 = io.wheel_positions()

    along = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
    lateral = -(x1 - x0) * math.sin(yaw0) + (y1 - y0) * math.cos(yaw0)
    dist = math.hypot(x1 - x0, y1 - y0)
    say(f"[calib]   +{w:.1f}/+{w:.1f} -> moved {dist:.4f} m, "
        f"{along:+.4f} along heading, {lateral:+.4f} lateral")

    if dist < 0.01:
        raise CalibrationError(
            f"robot moved only {dist*1000:.0f} mm on a full forward command. "
            "No traction: check the wheel boundingObjects, the ride height, "
            "and that the robot is not spawned inside the floor.")
    if abs(along) < 0.6 * dist:
        raise CalibrationError(
            f"robot moved {dist:.3f} m but only {along:+.3f} m of it along its "
            "own heading. Either the pose frame disagrees with the body frame "
            "or the robot is being dragged sideways.")

    invert = along < 0.0

    # Effective metres per radian of wheel rotation.
    if e0 and e1:
        dtheta = ((e1[0] - e0[0]) + (e1[1] - e0[1])) / 2.0
    else:
        dtheta = w * straight_s
    k_v = abs(along) / abs(dtheta) if abs(dtheta) > 1e-6 else nom_kv

    # ── 2. straight, negative (symmetry check) ───────────────────────
    x0, y0, yaw0 = _pose(io)
    _drive_raw(io, -w, -w, straight_s)
    x1, y1, yaw1 = _pose(io)
    back = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
    say(f"[calib]   -{w:.1f}/-{w:.1f} -> {back:+.4f} along heading")
    if back * along > 0:
        raise CalibrationError(
            "forward and reverse commands moved the robot the same way; the "
            "drive is not responding to sign at all.")

    # ── 3. spin: canonical "turn left" is (-1, +1) ───────────────────
    # Apply the invert we just measured, so this test sees a corrected robot
    # and any remaining sign error is a left/right swap and nothing else.
    lc, rc = (-w, w)
    if invert:
        lc, rc = -lc, -rc
    x0, y0, yaw0 = _pose(io)
    e0 = io.wheel_positions()
    _drive_raw(io, lc, rc, spin_s)
    x1, y1, yaw1 = _pose(io)
    e1 = io.wheel_positions()

    dyaw = frames.wrap(yaw1 - yaw0)
    say(f"[calib]   canonical spin-left -> yaw {math.degrees(dyaw):+.1f} deg")
    if abs(dyaw) < math.radians(5):
        raise CalibrationError(
            f"a full spin command turned the robot only "
            f"{math.degrees(dyaw):.1f} deg. No rotational traction.")

    swap = dyaw < 0.0

    if e0 and e1:
        d_l = ((e1[0] - e0[0]) + (e1[2] - e0[2])) / 2.0
        d_r = ((e1[1] - e0[1]) + (e1[3] - e0[3])) / 2.0
        diff = (d_r - d_l)
        if invert:
            diff = -diff
        if swap:
            diff = -diff
    else:
        diff = 2.0 * w * spin_s
    k_w = abs(dyaw) / abs(diff) if abs(diff) > 1e-6 else nom_kw

    model = DriveModel(invert=invert, swap=swap, k_v=k_v, k_w=k_w,
                       nominal_k_v=nom_kv, nominal_k_w=nom_kw,
                       confidence="measured")

    # ── 4. verify: command a canonical forward and a canonical left ──
    x0, y0, yaw0 = _pose(io)
    l, r = model.apply(*model.body_to_wheels(0.15, 0.0))
    _drive_raw(io, l, r, 1.2)
    x1, y1, _ = _pose(io)
    fwd = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)

    x0, y0, yaw0 = _pose(io)
    l, r = model.apply(*model.body_to_wheels(0.0, 0.8))
    _drive_raw(io, l, r, 1.0)
    _, _, yaw1 = _pose(io)
    turn = frames.wrap(yaw1 - yaw0)

    say(f"[calib]   verify: +0.15 m/s -> {fwd:+.3f} m,  "
        f"+0.8 rad/s -> {math.degrees(turn):+.1f} deg")
    if fwd <= 0.0 or turn <= 0.0:
        model.confidence = "failed"
        model.note = (f"post-check failed: forward {fwd:+.3f} m, "
                      f"left turn {math.degrees(turn):+.1f} deg")
        raise CalibrationError(model.note)

    ratio = k_v / nom_kv if nom_kv else 1.0
    if ratio < 0.5:
        model.note = (f"effective radius is {ratio*100:.0f}% of nominal -- the "
                      "robot is sliding, not rolling. Check wheel geometry.")
        say(f"[calib]   WARNING: {model.note}")

    say(f"[calib] {model.summary()}")
    return model


# ═══════════════════════════════════════════════════════════════════════
#  Persistence
# ═══════════════════════════════════════════════════════════════════════

DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "drive_calibration.json")


def save(model: DriveModel, path=DEFAULT_PATH):
    with open(path, "w") as f:
        json.dump(asdict(model), f, indent=2)


def load(path=DEFAULT_PATH):
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            return DriveModel(**json.load(f))
    except Exception:                                  # noqa: BLE001
        return None


def load_or_measure(io, path=DEFAULT_PATH, force=False, verbose=True):
    """
    Calibration is cheap and the cache is a convenience, not a contract.

    Re-measure whenever the robot model changes. If the cached numbers are
    stale the robot will drive confidently in the wrong direction, which is
    exactly the failure this module exists to prevent -- so `force=True` is
    the safe choice while anything about the PROTO is in flux.
    """
    if not force:
        cached = load(path)
        if cached is not None and cached.confidence == "measured":
            if verbose:
                print(f"[calib] using cached calibration: {cached.summary()}")
                print(f"[calib] delete {os.path.basename(path)} to re-measure")
            return cached
    model = measure(io, verbose=verbose)
    save(model, path)
    return model
