"""
drive.py -- the only thing that touches wheels, plus the policy adapter.
=========================================================================

`Drive` owns the calibrated model and is the sole writer of wheel velocities.
Everything upstream speaks (v, omega) in metres and radians per second.

It also guarantees ONE actuator write per tick. The previous stack had a
branch that could fall through without commanding anything, which leaves the
motors running on their last value -- wheels that will not stop. Here, `tick()`
always writes exactly once, defaulting to zero.
"""

from __future__ import annotations

import math
import os

import numpy as np

import config as C


class Drive:
    def __init__(self, io, model, verbose=True):
        self.io = io
        self.model = model
        self.verbose = verbose
        self._pending = (0.0, 0.0)
        self._pending_wheels = None
        self._last = (0.0, 0.0)
        self.writes = 0

    def request(self, v, omega):
        """Ask for a body velocity. Nothing reaches the motors until flush()."""
        self._pending = (v, omega)
        self._pending_wheels = None

    def request_canonical_wheels(self, left, right):
        """
        Ask for wheel velocities in the CANONICAL frame -- the frame the
        training robot used, where positive means forward.

        This exists for the RL policy and nothing else. ACTION_TABLE entries
        are wheel fractions, and during training they were applied straight to
        the motors; the yaw they produced already included the platform's skid
        scrub. Routing them through (v, omega) and back would re-scale that
        rotation by the calibrated k_w and hand the network a robot that turns
        differently from the one it learned on.

        The sign correction still applies -- that is what `model.apply()` is
        for -- so a mis-wired robot is still fixed. Only the gain is left
        alone, on purpose.
        """
        self._pending_wheels = (left, right)

    def flush(self):
        """Write exactly one wheel command. Always called, every tick."""
        if self._pending_wheels is not None:
            l, r = self._pending_wheels
            v, omega = self.model.wheels_to_body(l, r)
        else:
            v, omega = self._pending
            l, r = self.model.body_to_wheels(v, omega)
        m = self.io.max_wheel_speed()
        peak = max(abs(l), abs(r))
        if peak > m:                       # scale, do not clip: clipping a
            l, r = l * m / peak, r * m / peak   # differential pair distorts it
        self.io.set_wheels_raw(*self.model.apply(l, r))
        self._last = (v, omega)
        self._pending = (0.0, 0.0)
        self._pending_wheels = None
        self.writes += 1

    def last(self):
        return self._last

    def max_speed(self):
        return self.io.max_wheel_speed() * self.model.k_v


# ═══════════════════════════════════════════════════════════════════════
#  RL policy
# ═══════════════════════════════════════════════════════════════════════

def build_state(x, y, yaw, next_wp, look_wp, desired_speed,
                prev_action, vel_norm, omega_norm):
    """
    The 11-dim observation env.py produced, reproduced exactly.

      [0] d1, [1] cos h1, [2] sin h1, [3] d2, [4] cos h2, [5] sin h2,
      [6] desired_speed, [7] prev_v, [8] prev_omega, [9] vel, [10] omega

    No clipping. Training never clipped, and the deployed clip is what pinned
    d1 and d2 at 1.0 -- a value the network had never seen -- which turned its
    argmax into a constant spin.
    """
    def herr(tx, ty):
        return math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw),
                          math.cos(math.atan2(ty - y, tx - x) - yaw))

    d1 = math.hypot(next_wp[0] - x, next_wp[1] - y) / C.RL_NORM_DIST
    d2 = math.hypot(look_wp[0] - x, look_wp[1] - y) / C.RL_NORM_DIST
    if C.RL_CLIP_DISTANCES:
        d1, d2 = min(d1, 1.0), min(d2, 1.0)
    h1, h2 = herr(*next_wp), herr(*look_wp)
    pv, po = C.ACTION_KINEMATICS[prev_action]
    return np.array([d1, math.cos(h1), math.sin(h1),
                     d2, math.cos(h2), math.sin(h2),
                     desired_speed, pv, po,
                     float(np.clip(vel_norm, -1, 1)),
                     float(np.clip(omega_norm, -1, 1))], dtype=np.float32)


class NumpyPolicy:
    """
    The exported dueling DQN, forward pass only. No torch.

    Layer names come straight from the checkpoint:

        shared.0  Linear(11,256)   shared.1  LayerNorm   shared.2 ReLU
        shared.3  Linear(256,256)  shared.4  LayerNorm   shared.5 ReLU
        shared.6  Linear(256,128)  + ReLU
        value_head.0 Linear(128,64) + ReLU, value_head.2 Linear(64,1)
        adv_head.0   Linear(128,64) + ReLU, adv_head.2   Linear(64,7)

    LayerNorm normalises over the FEATURE axis, not the batch. Getting that
    wrong is the classic way a hand-written forward pass silently disagrees
    with the framework it is imitating, and the disagreement shows up as "the
    robot drives a bit oddly" rather than as an error.
    """

    LAYERS = ("shared.0", "shared.3", "shared.6",
              "value_head.0", "value_head.2", "adv_head.0", "adv_head.2")

    def __init__(self, path, quiet=False):
        data = np.load(path)
        self.P = {k: np.ascontiguousarray(data[k], dtype=np.float32)
                  for k in data.files if k not in ("episode", "epsilon")}
        self.W = {k: self.P[f"{k}.weight"].T.copy() for k in self.LAYERS}
        self.b = {k: self.P[f"{k}.bias"] for k in self.LAYERS}
        self.ln = [(self.P["shared.1.weight"], self.P["shared.1.bias"]),
                   (self.P["shared.4.weight"], self.P["shared.4.bias"])]
        self.episode = int(data["episode"]) if "episode" in data.files else -1
        self.epsilon = (float(data["epsilon"])
                        if "epsilon" in data.files else float("nan"))
        if not quiet:
            n = sum(v.size for v in self.P.values())
            print(f"[policy] numpy backend, {n:,} params, "
                  f"checkpoint episode {self.episode}")
            if self.epsilon == self.epsilon and self.epsilon > 0.1:
                print(f"[policy] WARNING: saved while still "
                      f"{self.epsilon*100:.0f}% random -- training unfinished")

    @staticmethod
    def _ln(x, gamma, beta, eps=1e-5):
        return (x - x.mean()) / np.sqrt(x.var() + eps) * gamma + beta

    def q_values(self, state):
        x = np.asarray(state, dtype=np.float32)
        h = x @ self.W["shared.0"] + self.b["shared.0"]
        h = np.maximum(self._ln(h, *self.ln[0]), 0)
        h = h @ self.W["shared.3"] + self.b["shared.3"]
        h = np.maximum(self._ln(h, *self.ln[1]), 0)
        h = np.maximum(h @ self.W["shared.6"] + self.b["shared.6"], 0)
        v = np.maximum(h @ self.W["value_head.0"] + self.b["value_head.0"], 0)
        v = v @ self.W["value_head.2"] + self.b["value_head.2"]
        a = np.maximum(h @ self.W["adv_head.0"] + self.b["adv_head.0"], 0)
        a = a @ self.W["adv_head.2"] + self.b["adv_head.2"]
        return v + a - a.mean()

    def select_action(self, state) -> int:
        return int(self.q_values(state).argmax())


class HeadingPolicy:
    """A hand-written fallback. Used when no checkpoint is present, and as the
    control baseline the network has to beat before it earns its place."""

    def select_action(self, s):
        c, sn = float(s[1]), float(s[2])
        err = math.atan2(sn, c)
        if err > 0.35:
            return 3
        if err < -0.35:
            return 4
        if abs(err) < 0.12:
            return 0
        return 5 if err > 0 else 6


def load_policy(path=None, quiet=False):
    path = path or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                C.RL_MODEL)
    if C.RL_ENABLED and os.path.exists(path):
        try:
            return NumpyPolicy(path, quiet=quiet), "NumpyPolicy"
        except Exception as e:                              # noqa: BLE001
            print(f"[policy] failed to load {path}: {e}")
    return HeadingPolicy(), "HeadingPolicy"


def action_to_canonical_wheels(action, speed_scale=1.0):
    """
    ACTION_TABLE entry -> canonical wheel velocities, and nothing more.

    Deliberately NOT routed through (v, omega). Calibration on the real
    SkidBot measured k_w = 0.1233 rad/rad against a geometric 0.1823 -- an
    effective track of 0.325 m against a built 0.220 m, which is the skid
    scrub of a four-wheel platform fighting its own tyres in a turn. Correct
    for it and the robot turns 48% harder than the one the policy was trained
    on. The scrub is part of what the network learned; leave it in.

    The sign correction still happens, in Drive.flush() via model.apply().
    """
    lf, rf = C.ACTION_TABLE[action]
    return (lf * C.MAX_WHEEL_SPEED * speed_scale,
            rf * C.MAX_WHEEL_SPEED * speed_scale)
