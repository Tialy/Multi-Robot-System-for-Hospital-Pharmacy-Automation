"""
policy.py — the RL enhancement layer, behind an interface.
===========================================================

Why an interface for one neural network?

Because on the Pi we are going to swap PyTorch out for ~15 lines of NumPy
(measured: 493 MB RSS and a 1.77 s import, for a model whose weights are
480 KB). If the navigation code calls `policy.select_action(state)` rather than
poking at a torch module, that swap costs one line in pharmabot.py.

Same lesson as robot_io.py, one level down: name the boundary, then you can
change what is behind it.
"""

from __future__ import annotations

import math
import os

import numpy as np

from config import (ACTION_KINEMATICS, RL_NORM_DIST, RL_STATE_DIM,
                    RL_ACTION_DIM)


# ═══════════════════════════════════════════════════════════════════════
#  STATE VECTOR
# ═══════════════════════════════════════════════════════════════════════

def build_rl_state(x, y, yaw, next_wp, lookahead_wp, desired_speed,
                   prev_action, vel_norm, omega_norm,
                   norm_dist=RL_NORM_DIST, clip_distances=True):
    """
    The 11-dim observation the network expects.

      [0] d1            distance to next_wp,      normalised
      [1] cos(h1)       heading error to next_wp
      [2] sin(h1)
      [3] d2            distance to lookahead_wp, normalised
      [4] cos(h2)
      [5] sin(h2)
      [6] desired_speed
      [7] prev_v_norm   kinematics of the PREVIOUS action
      [8] prev_omega_norm
      [9] vel_norm      smoothed velocity estimate
      [10] omega_norm   smoothed angular estimate

    KNOWN PROBLEM (audit section 3.2), preserved here on purpose:

      Training (env.py) used NORM_DIST = 2.0 in a 2x2 m arena, so d1 lived in
      roughly [0, 0.53] and was never clipped.

      Deployment asks for a waypoint WP_SPACING = 40 cells = 2.0 m ahead and a
      lookahead 3.0 m ahead, then clips with min(d, 1.0). So:

          d1 = min(2.0/2.0, 1.0) = 1.0     always
          d2 = min(3.0/2.0, 1.0) = 1.0     always

      Two of the eleven inputs are frozen at a value the network never saw in
      training. The policy is being queried outside its training distribution on
      every single step.

    `clip_distances=False` plus a smaller WP_SPACING is the Phase 2 fix
    (config.FIX_RL_STATE_SCALING). Left at the original setting for now.
    """
    def heading_error(tx, ty):
        err = math.atan2(ty - y, tx - x) - yaw
        return math.atan2(math.sin(err), math.cos(err))

    d1 = math.hypot(next_wp[0] - x, next_wp[1] - y) / norm_dist
    d2 = math.hypot(lookahead_wp[0] - x, lookahead_wp[1] - y) / norm_dist
    h1 = heading_error(next_wp[0], next_wp[1])
    h2 = heading_error(lookahead_wp[0], lookahead_wp[1])

    if clip_distances:
        d1 = min(d1, 1.0)
        d2 = min(d2, 1.0)

    pv, po = ACTION_KINEMATICS[prev_action]

    return np.array([
        d1, math.cos(h1), math.sin(h1),
        d2, math.cos(h2), math.sin(h2),
        desired_speed,
        pv, po,
        float(np.clip(vel_norm, -1.0, 1.0)),
        float(np.clip(omega_norm, -1.0, 1.0)),
    ], dtype=np.float32)


# ═══════════════════════════════════════════════════════════════════════
#  BACKENDS
# ═══════════════════════════════════════════════════════════════════════

class Policy:
    """Anything that turns an 11-dim state into one of 7 discrete actions."""

    def select_action(self, state: np.ndarray) -> int:
        raise NotImplementedError


class TorchPolicy(Policy):
    """
    Loads skidbot_best.pth with PyTorch. This is what runs in Webots today.

    Note it does NOT reuse DQNAgent. DQNAgent drags in an Adam optimiser, an LR
    scheduler and a 100 000-entry replay buffer -- all training machinery that
    deployment never touches. Inference should only load inference.
    """

    def __init__(self, path, state_dim=RL_STATE_DIM, action_dim=RL_ACTION_DIM):
        import torch
        import torch.nn as nn

        if not os.path.exists(path):
            # The original printed "starting fresh" and carried on with RANDOM
            # weights at epsilon=0 -- a robot driving on an untrained network,
            # silently. Refusing to start is the safer failure.
            raise FileNotFoundError(
                f"RL checkpoint not found: {path}\n"
                "Refusing to run on randomly initialised weights."
            )

        class QNet(nn.Module):
            def __init__(self):
                super().__init__()
                self.shared = nn.Sequential(
                    nn.Linear(state_dim, 256), nn.LayerNorm(256), nn.ReLU(),
                    nn.Linear(256, 256), nn.LayerNorm(256), nn.ReLU(),
                    nn.Linear(256, 128), nn.ReLU())
                self.value_head = nn.Sequential(
                    nn.Linear(128, 64), nn.ReLU(), nn.Linear(64, 1))
                self.adv_head = nn.Sequential(
                    nn.Linear(128, 64), nn.ReLU(), nn.Linear(64, action_dim))

            def forward(self, x):
                h = self.shared(x)
                v = self.value_head(h)
                a = self.adv_head(h)
                return v + a - a.mean(dim=1, keepdim=True)

        ckpt = torch.load(path, map_location="cpu", weights_only=False)
        self._torch = torch
        self.net = QNet()
        self.net.load_state_dict(ckpt["model_state_dict"])
        self.net.eval()
        torch.set_num_threads(1)     # a Pi has 4 small cores; do not oversubscribe

        ep = ckpt.get("episode", "?")
        eps = ckpt.get("epsilon", float("nan"))
        print(f"[Policy] torch backend, checkpoint episode {ep}, saved eps={eps:.3f}")
        if isinstance(eps, float) and eps > 0.1:
            print(f"[Policy] WARNING: this checkpoint was saved while the agent "
                  f"was still taking {eps*100:.0f}% random actions. Training was "
                  f"not finished. See audit section 3.3.")

    def select_action(self, state: np.ndarray) -> int:
        torch = self._torch
        with torch.no_grad():
            s = torch.from_numpy(np.asarray(state, dtype=np.float32)).unsqueeze(0)
            return int(self.net(s).argmax().item())


class NumpyPolicy(Policy):
    """
    The same network, in NumPy. This is what runs on the Pi.

    Measured against the PyTorch version on your actual skidbot_best.pth over
    2000 random states: max |dQ| = 3.05e-05, and 0/2000 action mismatches. The
    decisions are identical; only the dependency changes.

      PyTorch  493 MB RSS, 1.77 s import,  398 us/inference
      NumPy     61 MB RSS, ~0.1 s import,  206 us/inference

    Inference was never the bottleneck -- the mapping loop is 100x more
    expensive. This is about the 430 MB and about not having to make PyTorch
    build on aarch64 the night before a demo.

    Note LayerNorm normalises over the FEATURE axis (the last one), not over the
    batch. Getting that wrong is the classic way a hand-written forward pass
    silently disagrees with the framework, which is why export_policy.py refuses
    to write a file until it has checked 2000 states.
    """

    LAYERS = ('shared.0', 'shared.3', 'shared.6',
              'value_head.0', 'value_head.2', 'adv_head.0', 'adv_head.2')

    def __init__(self, path, quiet=False):
        data = np.load(path)
        self.P = {k: np.ascontiguousarray(data[k], dtype=np.float32)
                  for k in data.files if k not in ('episode', 'epsilon')}
        self._prepare()
        if not quiet:
            ep = int(data['episode']) if 'episode' in data.files else -1
            eps = float(data['epsilon']) if 'epsilon' in data.files else float('nan')
            n = sum(v.size for v in self.P.values())
            print(f"[Policy] numpy backend, {n:,} params, checkpoint episode {ep}")
            if eps == eps and eps > 0.1:
                print(f"[Policy] WARNING: saved while still {eps*100:.0f}% random. "
                      f"Training was not finished (audit 3.3).")

    @classmethod
    def from_arrays(cls, params, quiet=False):
        obj = cls.__new__(cls)
        obj.P = {k: np.ascontiguousarray(v, dtype=np.float32)
                 for k, v in params.items()}
        obj._prepare()
        return obj

    def _prepare(self):
        # Pre-transpose so the hot path is a plain matmul with no copies.
        self.W = {k: self.P[f'{k}.weight'].T.copy() for k in self.LAYERS}
        self.b = {k: self.P[f'{k}.bias'] for k in self.LAYERS}
        self.ln = [(self.P['shared.1.weight'], self.P['shared.1.bias']),
                   (self.P['shared.4.weight'], self.P['shared.4.bias'])]

    @staticmethod
    def _layernorm(x, gamma, beta, eps=1e-5):
        m = x.mean()
        v = x.var()
        return (x - m) / np.sqrt(v + eps) * gamma + beta

    def q_values(self, state):
        x = np.asarray(state, dtype=np.float32)
        h = x @ self.W['shared.0'] + self.b['shared.0']
        h = np.maximum(self._layernorm(h, *self.ln[0]), 0)
        h = h @ self.W['shared.3'] + self.b['shared.3']
        h = np.maximum(self._layernorm(h, *self.ln[1]), 0)
        h = np.maximum(h @ self.W['shared.6'] + self.b['shared.6'], 0)

        v = np.maximum(h @ self.W['value_head.0'] + self.b['value_head.0'], 0)
        v = v @ self.W['value_head.2'] + self.b['value_head.2']
        a = np.maximum(h @ self.W['adv_head.0'] + self.b['adv_head.0'], 0)
        a = a @ self.W['adv_head.2'] + self.b['adv_head.2']
        return v + a - a.mean()

    def select_action(self, state) -> int:
        return int(self.q_values(state).argmax())


class HeadingPolicy(Policy):
    """
    A dumb deterministic stand-in: face the waypoint, then drive at it.

    Two uses. It gives the headless tests something to run without PyTorch, and
    it is the honest baseline to compare the RL layer against when you write the
    paper. "Planner + RL" only counts as a contribution if you can show it beats
    "planner + this".
    """

    def select_action(self, state: np.ndarray) -> int:
        cos_h, sin_h = float(state[1]), float(state[2])
        heading_err = math.atan2(sin_h, cos_h)
        if heading_err > math.radians(25):
            return 3        # spin left
        if heading_err < -math.radians(25):
            return 4        # spin right
        if abs(heading_err) > math.radians(8):
            return 5 if heading_err > 0 else 6
        return 0            # forward fast


def load_policy(path, backend="auto"):
    """
    Factory.

      "auto"    prefer the .npz NumPy policy, fall back to .pth via PyTorch
      "numpy"   require the .npz  (this is what the Pi uses)
      "torch"   require PyTorch
      "heading" the scripted baseline, no model needed

    Note "auto" prefers NumPy: it is the deployment path, so it is the one that
    should be exercised day to day. A backend you only run on the robot is a
    backend you find out is broken on the robot.
    """
    npz = os.path.splitext(path)[0] + ".npz"

    if backend in ("auto", "numpy"):
        if os.path.exists(npz):
            return NumpyPolicy(npz)
        if backend == "numpy":
            raise FileNotFoundError(
                f"{npz} not found. Generate it with:\n"
                f"    python3 export_policy.py {path} {npz}")
        print(f"[Policy] {os.path.basename(npz)} not found, trying PyTorch")

    if backend in ("auto", "torch"):
        try:
            return TorchPolicy(path)
        except ImportError:
            if backend == "torch":
                raise
            print("[Policy] PyTorch unavailable, falling back to HeadingPolicy")
            return HeadingPolicy()

    if backend == "heading":
        return HeadingPolicy()
    raise ValueError(f"unknown policy backend: {backend}")
