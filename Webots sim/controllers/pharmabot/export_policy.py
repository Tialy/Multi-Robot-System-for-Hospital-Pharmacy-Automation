#!/usr/bin/env python3
"""
export_policy.py — turn a training checkpoint into a deployment file.
======================================================================

    python3 export_policy.py ../fused_controller/skidbot_best.pth skidbot_policy.npz

Needs PyTorch. Run it ONCE, on your laptop, whenever you retrain. The Pi never
runs this and never needs PyTorch.

Why bother
----------
  skidbot_best.pth              1.95 MB   needs PyTorch (493 MB RSS, 1.8 s import)
  skidbot_policy.npz            0.48 MB   needs NumPy   (61 MB RSS, 0.1 s import)

The .pth is 4x bigger than necessary because it also stores the target network,
the Adam optimiser state and the LR scheduler state -- training machinery that
inference never touches.

The script verifies the exported weights reproduce PyTorch's action choice on
random inputs before it writes anything. Do not skip that check: a silent
mismatch here means the robot runs a policy that is subtly not the one you
trained.
"""

import sys

import numpy as np


def export(pth_path, npz_path, state_dim=11, action_dim=7, n_check=2000):
    import torch
    import torch.nn as nn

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

    ckpt = torch.load(pth_path, map_location="cpu", weights_only=False)
    sd = ckpt["model_state_dict"]

    net = QNet()
    net.load_state_dict(sd)
    net.eval()

    params = {k: v.numpy().astype(np.float32) for k, v in sd.items()}
    n_params = sum(v.size for v in params.values())

    # ── verify BEFORE writing ─────────────────────────────────────────
    from policy import NumpyPolicy
    probe = NumpyPolicy.from_arrays(params, quiet=True)

    rng = np.random.default_rng(0)
    mismatches = 0
    max_err = 0.0
    for _ in range(n_check):
        s = rng.standard_normal(state_dim).astype(np.float32)
        with torch.no_grad():
            qt = net(torch.from_numpy(s).unsqueeze(0)).numpy()[0]
        qn = probe.q_values(s)
        max_err = max(max_err, float(np.abs(qt - qn).max()))
        if int(qt.argmax()) != int(qn.argmax()):
            mismatches += 1

    print(f"parameters      : {n_params:,} ({n_params*4/1e6:.3f} MB fp32)")
    print(f"max |dQ|        : {max_err:.3e}")
    print(f"action mismatch : {mismatches}/{n_check}")

    if mismatches:
        print("\nABORTED: NumPy backend does not reproduce PyTorch's choices.")
        return 1

    np.savez_compressed(npz_path,
                        episode=np.array(ckpt.get("episode", -1)),
                        epsilon=np.array(ckpt.get("epsilon", float("nan"))),
                        **params)
    print(f"\nwrote {npz_path}")
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    sys.exit(export(sys.argv[1], sys.argv[2]))
