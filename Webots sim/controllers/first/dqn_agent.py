"""
DQN Agent with Double-DQN and Prioritised-like improvements.
Compatible with the 3-dim state from WebotsNavEnv.
"""

import random
import collections
import os

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim

device = torch.device("cuda" if torch.cuda.is_available() else "cpu")


# ─────────────────────────────────────────────────────────────────────────────
# Network
# ─────────────────────────────────────────────────────────────────────────────

class QNet(nn.Module):
    """
    Dueling DQN architecture.
    Separates the value stream V(s) from the advantage stream A(s,a),
    which stabilises training — especially useful with a small action space.
    """

    def __init__(self, state_dim: int, action_dim: int):
        super().__init__()
        hidden = 256

        self.shared = nn.Sequential(
            nn.Linear(state_dim, hidden),
            nn.ReLU(),
            nn.Linear(hidden, hidden),
            nn.ReLU(),
        )

        # Value stream
        self.value_head = nn.Sequential(
            nn.Linear(hidden, 128),
            nn.ReLU(),
            nn.Linear(128, 1),
        )

        # Advantage stream
        self.adv_head = nn.Sequential(
            nn.Linear(hidden, 128),
            nn.ReLU(),
            nn.Linear(128, action_dim),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h   = self.shared(x)
        v   = self.value_head(h)                          # (B, 1)
        adv = self.adv_head(h)                            # (B, A)
        # Combine: Q = V + (A - mean(A))
        return v + adv - adv.mean(dim=1, keepdim=True)


# ─────────────────────────────────────────────────────────────────────────────
# Replay buffer
# ─────────────────────────────────────────────────────────────────────────────

class ReplayBuffer:

    def __init__(self, capacity: int = 100_000):
        self.buffer = collections.deque(maxlen=capacity)

    def push(self, s, a, r, ns, d):
        self.buffer.append((s, a, r, ns, d))

    def sample(self, batch_size: int):
        batch = random.sample(self.buffer, batch_size)
        s, a, r, ns, d = zip(*batch)
        return (
            torch.tensor(np.array(s),  dtype=torch.float32, device=device),
            torch.tensor(a,            dtype=torch.int64,   device=device),
            torch.tensor(r,            dtype=torch.float32, device=device),
            torch.tensor(np.array(ns), dtype=torch.float32, device=device),
            torch.tensor(d,            dtype=torch.float32, device=device),
        )

    def __len__(self):
        return len(self.buffer)


# ─────────────────────────────────────────────────────────────────────────────
# Agent
# ─────────────────────────────────────────────────────────────────────────────

class DQNAgent:

    def __init__(self, state_dim: int = 3, action_dim: int = 3):
        self.action_dim = action_dim

        # Networks
        self.q        = QNet(state_dim, action_dim).to(device)
        self.q_target = QNet(state_dim, action_dim).to(device)
        self.q_target.load_state_dict(self.q.state_dict())
        self.q_target.eval()

        # Optimiser — Adam with gradient clipping applied at step
        self.optim = optim.Adam(self.q.parameters(), lr=5e-4)

        # Memory
        self.memory     = ReplayBuffer(capacity=100_000)
        self.batch_size = 128

        # RL hyper-parameters
        self.gamma = 0.99

        # ε-greedy: start at 1, decay slowly, floor at 0.05
        self.epsilon       = 1.0
        self.eps_min       = 0.05
        self.eps_decay_ep  = 2000   # episodes over which ε goes 1 → eps_min

        # Target-network sync
        self.update_counter      = 0
        self.target_update_freq  = 500   # steps between hard updates

        # Minimum buffer fill before training starts
        self.learn_start = 500

    # ── Exploration ───────────────────────────────────────────────────────

    def decay_epsilon(self):
        """Call once per episode (not per step)."""
        self.epsilon = max(
            self.eps_min,
            self.epsilon - (1.0 - self.eps_min) / self.eps_decay_ep
        )

    def select_action(self, state: np.ndarray) -> int:
        if random.random() < self.epsilon:
            return random.randrange(self.action_dim)

        with torch.no_grad():
            s    = torch.tensor(state, dtype=torch.float32, device=device).unsqueeze(0)
            qval = self.q(s)
            return int(qval.argmax().item())

    # ── Memory ────────────────────────────────────────────────────────────

    def store(self, s, a, r, ns, d):
        self.memory.push(s, a, r, ns, d)

    # ── Training ──────────────────────────────────────────────────────────

    def train_step(self):
        if len(self.memory) < self.learn_start:
            return

        s, a, r, ns, d = self.memory.sample(self.batch_size)

        # Current Q values
        q_pred = self.q(s).gather(1, a.unsqueeze(1)).squeeze(1)

        # Double DQN target:
        #   use online network to SELECT action, target network to EVALUATE it
        with torch.no_grad():
            best_actions = self.q(ns).argmax(1)
            next_q       = self.q_target(ns).gather(1, best_actions.unsqueeze(1)).squeeze(1)
            target       = r + self.gamma * next_q * (1.0 - d)

        loss = nn.SmoothL1Loss()(q_pred, target)   # Huber loss — more stable than MSE

        self.optim.zero_grad()
        loss.backward()
        # Gradient clipping prevents occasional large updates from corrupting weights
        nn.utils.clip_grad_norm_(self.q.parameters(), max_norm=10.0)
        self.optim.step()

        self.update_counter += 1
        if self.update_counter % self.target_update_freq == 0:
            self.q_target.load_state_dict(self.q.state_dict())

    # ── Persistence ───────────────────────────────────────────────────────

    def save(self, path: str, episode: int):
        torch.save({
            'episode':              episode,
            'model_state_dict':     self.q.state_dict(),
            'target_state_dict':    self.q_target.state_dict(),
            'optimizer_state_dict': self.optim.state_dict(),
            'epsilon':              self.epsilon,
        }, path)
        print(f"[SAVE] episode {episode:,} → {path}  (ε={self.epsilon:.3f})")

    def load(self, path: str) -> int:
        if not os.path.exists(path):
            print("[INFO] No checkpoint found — starting fresh.")
            return 0

        ckpt = torch.load(path, map_location=device)
        self.q.load_state_dict(ckpt['model_state_dict'])
        self.q_target.load_state_dict(ckpt['target_state_dict'])
        self.optim.load_state_dict(ckpt['optimizer_state_dict'])
        self.epsilon = ckpt['epsilon']

        ep = ckpt['episode']
        print(f"[LOAD] Resuming from episode {ep:,}  (ε={self.epsilon:.3f})")
        return ep
