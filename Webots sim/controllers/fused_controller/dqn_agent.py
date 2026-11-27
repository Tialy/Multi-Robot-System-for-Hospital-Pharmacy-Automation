"""
dqn_agent.py — DQN Agent for SkidBot Enhancement Layer
=======================================================
Dueling Double-DQN with Prioritised Experience Replay.

State dim : 11  (waypoint nav + planner inputs + motion context)
Action dim: 7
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
    """Dueling DQN — value + advantage streams."""

    def __init__(self, state_dim: int, action_dim: int):
        super().__init__()

        self.shared = nn.Sequential(
            nn.Linear(state_dim, 256),
            nn.LayerNorm(256),
            nn.ReLU(),
            nn.Linear(256, 256),
            nn.LayerNorm(256),
            nn.ReLU(),
            nn.Linear(256, 128),
            nn.ReLU(),
        )

        self.value_head = nn.Sequential(
            nn.Linear(128, 64),
            nn.ReLU(),
            nn.Linear(64, 1),
        )

        self.adv_head = nn.Sequential(
            nn.Linear(128, 64),
            nn.ReLU(),
            nn.Linear(64, action_dim),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h   = self.shared(x)
        v   = self.value_head(h)
        adv = self.adv_head(h)
        return v + adv - adv.mean(dim=1, keepdim=True)


# ─────────────────────────────────────────────────────────────────────────────
# Prioritised Experience Replay
# ─────────────────────────────────────────────────────────────────────────────

class PrioritisedReplayBuffer:

    def __init__(self, capacity: int = 100_000,
                 alpha: float = 0.6, beta: float = 0.4):
        self.capacity       = capacity
        self.alpha          = alpha
        self.beta           = beta
        self.beta_increment = 0.0005

        self.buffer     = []
        self.priorities = np.zeros(capacity, dtype=np.float32)
        self.pos        = 0

    def push(self, s, a, r, ns, d):
        max_prio = self.priorities.max() if self.buffer else 1.0
        if len(self.buffer) < self.capacity:
            self.buffer.append((s, a, r, ns, d))
        else:
            self.buffer[self.pos] = (s, a, r, ns, d)
        self.priorities[self.pos] = max_prio
        self.pos = (self.pos + 1) % self.capacity

    def sample(self, batch_size: int):
        n      = len(self.buffer)
        prios  = self.priorities[:n]
        probs  = prios ** self.alpha
        probs /= probs.sum()

        indices = np.random.choice(n, batch_size, p=probs, replace=False)
        samples = [self.buffer[i] for i in indices]

        self.beta = min(1.0, self.beta + self.beta_increment)
        weights   = (n * probs[indices]) ** (-self.beta)
        weights  /= weights.max()

        s, a, r, ns, d = zip(*samples)
        return (
            torch.tensor(np.array(s),  dtype=torch.float32, device=device),
            torch.tensor(a,            dtype=torch.int64,   device=device),
            torch.tensor(r,            dtype=torch.float32, device=device),
            torch.tensor(np.array(ns), dtype=torch.float32, device=device),
            torch.tensor(d,            dtype=torch.float32, device=device),
            torch.tensor(weights,      dtype=torch.float32, device=device),
            indices,
        )

    def update_priorities(self, indices, td_errors: np.ndarray):
        for idx, err in zip(indices, td_errors):
            self.priorities[idx] = abs(err) + 1e-6

    def __len__(self):
        return len(self.buffer)


# ─────────────────────────────────────────────────────────────────────────────
# Agent
# ─────────────────────────────────────────────────────────────────────────────

class DQNAgent:

    def __init__(self, state_dim: int = 11, action_dim: int = 7):
        self.action_dim = action_dim

        self.q        = QNet(state_dim, action_dim).to(device)
        self.q_target = QNet(state_dim, action_dim).to(device)
        self.q_target.load_state_dict(self.q.state_dict())
        self.q_target.eval()

        self.optim     = optim.Adam(self.q.parameters(), lr=3e-4, weight_decay=1e-5)
        self.scheduler = optim.lr_scheduler.StepLR(self.optim, step_size=1000, gamma=0.5)

        self.memory     = PrioritisedReplayBuffer(capacity=100_000)
        self.batch_size = 128

        self.gamma = 0.99

        self.epsilon      = 1.0
        self.eps_min      = 0.05
        self.eps_decay_ep = 3000

        self.update_counter     = 0
        self.target_update_freq = 500
        self.learn_start        = 500

    def decay_epsilon(self):
        self.epsilon = max(
            self.eps_min,
            self.epsilon - (1.0 - self.eps_min) / self.eps_decay_ep
        )

    def select_action(self, state: np.ndarray) -> int:
        if random.random() < self.epsilon:
            return random.randrange(self.action_dim)
        with torch.no_grad():
            s = torch.tensor(state, dtype=torch.float32, device=device).unsqueeze(0)
            return int(self.q(s).argmax().item())

    def store(self, s, a, r, ns, d):
        self.memory.push(s, a, r, ns, d)

    def train_step(self):
        if len(self.memory) < self.learn_start:
            return

        s, a, r, ns, d, weights, indices = self.memory.sample(self.batch_size)

        q_pred = self.q(s).gather(1, a.unsqueeze(1)).squeeze(1)

        with torch.no_grad():
            best_a = self.q(ns).argmax(1)
            next_q = self.q_target(ns).gather(1, best_a.unsqueeze(1)).squeeze(1)
            target = r + self.gamma * next_q * (1.0 - d)

        td_errors = (q_pred - target).detach().cpu().numpy()
        loss = (weights * nn.SmoothL1Loss(reduction='none')(q_pred, target)).mean()

        self.optim.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(self.q.parameters(), max_norm=10.0)
        self.optim.step()

        self.memory.update_priorities(indices, td_errors)

        self.update_counter += 1
        if self.update_counter % self.target_update_freq == 0:
            self.q_target.load_state_dict(self.q.state_dict())

    def step_scheduler(self):
        if len(self.memory) >= self.learn_start:
            self.scheduler.step()

    def save(self, path: str, episode: int):
        torch.save({
            'episode':              episode,
            'model_state_dict':     self.q.state_dict(),
            'target_state_dict':    self.q_target.state_dict(),
            'optimizer_state_dict': self.optim.state_dict(),
            'scheduler_state_dict': self.scheduler.state_dict(),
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
        if 'scheduler_state_dict' in ckpt:
            self.scheduler.load_state_dict(ckpt['scheduler_state_dict'])
        self.epsilon = ckpt['epsilon']
        ep = ckpt['episode']
        print(f"[LOAD] Resuming from episode {ep:,}  (ε={self.epsilon:.3f})")
        return ep
